// SPDX-License-Identifier: Apache-2.0
//! `sweepersim-licences DIR [--unicorn-archive FILE]` writes the licence folder of
//! a package into DIR: the project's licences and notices (those of the crates
//! from crates.io are in THIRD-PARTY-NOTICES.txt), the licence files of this
//! repository's crates that the package is built from, and worker-source.tar.gz,
//! the sources of the GPL-2.0-only workers. Which crates these are is asked of
//! Cargo, so a new dependency cannot be left out.

use std::error::Error;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::{env, fs};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

/// Whose crates are looked at for licence files, in every system's package: the
/// engine, the library of the macOS app and the workers.
const PROGRAMS: [&str; 4] = [
    "sweepersim-engine",
    "sweepersim-mac",
    WORKERS[0],
    WORKERS[1],
];
/// The GPL-2.0-only programs, whose sources a package carries.
const WORKERS: [&str; 2] = ["sweepersim-unicorn-worker", "sweepersim-unicorn-a64"];

/// The top of the repository. Not canonicalised: on Windows that gives a "\\?\"
/// path, in which the "/" of a joined path is not a separator.
fn repository() -> &'static Path {
    let crate_folder = Path::new(env!("CARGO_MANIFEST_DIR"));
    crate_folder.ancestors().nth(2).expect("crates/licences")
}

fn main() -> Result<()> {
    let root = repository();
    let mut args = env::args_os().skip(1);
    let (mut out, mut archive) = (None, None);
    while let Some(arg) = args.next() {
        if arg == "--unicorn-archive" {
            archive = args.next().map(PathBuf::from);
        } else {
            out = Some(PathBuf::from(arg));
        }
    }
    let out = out.ok_or("usage: sweepersim-licences DIR [--unicorn-archive FILE]")?;
    fs::create_dir_all(&out)?;
    let out = std::path::absolute(out)?;

    let pin = fs::read_to_string(root.join("tools/unicorn/version.env"))?;
    let pinned = |key: &str| {
        pin.lines()
            .find_map(|line| line.strip_prefix(key)?.strip_prefix('='))
            .ok_or(format!("version.env has no {key}"))
    };
    let name = format!("unicorn-{}.tar.gz", pinned("UNICORN_VERSION")?);
    let archive = archive.unwrap_or_else(|| root.join(".work/unicorn").join(&name));
    let sum = run(Command::new("cmake")
        .args(["-E", "sha256sum"])
        .arg(&archive))?;
    if sum.split_whitespace().next() != Some(pinned("UNICORN_SHA256")?) {
        return Err(format!("{} is not the pinned Unicorn source", archive.display()).into());
    }

    licences(root, &out)?;
    let job = env::temp_dir().join(format!("worker-source-{}", std::process::id()));
    let tree = job.join("worker-source");
    worker_sources(root, &tree)?;
    copy(&archive, &tree.join(".work/unicorn").join(&name))?;
    // Relative names: GNU tar reads "C:" as a remote host.
    let packed = "worker-source.tar.gz";
    run(Command::new("tar")
        .args(["-czf", packed, "worker-source"])
        .env("COPYFILE_DISABLE", "1")
        .current_dir(&job))?;
    copy(&job.join(packed), &out.join(packed))?;
    fs::remove_dir_all(&job)?;
    Ok(())
}

/// The project's licences, and those of each of its crates that has its own.
fn licences(root: &Path, out: &Path) -> Result<()> {
    for file in ["LICENSE", "NOTICE", "THIRD-PARTY-NOTICES.txt"] {
        copy(&root.join(file), &out.join(file))?;
    }
    for program in PROGRAMS {
        for folder in dependencies(root, program)?.local {
            let name = folder.file_name().ok_or("a crate without a folder")?;
            for entry in fs::read_dir(&folder)? {
                let file = entry?.file_name();
                let file = file.to_string_lossy();
                if file.starts_with("LICENSE") || file == "NOTICE" {
                    let to = format!("{}-{file}.txt", name.to_string_lossy());
                    copy(&folder.join(&*file), &out.join(to))?;
                }
            }
        }
    }
    Ok(())
}

/// A workspace in `tree` that builds the workers: their crates, the Unicorn
/// build and the crates.io archives they need on this platform.
fn worker_sources(root: &Path, tree: &Path) -> Result<()> {
    let mut found = dependencies(root, WORKERS[0])?;
    for worker in &WORKERS[1..] {
        let more = dependencies(root, worker)?;
        found.local.extend(more.local);
        found.registry.extend(more.registry);
    }
    // What a bundled crate's tests use: cargo reads their manifests too.
    found.local.push(root.join("crates/mutated-input"));
    found.local.sort_unstable();
    found.local.dedup();
    found.registry.sort_unstable();
    found.registry.dedup();
    let mut members = Vec::new();
    for folder in &found.local {
        let relative = folder.strip_prefix(root)?;
        copy(folder, &tree.join(relative))?;
        let parts: Vec<_> = relative.iter().map(|p| p.to_string_lossy()).collect();
        members.push(format!("\"{}\"", parts.join("/")));
    }
    copy(&root.join("tools/unicorn"), &tree.join("tools/unicorn"))?;
    for file in ["Cargo.lock", "NOTICE"] {
        copy(&root.join(file), &tree.join(file))?;
    }
    fs::write(
        tree.join("Cargo.toml"),
        format!(
            "[workspace]\nmembers = [{}]\nresolver = \"2\"\n[profile.release]\ndebug = 1\n\
             [workspace.lints.clippy]\nundocumented_unsafe_blocks = \"deny\"\n",
            members.join(",")
        ),
    )?;
    fs::write(tree.join("README.md"), include_str!("worker-sources.md"))?;
    for archive in found.registry {
        let cache = cargo_home()?.join("registry/cache");
        let file = fs::read_dir(&cache)?
            .filter_map(|index| Some(index.ok()?.path().join(&archive)))
            .find(|file| file.is_file())
            .ok_or(format!("{archive} is not in {}", cache.display()))?;
        copy(&file, &tree.join("dependencies").join(&archive))?;
    }
    Ok(())
}

struct Dependencies {
    /// Folders of this repository's crates.
    local: Vec<PathBuf>,
    /// File names of the archives from crates.io.
    registry: Vec<String>,
}

/// Every crate `program` is built from on this platform, itself included.
fn dependencies(root: &Path, program: &str) -> Result<Dependencies> {
    let compiler = run(Command::new("rustc").arg("-vV"))?;
    let host = compiler
        .lines()
        .find_map(|line| line.strip_prefix("host: "))
        .ok_or("rustc names no host")?;
    let tree = run(Command::new("cargo")
        .args(["tree", "--locked", "--offline", "-p", program])
        .args(["-e", "normal,build", "--prefix", "none", "--target", host])
        .current_dir(root))?;
    let mut found = Dependencies {
        local: Vec::new(),
        registry: Vec::new(),
    };
    // A line is "name v1.2.3", followed by " (folder)" for a local crate and
    // by " (*)" when the crate was listed before.
    let mut lines: Vec<&str> = tree.lines().map(|l| l.trim_end_matches(" (*)")).collect();
    lines.sort_unstable();
    lines.dedup();
    for line in lines.into_iter().filter(|l| !l.is_empty()) {
        let mut words = line.splitn(3, ' ');
        let (Some(name), Some(version)) = (words.next(), words.next()) else {
            return Err(format!("cargo tree wrote {line:?}").into());
        };
        let version = version.trim_start_matches('v');
        match words.next().filter(|rest| *rest != "(proc-macro)") {
            None => found.registry.push(format!("{name}-{version}.crate")),
            Some(rest) => {
                let folder = rest.trim_start_matches("(proc-macro) ");
                let folder = folder.trim_start_matches('(').trim_end_matches(')');
                found.local.push(folder.into());
            }
        }
    }
    Ok(found)
}

fn cargo_home() -> Result<PathBuf> {
    if let Some(home) = env::var_os("CARGO_HOME") {
        return Ok(home.into());
    }
    let user = env::var_os("HOME").or_else(|| env::var_os("USERPROFILE"));
    Ok(PathBuf::from(user.ok_or("set CARGO_HOME")?).join(".cargo"))
}

/// Copy a file, or a folder without its build output.
fn copy(from: &Path, to: &Path) -> Result<()> {
    if from.is_dir() {
        for entry in fs::read_dir(from)? {
            let entry = entry?;
            if entry.file_name() != "target" {
                copy(&entry.path(), &to.join(entry.file_name()))?;
            }
        }
        return Ok(());
    }
    if let Some(folder) = to.parent() {
        fs::create_dir_all(folder)?;
    }
    fs::copy(from, to).map_err(|e| format!("{}: {e}", from.display()))?;
    Ok(())
}

fn run(command: &mut Command) -> Result<String> {
    let out = command.output()?;
    if !out.status.success() {
        let error = String::from_utf8_lossy(&out.stderr);
        return Err(format!("{command:?} failed: {error}").into());
    }
    Ok(String::from_utf8(out.stdout)?)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Cargo resolves and checks the staged tree on its own, so a crate or a
    /// source file that is not in the bundle fails here.
    #[test]
    fn the_worker_builds_from_its_bundled_sources() {
        let root = repository();
        let job = env::temp_dir().join(format!("worker-source-test-{}", std::process::id()));
        let tree = job.join("worker-source");
        worker_sources(root, &tree).unwrap();
        for file in [
            "build.sh",
            "build.ps1",
            "version.env",
            "unicorn.patch",
            "shims/timer.rs",
            "a64.patch",
            "shims/a64.c",
        ] {
            assert!(tree.join("tools/unicorn").join(file).is_file(), "{file}");
        }
        for worker in WORKERS {
            run(Command::new("cargo")
                .args(["check", "--offline", "-p", worker])
                .env("CARGO_TARGET_DIR", job.join("target"))
                .current_dir(&tree))
            .unwrap();
        }
        fs::remove_dir_all(&job).unwrap();
    }

    #[test]
    fn every_crate_with_a_licence_ships_it() {
        let root = repository();
        let out = env::temp_dir().join(format!("licences-test-{}", std::process::id()));
        fs::create_dir_all(&out).unwrap();
        licences(root, &out).unwrap();
        for file in [
            "LICENSE",
            "cortexsim-core-NOTICE.txt",
            "unicorn-worker-LICENSE.txt",
            "unicorn-a64-LICENSE.txt",
            "hypervisor-worker-LICENSE-MIT.txt",
            "cpu-LICENSE-MIT.txt",
            "error-LICENSE-MIT.txt",
            "gic-LICENSE-MIT.txt",
        ] {
            assert!(out.join(file).is_file(), "{file}");
        }
        fs::remove_dir_all(&out).unwrap();
    }
}
