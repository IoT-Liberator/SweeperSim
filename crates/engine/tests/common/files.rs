// SPDX-License-Identifier: Apache-2.0
//! Scratch directories and library file names, for tests and `crates/compare-runs`.
use std::{
    env, fs,
    path::{Path, PathBuf},
    sync::atomic::{AtomicU32, Ordering},
};

#[allow(dead_code)] // Some test programs only name files.
pub struct Scratch(pub PathBuf);
#[allow(dead_code)]
impl Scratch {
    pub fn new() -> Self {
        // Tests run side by side in one process, so a clock is not enough.
        static NEXT: AtomicU32 = AtomicU32::new(0);
        let path = env::temp_dir().join(format!(
            "sweepersim-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir(&path).unwrap();
        Self(path)
    }
}
impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

/// Compiles a C source against the firmware headers into the library `out`.
#[allow(dead_code)]
pub fn compile_c_library(source: &Path, out: &Path) {
    let headers = Path::new(env!("CARGO_MANIFEST_DIR")).join("../firmware/include");
    let mut compiler = std::process::Command::new(if cfg!(windows) { "clang" } else { "cc" });
    // Code in a Windows library can always be moved; clang refuses the option there.
    compiler.args(if cfg!(windows) {
        &["-shared"][..]
    } else {
        &["-shared", "-fPIC"]
    });
    compiler
        .arg("-I")
        .arg(headers)
        .arg("-o")
        .arg(out)
        .arg(source);
    assert!(
        compiler.status().unwrap().success(),
        "{} does not compile",
        source.display()
    );
}

pub fn library(dir: &Path, name: &str) -> PathBuf {
    dir.join(format!(
        "{}{name}{}",
        env::consts::DLL_PREFIX,
        env::consts::DLL_SUFFIX
    ))
}

/// The folder Cargo built into (`target/PROFILE`). A test runs from `deps` in it
/// or, with a newer Cargo, from `build/PACKAGE/HASH/out`.
#[allow(dead_code)]
pub fn build_dir() -> PathBuf {
    let test = env::current_exe().unwrap();
    let inner = |dir: &&Path| dir.ends_with("deps") || dir.ends_with("build");
    let inner = test.ancestors().find(inner).expect("a test run by Cargo");
    inner.parent().unwrap().to_path_buf()
}

/// The library `name` that Cargo built for this run, put beside the programs
/// in `dir` (`target/PROFILE`), where the tests and the programs look for it.
/// A library built only as a dependency of the tests stays in `dir/deps` or in
/// `dir/build/PACKAGE/HASH/out`; the newest one wins.
#[allow(dead_code)] // crates/compare-runs only names files.
pub fn built(dir: &Path, name: &str) -> PathBuf {
    static NEXT: AtomicU32 = AtomicU32::new(0);
    let beside = library(dir, name);
    let file = beside.file_name().expect("a library name");
    let entries = |dir: PathBuf| {
        fs::read_dir(dir)
            .into_iter()
            .flatten()
            .flatten()
            .map(|e| e.path())
    };
    let outputs = entries(dir.join("build"))
        .flat_map(entries)
        .map(|hash| hash.join("out").join(file));
    let time = |path: &Path| fs::metadata(path).and_then(|m| m.modified()).ok();
    let newest = outputs
        .chain([dir.join("deps").join(file)])
        .filter_map(|path| Some((time(&path)?, path)))
        .max();
    match newest {
        Some((when, path)) if time(&beside).map_or(true, |have| have < when) => {
            // Tests run side by side: put it there whole or not at all.
            let part = dir.join(format!(
                ".{name}-{}-{}",
                std::process::id(),
                NEXT.fetch_add(1, Ordering::Relaxed)
            ));
            fs::copy(&path, &part).unwrap();
            fs::rename(&part, &beside).unwrap();
        }
        _ => {}
    }
    assert!(
        beside.is_file(),
        "Cargo built no {} under {}",
        file.to_string_lossy(),
        dir.display()
    );
    beside
}
