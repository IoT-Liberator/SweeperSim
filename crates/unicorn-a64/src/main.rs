// SPDX-License-Identifier: GPL-2.0-only
//! sweepersim-unicorn-a64-worker: the guest of the hypervisor worker on an
//! emulated ARM64 processor, for a computer that cannot virtualise one.
//!
//! `sweepersim-unicorn-a64-worker --shm NAME --session HEX [--wake pipe|address]
//! [--unicorn-dir DIR]` speaks the hypervisor worker's protocol. DIR holds the
//! ARM64 Unicorn and its shim; without it they are looked for where a build
//! or a package puts them, from this program's folder.

use std::path::{Path, PathBuf};
use std::process::ExitCode;
use sweepersim_error::{Context, Error};
use sweepersim_hypervisor_worker::serve::{serve_over, Cpu};
use sweepersim_unicorn_a64::{Engine, Settings, Unicorn, KERNEL_ARGUMENTS};
use sweepersim_worker_link::endpoint::WorkerArgs;
use sweepersim_worker_link::IpcError;

const NAME: &str = "sweepersim-unicorn-a64-worker";

fn directory(rest: &[String]) -> Result<PathBuf, Error> {
    match rest {
        [] => {
            let program = std::env::current_exe().context("find this program")?;
            Ok(packed(&program))
        }
        [option, directory] if option == "--unicorn-dir" => Ok(directory.into()),
        _ => Err(Error::fault(format!("unknown options {rest:?}"))),
    }
}

/// The libraries' folder beside `program`: `a64` in a build of the sources,
/// `worker/a64` in the Linux and Windows packages, `../Frameworks/a64` in the
/// Mac app.
fn packed(program: &Path) -> PathBuf {
    let folder = program.parent().unwrap_or(Path::new("."));
    ["a64", "worker/a64", "../Frameworks/a64"]
        .into_iter()
        .map(|place| folder.join(place))
        .find(|place| place.is_dir())
        .unwrap_or_else(|| folder.join("a64"))
}

fn run() -> Result<(), Error> {
    let args = WorkerArgs::parse(std::env::args().skip(1))
        .map_err(|e| Error::fault(e.to_string()).caused_by(e))?;
    let directory = directory(&args.rest)?;
    // The host's death, or its close of our stdin, ends us even while the main
    // thread is inside the engine.
    sweepersim_worker_link::lifetime::exit_when_stdin_closes(args.wake)
        .map_err(|e| Error::fault(format!("no stdin watcher ({e})")).caused_by(e))?;
    sweepersim_worker_link::priority::raise(NAME);
    let cpu = Cpu {
        make: move || Engine::new(Unicorn::open(&directory)?, Settings::default()),
        kernel_arguments: KERNEL_ARGUMENTS,
        awaited: true,
    };
    match serve_over(&args, cpu) {
        Ok(()) | Err(IpcError::HostGone) => Ok(()),
        Err(e) => Err(e.into()),
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{NAME}: {e}");
            ExitCode::from(2)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_libraries_are_found_where_a_package_puts_them() {
        let root = std::env::temp_dir().join(format!("a64-packed-{}", std::process::id()));
        for (program, libraries) in [
            ("linux/lib/worker-program", "linux/lib/worker/a64"),
            ("App/MacOS/worker-program", "App/MacOS/../Frameworks/a64"),
            ("build/release/worker-program", "build/release/a64"),
        ] {
            let program = root.join(program);
            std::fs::create_dir_all(program.parent().unwrap()).unwrap();
            std::fs::create_dir_all(root.join(libraries)).unwrap();
            assert_eq!(packed(&program), root.join(libraries));
        }
        std::fs::remove_dir_all(&root).unwrap();
    }
}
