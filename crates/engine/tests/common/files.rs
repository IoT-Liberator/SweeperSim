// SPDX-License-Identifier: Apache-2.0
//! Scratch directories and library file names, for tests and `crates/compare-runs`.
use std::{
    env, fs,
    path::{Path, PathBuf},
    sync::atomic::{AtomicU32, Ordering},
};

pub struct Scratch(pub PathBuf);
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

/// An example library that Cargo built with the running test.
pub fn built_library(name: &str) -> PathBuf {
    let exe = env::current_exe().unwrap();
    let deps = exe.parent().unwrap();
    // Cargo puts test executables in deps/ or build/<crate>/<hash>/out/.
    // Use the example from this profile only, never a library from PATH.
    let profile = deps
        .ancestors()
        .find(|p| p.ends_with("build") || p.ends_with("deps"))
        .and_then(Path::parent)
        .unwrap_or(deps);
    [library(deps, name), library(profile, name)]
        .into_iter()
        .find(|p| p.exists())
        .unwrap_or_else(|| panic!("{name} is not built next to {}", deps.display()))
}

pub fn library(dir: &Path, name: &str) -> PathBuf {
    dir.join(format!(
        "{}{name}{}",
        env::consts::DLL_PREFIX,
        env::consts::DLL_SUFFIX
    ))
}
