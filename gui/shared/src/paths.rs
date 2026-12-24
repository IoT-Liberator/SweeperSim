// SPDX-License-Identifier: Apache-2.0
//! Where the program's files are.
use std::path::{Path, PathBuf};

pub fn root() -> PathBuf {
    let dir = std::env::current_exe().unwrap();
    let dir = dir.parent().unwrap();
    if dir.join("robots/s50/robot").is_dir() {
        return dir.to_owned();
    }
    std::env::current_exe()
        .unwrap()
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_owned()
}
/// The installed application tree is read-only under Flatpak.
pub fn check_output() -> PathBuf {
    if cfg!(target_os = "linux") && Path::new("/.flatpak-info").exists() {
        std::env::temp_dir().join("sweepersim-probes")
    } else {
        root().join("target")
    }
}
pub fn output() -> PathBuf {
    std::env::current_exe()
        .unwrap()
        .parent()
        .unwrap()
        .to_owned()
}
pub fn example() -> PathBuf {
    root().join("scenes/room.json")
}
/// The example firmware libraries the apps bring; the engine says which of
/// them a robot is offered.
pub(crate) const EXAMPLES: [&str; 3] = ["sweep_s50", "sweep_k10plus", "minimal_universal"];
/// The smallest example: one library that is the whole robot, for any robot.
pub fn library() -> PathBuf {
    beside(&output(), "minimal_universal")
}
/// The shared library `name` in `folder`, as this platform names it.
pub(crate) fn beside(folder: &Path, name: &str) -> PathBuf {
    folder.join(format!(
        "{}{name}{}",
        std::env::consts::DLL_PREFIX,
        std::env::consts::DLL_SUFFIX
    ))
}
