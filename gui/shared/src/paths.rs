// SPDX-License-Identifier: Apache-2.0
//! Where the program's files are.
use std::{
    path::{Path, PathBuf},
    sync::OnceLock,
};

/// The folder of the files that come with the program, looked for once.
pub fn root() -> PathBuf {
    static ROOT: OnceLock<PathBuf> = OnceLock::new();
    ROOT.get_or_init(|| {
        let program = std::env::current_exe().unwrap();
        let beside = program.parent().unwrap();
        if beside.join("scenes/packaged.txt").is_file() {
            return beside.to_owned();
        }
        // In a build tree: target/<profile>/<program>.
        program.ancestors().nth(3).unwrap().to_owned()
    })
    .clone()
}
/// Where checks write: the build tree's `target`, or for an installed program
/// the temporary folder, since an uninstall would leave them in its own.
pub fn check_output() -> PathBuf {
    let build = root().join("target");
    if std::env::current_exe().unwrap().starts_with(&build) {
        build
    } else {
        std::env::temp_dir().join("sweepersim-probes")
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
    root().join("scenes").join("bathroom").join("bathroom.json")
}
/// The example firmware libraries the apps bring; the engine says which of
/// them a robot is offered.
pub(crate) fn examples() -> impl Iterator<Item = &'static str> {
    include_str!("../../../examples/packaged-libraries.txt")
        .lines()
        .filter(|line| !line.is_empty() && !line.starts_with('#'))
}
/// The smallest example: one library that is the whole robot, for any robot.
#[cfg(not(test))]
pub fn library() -> PathBuf {
    beside(&output(), "minimal_universal")
}
#[cfg(test)]
pub fn library() -> PathBuf {
    crate::test_libraries::built("minimal_universal")
}
/// The shared library `name` in `folder`, as this platform names it.
pub(crate) fn beside(folder: &Path, name: &str) -> PathBuf {
    folder.join(format!(
        "{}{name}{}",
        std::env::consts::DLL_PREFIX,
        std::env::consts::DLL_SUFFIX
    ))
}
