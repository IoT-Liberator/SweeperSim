// SPDX-License-Identifier: Apache-2.0
//! Where the program's files are.
use std::{
    path::{Path, PathBuf},
    sync::OnceLock,
};

/// Where an app whose files do not lie beside its program has them.
#[derive(Clone, Debug)]
pub struct Places {
    /// The folder with `scenes`, `robots` and `Viewer`.
    pub resources: PathBuf,
    /// The example libraries, and the ARM emulator with its shims.
    pub libraries: PathBuf,
    /// Where the events of a run go that no recording was chosen for.
    pub recordings: PathBuf,
}

static PLACES: OnceLock<Places> = OnceLock::new();

/// Say where the files are, before anything else of this crate is asked for.
/// Without a call they are looked for around the program; the first call holds.
pub fn set_places(places: Places) {
    let _ = PLACES.set(places);
}

pub(crate) fn places() -> Option<&'static Places> {
    PLACES.get()
}

/// The folder of the example libraries.
pub(crate) fn libraries() -> PathBuf {
    places().map_or_else(output, |places| places.libraries.clone())
}

/// The folder of the files that come with the program, looked for once.
pub fn root() -> PathBuf {
    if let Some(places) = places() {
        return places.resources.clone();
    }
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
/// The page that shows a recording, where the program was installed with it.
pub fn viewer() -> PathBuf {
    let root = root();
    // The Windows installer puts it beside the program; a build tree and the
    // Linux packages keep the folder of the sources.
    let installed = root.join("Viewer");
    let folder = if installed.is_dir() {
        installed
    } else {
        root.join("tools").join("telemetry")
    };
    folder.join("telemetry-view.html")
}
pub fn output() -> PathBuf {
    std::env::current_exe()
        .unwrap()
        .parent()
        .unwrap()
        .to_owned()
}
/// Where the events of a run go that no recording was chosen for:
/// `SWEEPERSIM_RECORDINGS_DIR`, else the user's application data.
pub(crate) fn recordings() -> PathBuf {
    let set = |name| {
        std::env::var_os(name)
            .filter(|v| !v.is_empty())
            .map(PathBuf::from)
    };
    if cfg!(test) {
        return std::env::temp_dir().join("sweepersim-test-recordings");
    }
    if let Some(places) = places() {
        return places.recordings.clone();
    }
    set("SWEEPERSIM_RECORDINGS_DIR").unwrap_or_else(|| {
        let data = if cfg!(windows) {
            set("LOCALAPPDATA")
        } else {
            set("XDG_DATA_HOME").or_else(|| set("HOME").map(|h| h.join(".local/share")))
        };
        data.unwrap_or_else(std::env::temp_dir)
            .join("sweepersim/recordings")
    })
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
    beside(&libraries(), "minimal_universal")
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
