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
    pub recordings: Recordings,
}

/// Where the files go of a run that no recording was chosen for, and what of
/// them stays.
#[derive(Clone, Debug)]
pub struct Recordings {
    pub folder: PathBuf,
    pub keep: Keep,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Keep {
    /// The events of the newest this many runs. A run goes on without its file.
    Newest(usize),
    /// The events and the telemetry of every run but a bench's, and no run
    /// without them.
    All,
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
#[cfg(test)]
thread_local! {
    /// What the running test keeps its recordings in, in place of the app's.
    static KEPT_BY_TEST: std::cell::RefCell<Option<Recordings>> = Default::default();
}

/// Keep all recordings in `folder` until the thread of the test ends.
#[cfg(test)]
pub(crate) fn keep_all_in(folder: &Path) {
    KEPT_BY_TEST.set(Some(Recordings {
        folder: folder.to_owned(),
        keep: Keep::All,
    }));
}

/// What the app set; else the newest few logs in `SWEEPERSIM_RECORDINGS_DIR`,
/// else in the user's application data.
pub(crate) fn recordings() -> Recordings {
    let set = |name| {
        std::env::var_os(name)
            .filter(|v| !v.is_empty())
            .map(PathBuf::from)
    };
    // An hour's run fills some 100 MB.
    let newest = |folder| Recordings {
        folder,
        keep: Keep::Newest(10),
    };
    #[cfg(test)]
    if let Some(kept) = KEPT_BY_TEST.with_borrow(Clone::clone) {
        return kept;
    }
    if cfg!(test) {
        return newest(std::env::temp_dir().join("sweepersim-test-recordings"));
    }
    if let Some(places) = places() {
        return places.recordings.clone();
    }
    newest(set("SWEEPERSIM_RECORDINGS_DIR").unwrap_or_else(|| {
        let data = if cfg!(windows) {
            set("LOCALAPPDATA")
        } else {
            set("XDG_DATA_HOME").or_else(|| set("HOME").map(|h| h.join(".local/share")))
        };
        data.unwrap_or_else(std::env::temp_dir)
            .join("sweepersim/recordings")
    }))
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
