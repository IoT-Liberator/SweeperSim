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

/// Where the app records the runs that no file was chosen for, of which the
/// newest ten stay, and what it records of them.
#[derive(Clone, Debug)]
pub struct Recordings {
    pub folder: PathBuf,
    /// The telemetry and beside it the events, and no run without them, as
    /// the macOS app records; else the events alone, which a run goes on
    /// without.
    pub telemetry: bool,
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
/// `file`, which a program of the desktop is to open, or that it is not there.
/// It looks at the disk: not for the window's thread.
pub fn present(file: PathBuf) -> Result<PathBuf, String> {
    if file.is_file() {
        Ok(file)
    } else {
        Err(crate::strings::error_missing_file(
            &file.display().to_string(),
        ))
    }
}
/// The third-party notices of the program.
pub fn notices() -> PathBuf {
    notices_of(&root())
}
/// Where the packages put them, seen from the folder of the program's files:
/// the Windows installer in `Licenses`, the Linux packages in the prefix's
/// `share`; a build tree has them at the top.
fn notices_of(root: &Path) -> PathBuf {
    const FILE: &str = "THIRD-PARTY-NOTICES.txt";
    let shared = root
        .ancestors()
        .nth(2)
        .map(|prefix| prefix.join("share/licenses/org.iot_liberator.SweeperSim"));
    [Some(root.join("Licenses")), shared]
        .into_iter()
        .flatten()
        .map(|folder| folder.join(FILE))
        .find(|file| file.is_file())
        .unwrap_or_else(|| root.join(FILE))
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

/// Record telemetry in `folder` until the thread of the test ends.
#[cfg(test)]
pub(crate) fn keep_telemetry_in(folder: &Path) {
    KEPT_BY_TEST.set(Some(Recordings {
        folder: folder.to_owned(),
        telemetry: true,
    }));
}

/// What the app set; else the events, in `SWEEPERSIM_RECORDINGS_DIR` or else in
/// the user's application data.
pub(crate) fn recordings() -> Recordings {
    let set = |name| {
        std::env::var_os(name)
            .filter(|v| !v.is_empty())
            .map(PathBuf::from)
    };
    let events = |folder| Recordings {
        folder,
        telemetry: false,
    };
    #[cfg(test)]
    if let Some(kept) = KEPT_BY_TEST.with_borrow(Clone::clone) {
        return kept;
    }
    if cfg!(test) {
        return events(std::env::temp_dir().join("sweepersim-test-recordings"));
    }
    if let Some(places) = places() {
        return places.recordings.clone();
    }
    events(set("SWEEPERSIM_RECORDINGS_DIR").unwrap_or_else(|| {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_file_that_is_not_there_is_named() {
        let lost = PathBuf::from("no-such-folder/page.html");
        let why = present(lost.clone()).unwrap_err();
        assert!(why.contains("page.html"), "{why}");
        let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("Cargo.toml");
        assert_eq!(present(manifest.clone()), Ok(manifest));
    }

    #[test]
    fn the_notices_are_found_where_each_package_puts_them() {
        let top = std::env::temp_dir().join(format!("notices-{}", std::process::id()));
        for (program, notices) in [
            ("windows", "windows/Licenses"),
            (
                "linux/lib/sweepersim",
                "linux/share/licenses/org.iot_liberator.SweeperSim",
            ),
            ("tree", "tree"),
        ] {
            let file = top.join(notices).join("THIRD-PARTY-NOTICES.txt");
            std::fs::create_dir_all(top.join(program)).unwrap();
            std::fs::create_dir_all(file.parent().unwrap()).unwrap();
            std::fs::write(&file, "").unwrap();
            assert_eq!(notices_of(&top.join(program)), file);
        }
        std::fs::remove_dir_all(top).unwrap();
    }
}
