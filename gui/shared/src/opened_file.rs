// SPDX-License-Identifier: Apache-2.0
//! What a file dropped on the window, or handed to an app, is opened as, by the
//! rule of the Mac app: a scene opens, a robot's description is offered on the
//! session settings. It looks at names only, never at the disk.
use std::{
    ffi::OsString,
    path::{Path, PathBuf},
};

#[derive(Clone, PartialEq, Debug)]
pub enum OpenedFile {
    Scene(PathBuf),
    Robot(PathBuf),
}

impl OpenedFile {
    pub fn of(path: &Path) -> Option<Self> {
        let extension = path.extension()?.to_str()?;
        if extension.eq_ignore_ascii_case("json") {
            Some(Self::Scene(path.to_owned()))
        } else if extension.eq_ignore_ascii_case("sdf") {
            Some(Self::Robot(path.to_owned()))
        } else {
            None
        }
    }

    /// The first of `files` that is opened as something.
    pub fn first(files: impl IntoIterator<Item = PathBuf>) -> Option<Self> {
        files.into_iter().find_map(|file| Self::of(&file))
    }

    /// What dropped `files` are opened as, or what to say where none of them
    /// is anything; none without a file.
    pub fn dropped(files: impl IntoIterator<Item = PathBuf>) -> Option<Result<Self, String>> {
        let mut files = files.into_iter().peekable();
        let named = files.peek()?.file_name().unwrap_or_default();
        let named = named.to_string_lossy().into_owned();
        Some(Self::first(files).ok_or_else(|| crate::strings::error_not_opened(&named)))
    }

    /// The file a command line names without an option; `args` are those after
    /// the program's name, `valued` the options whose value is the next one.
    pub fn on_command_line(
        args: impl IntoIterator<Item = OsString>,
        valued: &[&str],
    ) -> Option<Self> {
        let mut args = args.into_iter();
        while let Some(arg) = args.next() {
            let text = arg.to_string_lossy();
            if valued.contains(&&*text) {
                args.next();
            } else if !text.starts_with('-') {
                return Self::of(Path::new(&arg));
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_scene_and_a_robot_s_description_are_opened_and_nothing_else() {
        let of = |name: &str| OpenedFile::of(Path::new(name));
        assert_eq!(
            of("a/House.JSON"),
            Some(OpenedFile::Scene("a/House.JSON".into()))
        );
        assert_eq!(of("robot.sdf"), Some(OpenedFile::Robot("robot.sdf".into())));
        for other in ["notes.txt", "json", ".json", "scene"] {
            assert_eq!(of(other), None, "{other}");
        }
        let files = ["a.txt", "b.sdf", "c.json"].map(PathBuf::from);
        assert_eq!(
            OpenedFile::first(files),
            Some(OpenedFile::Robot("b.sdf".into()))
        );
    }

    #[test]
    fn a_dropped_file_that_is_neither_is_said() {
        let dropped = |names: &[&str]| OpenedFile::dropped(names.iter().map(PathBuf::from));
        let why = dropped(&["a/README.md"]).unwrap().unwrap_err();
        assert!(why.starts_with("README.md "), "{why}");
        let scene = OpenedFile::Scene("c.json".into());
        assert_eq!(dropped(&["a.md", "c.json"]), Some(Ok(scene)));
        assert_eq!(dropped(&[]), None);
    }

    #[test]
    fn a_command_line_names_a_file_without_an_option() {
        let line = |args: &[&str]| {
            OpenedFile::on_command_line(args.iter().map(Into::into), &["--profile"])
        };
        assert_eq!(
            line(&["--preview", "a.json"]),
            Some(OpenedFile::Scene("a.json".into()))
        );
        // An option's value is not the file.
        assert_eq!(line(&["--profile", "board.json"]), None);
        assert_eq!(line(&["--self-test"]), None);
    }
}
