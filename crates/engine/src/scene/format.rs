// SPDX-License-Identifier: Apache-2.0
//! The version of the scene format and the members it has. The page of the
//! format is `docs/scene-format.md`.

use crate::messages::Message;
use sweepersim_error::Error;

/// The version of the scene format this program reads.
pub(crate) const VERSION: u64 = 1;

/// Every member a scene file may have. `comment` is for whoever reads the file.
/// `wall` and `stairs` are read by nothing, and
/// a file that has them is not told about them.
const MEMBERS: [&str; 21] = [
    "version",
    "width",
    "height",
    "cell",
    "grid",
    "dockApproach",
    "dock",
    "dockFile",
    "drop",
    "magneticFieldUt",
    "mesh",
    "surface",
    "soft",
    "view",
    "name",
    "description",
    "comment",
    "segments",
    "start",
    "wall",
    "stairs",
];

/// Refuses a scene newer than this program. A scene without `version` is the
/// first.
pub(crate) fn check_version(members: &[(&str, &str)]) -> Result<(), Error> {
    for (_, value) in members.iter().filter(|(name, _)| *name == "version") {
        match value.parse::<u64>() {
            Ok(VERSION) => {}
            Ok(version) if version > VERSION => {
                return Err(Error::damaged(Message::FormatSceneNewer { version }.text()))
            }
            _ => return Err(Error::damaged("scene version is not a whole number from 1")),
        }
    }
    Ok(())
}

/// [`check_version`] for a scene already read: `value` is the text of its
/// `version` member.
pub fn check_scene_version(value: &str) -> Result<(), Error> {
    check_version(&[("version", value)])
}

/// The members of a scene that nothing reads, in the file's order.
pub(crate) fn unread<'a>(members: &[(&'a str, &str)]) -> Vec<&'a str> {
    members
        .iter()
        .map(|(name, _)| *name)
        .filter(|name| !MEMBERS.contains(name))
        .collect()
}
