// SPDX-License-Identifier: Apache-2.0
//! What is said of the members of a user's files that nothing reads, so that a
//! misspelt name does not pass in silence.

use std::path::Path;

pub use crate::scene::format::check_scene_version;

use crate::messages::Message;

/// The most names one sentence lists, and the most characters of one name.
const NAMES: usize = 20;
const LENGTH: usize = 80;

/// One sentence for each file that has members nothing reads: the scene, the
/// description of `robot` (an id or a file) and the station the scene stands.
/// A file that cannot be read says so when it is loaded, not here.
pub fn unread_members(scene: Option<&Path>, robot: Option<&str>) -> Vec<String> {
    let chosen =
        crate::description::resolve_value(robot.unwrap_or(crate::description::default_id())).ok();
    let mut said = Vec::new();
    if let Some(scene) = scene {
        let text = crate::scene::json::read_bounded(&scene.to_path_buf()).unwrap_or_default();
        if let Ok(members) = crate::scene::json::json_members(&text) {
            tell(
                &mut said,
                &scene.display().to_string(),
                crate::scene::format::unread(&members),
            );
        }
    }
    if let Some(chosen) = &chosen {
        tell(&mut said, &chosen.source, unread_elements(chosen.text()));
        // A station of the robot's own stands in place of the scene's.
        let file = scene
            .filter(|_| chosen.robot.station.is_none())
            .and_then(station_file);
        if let Some(file) = file {
            let text = crate::scene::json::read_bounded(&file).unwrap_or_default();
            tell(
                &mut said,
                &file.display().to_string(),
                unread_elements(&text),
            );
        }
    }
    said
}

fn station_file(scene: &Path) -> Option<std::path::PathBuf> {
    let command = crate::scene::json::scene_file(scene).ok()?;
    let spec = crate::scene::command::SceneSpec::parse(&command).ok()?;
    spec.ground.dock.map(|dock| dock.file)
}

fn unread_elements(sdf: &str) -> Vec<String> {
    let Ok(document) = roxmltree::Document::parse(sdf) else {
        return Vec::new();
    };
    let model = document
        .root_element()
        .children()
        .find(|n| n.has_tag_name("model"));
    model.map_or_else(Vec::new, crate::description::format::unread)
}

fn tell(said: &mut Vec<String>, file: &str, names: Vec<impl AsRef<str>>) {
    if names.is_empty() {
        return;
    }
    let short = |name: &str| match name.char_indices().nth(LENGTH) {
        Some((end, _)) => format!("{}…", &name[..end]),
        None => name.to_string(),
    };
    let mut list: Vec<String> = names
        .iter()
        .take(NAMES)
        .map(|name| short(name.as_ref()))
        .collect();
    if names.len() > NAMES {
        list.push("…".into());
    }
    said.push(
        Message::FormatUnread {
            file,
            names: &list.join(", "),
        }
        .text(),
    );
}
