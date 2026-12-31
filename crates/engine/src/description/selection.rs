// SPDX-License-Identifier: Apache-2.0
//! Which robot: built-in ids, and what one value names, a built-in model or
//! a description file.

use super::*;
use sweepersim_error::{Context, Error};

impl Robot {
    /// What it is called: the registry's title of a built-in model, else the
    /// model's name.
    pub(crate) fn title(&self) -> &str {
        sweepersim_robot_catalog::ROBOTS
            .iter()
            .find(|r| r.name == self.name)
            .map_or(&self.name, |r| r.title)
    }
}

/// The robot models embedded in the executable: canonical id (the SDF model
/// name) and text, in the order of `robots/registry.tsv`. Selected by id,
/// ignoring case and hyphen/underscore.
pub(super) const BUILT_INS: [(&str, &str); sweepersim_robot_catalog::ROBOTS.len()] = built_ins();

const fn built_ins() -> [(&'static str, &'static str); sweepersim_robot_catalog::ROBOTS.len()] {
    let mut all = [("", ""); sweepersim_robot_catalog::ROBOTS.len()];
    let mut i = 0;
    while i < all.len() {
        all[i] = (
            sweepersim_robot_catalog::ROBOTS[i].name,
            sweepersim_robot_catalog::ROBOTS[i].sdf,
        );
        i += 1;
    }
    all
}

pub(super) const fn built_in_ids() -> [&'static str; BUILT_INS.len()] {
    let mut ids = [""; BUILT_INS.len()];
    let mut i = 0;
    while i < BUILT_INS.len() {
        ids[i] = BUILT_INS[i].0;
        i += 1;
    }
    ids
}

pub(super) const BUILT_IN_IDS: [&str; BUILT_INS.len()] = built_in_ids();

/// The ids `--robot ID` accepts, in a stable order; the first one is the
/// default (the Roborock S50, which is what no `--robot` selects).
pub fn builtin_model_ids() -> &'static [&'static str] {
    &BUILT_IN_IDS
}

/// One-line rule of the option, for the help texts.
pub const RULE: &str = concat!(
    "ID is ",
    sweepersim_robot_catalog::id_list!(),
    " (case and -/_ ignored); a value with / or ending in .sdf is a file first, any other value an id first, then a file"
);

/// A resolved model: what `--robot` / `SWEEPERSIM_ROBOT` named.
#[derive(Debug)]
pub struct Selected {
    pub robot: Robot,
    /// `builtin:<id>` for an embedded model, else the file as it was named.
    pub source: String,
    pub(super) text: String,
    /// Where the model is that the file includes, and what it changes.
    pub(crate) base: Option<include::Base>,
    pub(crate) changes: Vec<include::Change>,
}

impl Selected {
    /// The canonical id: the SDF model name of what was loaded.
    pub fn id(&self) -> &str {
        &self.robot.name
    }

    /// The SDF text this model was read from.
    pub fn text(&self) -> &str {
        &self.text
    }
}

pub(super) fn key(id: &str) -> String {
    id.to_ascii_lowercase().replace('-', "_")
}

pub(super) fn built_in(value: &str) -> Option<Result<Selected, Error>> {
    let (id, text) = BUILT_INS.iter().find(|(id, _)| key(id) == key(value))?;
    Some(Robot::parse(text).map(|robot| Selected {
        robot,
        source: format!("builtin:{id}"),
        text: (*text).into(),
        base: None,
        changes: Vec::new(),
    }))
}

pub(super) fn from_file(value: &str) -> Option<Result<Selected, Error>> {
    let path = Path::new(value);
    if !path.is_file() {
        return None;
    }
    Some(
        std::fs::read_to_string(path)
            .map_err(|e| Error::io(e.to_string(), e))
            .and_then(|text| {
                let read = include::resolve(&text, Some(path))?;
                Robot::parse(&read.text).map(|robot| Selected {
                    robot,
                    source: value.into(),
                    text: read.text,
                    base: read.base,
                    changes: read.changes,
                })
            })
            .context(format!("robot model {value}")),
    )
}

/// Resolve one `--robot` value, or the `source` of a model already chosen. A value with a path separator or ending in
/// `.sdf` is a file first, then an id; any other value is an id first, then
/// a file. An existing file that fails to parse is an error, not a fallback.
pub fn resolve_value(value: &str) -> Result<Selected, Error> {
    let value = value.strip_prefix("builtin:").unwrap_or(value);
    let pathlike = value.contains(['/', std::path::MAIN_SEPARATOR]) || value.ends_with(".sdf");
    let found = if pathlike {
        from_file(value).or_else(|| built_in(value))
    } else {
        built_in(value).or_else(|| from_file(value))
    };
    found.unwrap_or_else(|| {
        Err(Error::damaged(format!(
            "robot model {value}: not a built-in model ({}) and not an existing file",
            builtin_model_ids().join(", ")
        )))
    })
}

/// What a caller that names no robot gets.
pub(crate) fn default_id() -> &'static str {
    sweepersim_robot_catalog::default_robot().name
}

/// The robot of the tests.
#[cfg(test)]
pub(crate) fn s50() -> &'static std::sync::Arc<Robot> {
    static S50: OnceLock<std::sync::Arc<Robot>> = OnceLock::new();
    S50.get_or_init(|| {
        std::sync::Arc::new(resolve_value(default_id()).expect("the built-in S50").robot)
    })
}

/// The S50 as the committed duty trace and IMU sequence were recorded, on
/// three systems: its tyres bearing at their middles.
#[cfg(test)]
pub(crate) fn s50_tyres_centred() -> std::sync::Arc<Robot> {
    let mut robot = s50().clone();
    for link in &mut std::sync::Arc::make_mut(&mut robot).model.links {
        for collision in &mut link.collisions {
            collision.bearing_offset = 0.0;
        }
    }
    robot
}
