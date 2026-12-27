// SPDX-License-Identifier: Apache-2.0
//! The list of built-in robots. It is written once, in `robots/registry.tsv`;
//! what a description already says is read from the description.

/// One built-in robot.
#[derive(Clone, Copy, Debug)]
pub struct Entry {
    /// The number recordings, the C interfaces and the meshes carry.
    pub id: u32,
    /// The directory under `robots/`.
    pub dir: &'static str,
    /// The SDF model name, which `--robot` takes.
    pub name: &'static str,
    pub title: &'static str,
    /// The title with the model code, which the Mac app and the settings
    /// pages show.
    pub app_title: &'static str,
    /// The text of `robot.sdf`.
    pub sdf: &'static str,
    /// One side brush, or one on each side.
    pub side_brushes: u8,
    /// A LiDAR turret, with its cap and lamp.
    pub turret: bool,
    /// The description as an MCP resource.
    pub resource_uri: &'static str,
    pub resource_name: &'static str,
    /// The robot's station, from the `dock.sdf` beside its description.
    pub station: Option<Station>,
}

/// A station a built-in robot charges at.
#[derive(Clone, Copy, Debug)]
pub struct Station {
    /// The SDF model name, which a robot's `sim:station` takes.
    pub name: &'static str,
    /// The text of `dock.sdf`.
    pub sdf: &'static str,
    /// The description as an MCP resource.
    pub resource_uri: &'static str,
    pub resource_name: &'static str,
}

/// The station with this model name.
pub fn station(name: &str) -> Option<Station> {
    ROBOTS
        .iter()
        .filter_map(|r| r.station)
        .find(|s| s.name == name)
}

include!(concat!(env!("OUT_DIR"), "/robots.rs"));

/// The robot a user gets who chooses none: the first line of
/// `robots/registry.tsv`.
pub fn default_robot() -> &'static Entry {
    &ROBOTS[0]
}

/// The robot with this id.
pub fn by_id(id: u32) -> Option<&'static Entry> {
    ROBOTS.iter().find(|r| r.id == id)
}

/// The robot with this SDF model name.
pub fn by_name(name: &str) -> Option<&'static Entry> {
    ROBOTS.iter().find(|r| r.name == name)
}

/// The title of an id, also of one that no robot here has.
pub fn title(id: u32) -> &'static str {
    by_id(id).map_or("Reserved", |r| r.title)
}

#[cfg(test)]
mod facts;
