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
}

include!(concat!(env!("OUT_DIR"), "/robots.rs"));

impl Entry {
    /// Whether emulated processors exist for this robot: only the S50's do.
    pub fn emulated_processors(&self) -> bool {
        self.name == "roborock_s50"
    }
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
