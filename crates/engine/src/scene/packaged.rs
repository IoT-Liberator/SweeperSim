// SPDX-License-Identifier: Apache-2.0
//! The scenes that come with the simulator, as `scenes/packaged.txt` lists them.

/// One of them.
pub struct PackagedScene {
    /// Its file's name without `.json`.
    pub id: &'static str,
    /// Its file, relative to `scenes/`, with `/`.
    pub file: &'static str,
    pub name: &'static str,
    /// Its `description`, else its name.
    pub description: &'static str,
    pub json: &'static str,
    /// The files beside it that the engine reads: the name the scene gives
    /// each, and its contents.
    pub mesh: Option<(&'static str, &'static str)>,
    pub surface: Option<(&'static str, &'static str)>,
    pub soft: Option<(&'static str, &'static str)>,
}

/// The first is the default.
pub const PACKAGED_SCENES: &[PackagedScene] = include!(concat!(env!("OUT_DIR"), "/scenes.rs"));
