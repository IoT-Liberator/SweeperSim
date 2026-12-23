// SPDX-License-Identifier: Apache-2.0
//! The static world a scene file describes: the walls of the occupancy grid
//! as boxes, triangle meshes and floor relief.

pub(crate) mod floor_relief;
pub(crate) mod geometry_files;
pub(crate) mod grid_boxes;
// The scene file the desktop apps and the tests load.
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
pub(crate) mod json;
pub(crate) mod mesh;
