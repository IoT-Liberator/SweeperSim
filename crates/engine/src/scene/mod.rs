// SPDX-License-Identifier: Apache-2.0
//! The static world a scene file describes: the walls of the occupancy grid
//! as boxes, triangle meshes and floor relief.

pub(crate) mod command;
pub(crate) mod floor_relief;
// The version of the scene format and its members.
pub(crate) mod format;
pub(crate) mod geometry_files;
pub(crate) mod grid_boxes;
// The scene file the desktop apps and the tests load.
pub(crate) mod json;
pub(crate) mod mesh;
pub(crate) mod packaged;
