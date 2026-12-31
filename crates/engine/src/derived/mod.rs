// SPDX-License-Identifier: Apache-2.0
//! What is worked out from what a run published, the same for every caller.
//! Nothing here is fed back into a run.

mod coverage;
mod dock;
mod fit;
mod map;
mod rooms;
mod track;
mod walls;

pub use coverage::FloorPlan;
pub use dock::{Berth, DockError};
pub use fit::{Fit, PoseFit};
pub use map::{
    firmware_line, map_error, pose_error, to_scene, Alignment, FirmwareLine, FirmwareMap, MapError,
    PoseError, WallError,
};
pub use rooms::{room_labels, RoomLabel};
pub use track::{Slip, Travel};
pub use walls::Walls;

/// An angle in [-π, π).
pub fn wrap(angle: f64) -> f64 {
    let turn = std::f64::consts::TAU;
    (angle + turn / 2.0).rem_euclid(turn) - turn / 2.0
}
