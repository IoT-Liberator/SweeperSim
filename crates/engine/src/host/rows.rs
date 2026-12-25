// SPDX-License-Identifier: Apache-2.0
//! The layouts of the rows an app draws from. Their units are documented in
//! `abi/session.h`.

use super::trail::Point;
use std::mem::{offset_of, size_of};

/// The most points a trail has.
pub const TRAIL_POINTS: usize = super::trail::LIMIT;

/// Where the robot's axle middle truly is, in the scene's metres and radians.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PoseRow {
    /// Virtual time, in nanoseconds.
    pub ns: u64,
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

const _: () = assert!(size_of::<PoseRow>() == 32 && size_of::<Point>() == 16);
const _: () = assert!(offset_of!(PoseRow, x) == 8 && offset_of!(PoseRow, y) == 16 && offset_of!(PoseRow, yaw) == 24);
