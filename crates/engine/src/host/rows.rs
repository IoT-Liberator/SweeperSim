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

/// The list a [`NameRow`] adds to.
pub const SIGNAL_NAMES: u32 = 0;
pub const CHANNEL_NAMES: u32 = 1;

/// A name and the id that rows give it.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NameRow {
    pub list: u32,
    pub id: u32,
    /// UTF-8, ended by a zero byte.
    pub name: [u8; 56],
}

impl Default for NameRow {
    fn default() -> Self {
        Self { list: 0, id: 0, name: [0; 56] }
    }
}

/// A signal's new value.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SignalRow {
    pub ns: u64,
    pub signal: u32,
    pub reserved: u32,
    pub value: f64,
}

pub const MARK_RUNNING: u32 = 1;
pub const MARK_PAUSED: u32 = 2;
pub const MARK_STOPPED: u32 = 3;
pub const MARK_FAILED: u32 = 4;
pub const MARK_TRACING: u32 = 5;
pub const MARK_KEY: u32 = 6;
pub const MARK_FAULT: u32 = 7;
pub const MARK_INPUT: u32 = 8;

/// Something that happened to the run or to the robot.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MarkRow {
    pub ns: u64,
    pub kind: u32,
    pub id: u32,
    pub value: f64,
}

/// A transfer on a bus, or a level or edge of a pin.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PinRow {
    /// Zero while the time of the motion processor's tick is not known.
    pub ns: u64,
    /// The motion processor's own clock, 72 MHz.
    pub tick: u64,
    pub channel: u32,
    pub value: u32,
    /// What came back, or the second word of the transfer.
    pub reply: u32,
    pub reserved: u32,
}

/// Bytes of a console line.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConsoleRow {
    pub ns: u64,
    pub channel: u32,
    pub length: u16,
    /// The line ends after these bytes.
    pub ends: u16,
    pub bytes: [u8; 48],
}

impl Default for ConsoleRow {
    fn default() -> Self {
        Self { ns: 0, channel: 0, length: 0, ends: 0, bytes: [0; 48] }
    }
}

const _: () = assert!(size_of::<NameRow>() == 64 && size_of::<SignalRow>() == 24 && size_of::<MarkRow>() == 24);
const _: () = assert!(size_of::<PinRow>() == 32 && size_of::<ConsoleRow>() == 64);
const _: () = assert!(offset_of!(PinRow, channel) == 16 && offset_of!(ConsoleRow, bytes) == 16);
