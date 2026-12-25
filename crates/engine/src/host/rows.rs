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
pub const MARK_LOSS: u32 = 9;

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

/// One sample of the scanner, in the scene's metres.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RayRow {
    /// When it was taken, on the body's clock.
    pub ns: u64,
    /// Its bearing among the samples of a turn.
    pub bin: u32,
    pub reserved: u32,
    /// Where the light left and where it ended.
    pub from: [f64; 2],
    pub to: [f64; 2],
    pub metres: f64,
}

/// What the robot's own map could be read as.
pub const MAP_OK: u32 = 0;
pub const MAP_EMPTY: u32 = 1;
pub const MAP_NONE: u32 = 2;
pub const MAP_UNREADABLE: u32 = 3;

/// The head of the robot's own map. `width * height` pairs of bytes follow:
/// a cell's class and its room, row by row from the lowest.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MapHead {
    pub ns: u64,
    pub status: u32,
    pub pose_valid: u32,
    /// Where the robot believes it is, in its map's metres and radians.
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    /// The lower left corner of the first cell, and the side of a cell.
    pub left: f64,
    pub bottom: f64,
    pub cell: f64,
    pub width: u32,
    pub height: u32,
}

impl MapHead {
    pub(crate) fn bytes(&self) -> &[u8] {
        // SAFETY: repr(C) without padding, as its size says.
        unsafe { std::slice::from_raw_parts((self as *const Self).cast(), size_of::<Self>()) }
    }
}

/// Where a run stands against the clock of the computer.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ProgressRow {
    pub ns: u64,
    /// Seconds the run has been running.
    pub wall_s: f64,
    /// Virtual seconds for each of the last second.
    pub speed: f64,
    /// How far the two processors' clocks are apart.
    pub gap_ms: f64,
    pub flags: u32,
    pub reserved: u32,
}

pub const PROGRESS_SPEED: u32 = 1;
pub const PROGRESS_GAP: u32 = 2;
pub const PROGRESS_LAGGING: u32 = 4;

/// A counter or a register by name.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ValueRow {
    /// UTF-8, ended by a zero byte.
    pub name: [u8; 56],
    pub value: u64,
}

impl Default for ValueRow {
    fn default() -> Self {
        Self { name: [0; 56], value: 0 }
    }
}

impl ValueRow {
    pub(crate) fn new(name: &str, value: u64) -> Self {
        Self { name: text(name), value }
    }
}

/// `name`, cut to leave a zero byte at its end.
pub(crate) fn text<const N: usize>(name: &str) -> [u8; N] {
    let mut bytes = [0; N];
    let length = (0..=name.len().min(N - 1)).rev().find(|&at| name.is_char_boundary(at)).unwrap_or(0);
    bytes[..length].copy_from_slice(&name.as_bytes()[..length]);
    bytes
}

pub const MCU_READY: u32 = 1;
pub const MCU_VERSION: u32 = 2;
pub const MCU_HALTED: u32 = 4;

/// A motion processor run on its own.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct McuRow {
    pub ns: u64,
    /// Its own clock, 72 MHz.
    pub tick: u64,
    /// Answers to the version request, bytes read from the IMU and the IMU's
    /// data-ready edges.
    pub replies: u64,
    pub imu_bytes: u64,
    pub imu_edges: u64,
    /// Bytes that reached a serial port that was not listening: the link's and
    /// the service console's.
    pub link_missed: u64,
    pub console_missed: u64,
    pub resets: u64,
    pub flags: u32,
    pub hclk_hz: u32,
    /// The first lamp's brightness and the share of time each lamp's pin is
    /// high, percent; -1 where nothing drives it.
    pub lamp_pct: f64,
    pub lamps_pct: [f64; 4],
    /// Why it halted or refused what was asked: UTF-8, ended by a zero byte.
    pub why: [u8; 160],
}

impl Default for McuRow {
    fn default() -> Self {
        Self {
            ns: 0, tick: 0, replies: 0, imu_bytes: 0, imu_edges: 0, link_missed: 0, console_missed: 0, resets: 0,
            flags: 0, hclk_hz: 0, lamp_pct: -1.0, lamps_pct: [-1.0; 4], why: [0; 160],
        }
    }
}

/// A motion report of an MCU alone, as it would tell the other processor.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ReportRow {
    pub ns: u64,
    /// The processor's own millisecond.
    pub ms: u32,
    pub reserved: u32,
    pub wheels: [i32; 2],
    /// m/s² and rad/s, and the attitude as x, y, z, w.
    pub accel: [f64; 3],
    pub gyro: [f64; 3],
    pub attitude: [f64; 4],
    pub filtered_counts: f64,
}

/// What a run adds up to.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DerivedRow {
    pub ns: u64,
    pub distance_m: f64,
    pub speed_m_s: f64,
    pub top_speed_m_s: f64,
    pub stationary_s: f64,
    /// Time in which a drive wheel slipped.
    pub slip_s: f64,
    /// Floor the body has swept, and could sweep, m².
    pub covered_m2: f64,
    pub reachable_m2: f64,
    /// From the seated pose at the station; -1 in a scene without one.
    pub dock_m: f64,
    pub dock_rad: f64,
}

const _: () = assert!(size_of::<RayRow>() == 56 && size_of::<MapHead>() == 72 && size_of::<ProgressRow>() == 40);
const _: () = assert!(size_of::<ValueRow>() == 64 && size_of::<McuRow>() == 272);
const _: () = assert!(size_of::<ReportRow>() == 112 && size_of::<DerivedRow>() == 80);
const _: () = assert!(offset_of!(MapHead, left) == 40 && offset_of!(McuRow, lamp_pct) == 72);
