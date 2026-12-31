// SPDX-License-Identifier: Apache-2.0
//! The layouts of the rows an app draws from. Their units are documented in
//! `abi/session.h`.

use super::trail::Point;
use crate::{
    derived::RoomLabel,
    observe::{latest_io::RobotLiveV1, physics_history::PhysicsV1, true_pose::TruthV1},
    tick,
};
use std::mem::{offset_of, size_of};

/// The most points a trail has.
pub const TRAIL_POINTS: usize = super::trail::LIMIT;
/// The most bytes of a map block, points of a path, samples of a scan,
/// triangles of the soft bodies and named values.
pub const MAP_BYTES: usize = size_of::<MapHead>() + 2 * 1024 * 1024 + 31 * 16;
pub const PATH_POINTS: usize = 65536;
pub const SCAN_RAYS: usize = 4096;
pub const SOFT_TRIANGLES: usize = 32768;
pub const VALUES: usize = 256;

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
const _: () = assert!(
    offset_of!(PoseRow, x) == 8 && offset_of!(PoseRow, y) == 16 && offset_of!(PoseRow, yaw) == 24
);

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
        Self {
            list: 0,
            id: 0,
            name: [0; 56],
        }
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

/// The number rows give a processor: 1 + its place among `slots`, the robot's
/// processors as the catalog lists them; 0 for none of them.
pub(crate) fn processor_number(slots: &[String], name: &str) -> u32 {
    slots
        .iter()
        .position(|slot| slot == name)
        .map_or(0, |at| at as u32 + 1)
}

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
    /// Zero for what happened before the start.
    pub ns: u64,
    /// The motion processor's own clock, at `tick_hz`.
    pub tick: u64,
    pub channel: u32,
    pub value: u32,
    /// What came back, or the second word of the transfer.
    pub reply: u32,
    pub tick_hz: u32,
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
        Self {
            ns: 0,
            channel: 0,
            length: 0,
            ends: 0,
            bytes: [0; 48],
        }
    }
}

const _: () = assert!(
    size_of::<NameRow>() == 64 && size_of::<SignalRow>() == 24 && size_of::<MarkRow>() == 24
);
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
    /// 1: of the full turn drawn for a turntable at a standstill.
    pub preview: u32,
    /// Where the light left and where it ended, x, y and height.
    pub from: [f64; 3],
    pub to: [f64; 3],
    pub metres: f64,
    /// Times a pane turned the light. Then `path` has the turning places and,
    /// after them, where the light really ended; `to` is where the scanner
    /// takes it to have. Zero beyond, and all zero without a turn.
    pub turns: u32,
    pub reserved: u32,
    pub path: [[f64; 3]; 4],
}

/// The most points a run's cloud holds, and a read of it gives.
pub const CLOUD_POINTS: usize = 1 << 22;
pub const CLOUD_BATCH: usize = 1 << 16;
/// A point seen by way of a pane.
pub const CLOUD_MIRRORED: u32 = 1;

/// A point where the scanner's light ended, in the scene's metres.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CloudRow {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub kind: u32,
}

/// What the robot's own map could be read as.
pub const MAP_OK: u32 = 0;
pub const MAP_EMPTY: u32 = 1;
pub const MAP_NONE: u32 = 2;
pub const MAP_UNREADABLE: u32 = 3;
/// Why a map is not laid over the scene: no pose of it is known.
pub const MAP_UNPLACED: &str = "unplaced";

/// The head of the robot's own map. `width * height` pairs of bytes follow, a
/// cell's class and its room, row by row from the lowest, and then `rooms`
/// room labels of four `u32` each.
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
    /// Poses paired with true ones, and whether they give a fit.
    pub pairs: u32,
    pub fitted: u32,
    /// Room labels that follow the cells.
    pub rooms: u32,
    pub reserved: u32,
    /// `true = rotate(believed, angle) + (tx, ty)`, and how far the paired
    /// poses stay apart, m.
    pub angle: f64,
    pub tx: f64,
    pub ty: f64,
    pub rms: f64,
    pub peak: f64,
    /// Why the map could not be read: UTF-8, ended by a zero byte.
    pub why: [u8; 32],
}

impl MapHead {
    pub(crate) fn bytes(&self) -> &[u8] {
        // SAFETY: repr(C) without padding, as its size says.
        unsafe { std::slice::from_raw_parts((self as *const Self).cast(), size_of::<Self>()) }
    }

    /// The head of a map block, its cells and the labels of its rooms; none
    /// for bytes that are no block.
    pub fn split(block: &[u8]) -> Option<(Self, &[u8], Vec<RoomLabel>)> {
        let head = block.get(..size_of::<Self>())?;
        // SAFETY: repr(C) of numbers and bytes: every content is a value.
        let head: Self = unsafe { std::ptr::read_unaligned(head.as_ptr().cast()) };
        let rest = &block[size_of::<Self>()..];
        let cells = rest.get(
            ..(head.width as usize)
                .checked_mul(head.height as usize)?
                .checked_mul(2)?,
        )?;
        let labels = rest[cells.len()..]
            .chunks_exact(16)
            .take(head.rooms as usize)
            .map(|label| {
                let at = |i: usize| {
                    u32::from_ne_bytes(label[i * 4..i * 4 + 4].try_into().expect("four bytes"))
                };
                RoomLabel {
                    id: at(0),
                    column: at(1),
                    row: at(2),
                    cells: at(3),
                }
            });
        Some((head, cells, labels.collect()))
    }
}

/// Where a run stands against the clock of the computer.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ProgressRow {
    pub ns: u64,
    /// Seconds the run has been running.
    pub wall_s: f64,
    /// Virtual seconds run in each second of wall time, over the last one.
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
        Self {
            name: [0; 56],
            value: 0,
        }
    }
}

impl ValueRow {
    pub(crate) fn new(name: &str, value: u64) -> Self {
        Self {
            name: text(name),
            value,
        }
    }
}

/// `name`, cut to leave a zero byte at its end.
pub(crate) fn text<const N: usize>(name: &str) -> [u8; N] {
    let mut bytes = [0; N];
    let length = (0..=name.len().min(N - 1))
        .rev()
        .find(|&at| name.is_char_boundary(at))
        .unwrap_or(0);
    bytes[..length].copy_from_slice(&name.as_bytes()[..length]);
    bytes
}

pub const MCU_READY: u32 = 1;
pub const MCU_VERSION: u32 = 2;
pub const MCU_HALTED: u32 = 4;
/// It drives a body: what moves is told.
pub const MCU_MOVES: u32 = 8;

/// A motion processor run on its own.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct McuRow {
    pub ns: u64,
    /// Its own clock, at `tick_hz`.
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
    pub tick_hz: u32,
    /// [`processor_number`] of the chip.
    pub processor: u32,
    /// The first lamp's brightness and the share of time each lamp's pin is
    /// high, percent; -1 where nothing drives it.
    pub lamp_pct: f64,
    pub lamps_pct: [f64; 4],
    /// Where it stands: x, y and heading.
    pub pose: [f64; 3],
    /// The drive asked of it (m/s, rad/s), and of each wheel its motor duty
    /// from -1 to 1 and its tyre speed, m/s.
    pub command: [f64; 2],
    pub duty: [f64; 2],
    pub rim: [f64; 2],
    /// What its IMU feels, m/s² and rad/s.
    pub accel: [f64; 3],
    pub gyro: [f64; 3],
    /// Turns a minute of its scanner; -1 without one.
    pub scanner_rpm: f64,
    /// Encoder edges given to it, and motion reports it has made.
    pub pulses: [u64; 2],
    pub reports: u64,
    /// A bit a bumper switch that is closed, and a floor sensor without floor.
    pub bumper: u32,
    pub cliff: u32,
    /// The two bytes of the bumper report and of the floor report it last
    /// sent Linux; -1 where it has sent none.
    pub reported: [i16; 4],
    /// Why it halted or refused what was asked: UTF-8, ended by a zero byte.
    pub why: [u8; 160],
}

impl Default for McuRow {
    fn default() -> Self {
        Self {
            ns: 0,
            tick: 0,
            replies: 0,
            imu_bytes: 0,
            imu_edges: 0,
            link_missed: 0,
            console_missed: 0,
            resets: 0,
            flags: 0,
            hclk_hz: 0,
            tick_hz: 0,
            processor: 0,
            lamp_pct: -1.0,
            lamps_pct: [-1.0; 4],
            pose: [0.0; 3],
            command: [0.0; 2],
            duty: [0.0; 2],
            rim: [0.0; 2],
            accel: [0.0; 3],
            gyro: [0.0; 3],
            scanner_rpm: -1.0,
            pulses: [0; 2],
            reports: 0,
            bumper: 0,
            cliff: 0,
            reported: [-1; 4],
            why: [0; 160],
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
    /// The number of the chip that made it.
    pub processor: u32,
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

const _: () = assert!(
    size_of::<RayRow>() == 176
        && size_of::<CloudRow>() == 16
        && size_of::<MapHead>() == 160
        && size_of::<ProgressRow>() == 40
);
const _: () = assert!(size_of::<ValueRow>() == 64 && size_of::<McuRow>() == 448);
const _: () = assert!(size_of::<ReportRow>() == 112 && size_of::<DerivedRow>() == 80);
const _: () = assert!(
    offset_of!(MapHead, left) == 40
        && offset_of!(MapHead, angle) == 88
        && offset_of!(McuRow, lamp_pct) == 80
        && offset_of!(McuRow, why) == 288
);

/// Where the robot truly is and where its scanner points.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TruthRow {
    pub ns: u64,
    /// Physics steps, from 1.
    pub sequence: u64,
    /// Axle middle x, y and heading.
    pub pose: [f64; 3],
    pub z: f64,
    pub roll: f64,
    pub pitch: f64,
    /// The turntable's axis.
    pub scanner: [f64; 2],
    /// The beam's bearing from the heading; turns a minute.
    pub head: f64,
    pub rpm: f64,
    pub bin: f64,
    pub scanner_z: f64,
    pub floor_z: f64,
    pub flags: u32,
    /// Samples in a turn.
    pub bins: u32,
}

impl From<TruthV1> for TruthRow {
    fn from(t: TruthV1) -> Self {
        Self {
            ns: tick::ns(t.ticks),
            sequence: t.sequence,
            pose: t.pose,
            z: t.z,
            roll: t.roll,
            pitch: t.pitch,
            scanner: t.scanner,
            head: t.head,
            rpm: t.rpm,
            bin: t.bin,
            scanner_z: t.scanner_z,
            floor_z: t.floor_z,
            flags: t.flags,
            bins: t.bins,
        }
    }
}

/// What the firmware is given and what it commands.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LiveRow {
    pub ns: u64,
    pub sequence: u64,
    pub velocity: [f64; 2],
    pub rim: [f64; 2],
    pub duty: [f64; 2],
    pub pulses: [u64; 2],
    pub travel_mm: f64,
    pub pose: [f64; 3],
    pub rpm: f64,
    pub flags: u32,
    pub bumper: u32,
    pub cliff: u32,
    pub wall: u32,
    pub cliff_adc: [u16; 4],
    pub raw_gyro: [i16; 3],
    pub raw_accel: [i16; 3],
    pub imu_hz: u32,
    pub rays: u64,
}

impl From<RobotLiveV1> for LiveRow {
    fn from(l: RobotLiveV1) -> Self {
        Self {
            ns: tick::ns(l.ticks),
            sequence: l.sequence,
            velocity: l.velocity,
            rim: l.rim,
            duty: l.duty,
            pulses: l.pulses,
            travel_mm: l.travel_mm,
            pose: l.pose,
            rpm: l.rpm,
            flags: l.flags,
            bumper: l.bumper,
            cliff: l.cliff,
            wall: l.wall,
            cliff_adc: l.cliff_adc,
            raw_gyro: l.raw_gyro,
            raw_accel: l.raw_accel,
            imu_hz: l.imu_hz,
            rays: l.rays,
        }
    }
}

/// A step of the physics, with its contact forces.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PhysicsRow {
    pub ns: u64,
    pub sequence: u64,
    pub roll: f64,
    pub pitch: f64,
    pub accel: [f64; 3],
    pub yaw_rate: f64,
    pub suspension: [f64; 2],
    pub compression: [f64; 2],
    pub angle: [f64; 2],
    pub speed: [f64; 2],
    pub rim: [f64; 2],
    pub load: [f64; 2],
    pub swivel: f64,
    pub roller: f64,
    pub bumper: f64,
    pub cap: f64,
    pub head: f64,
    pub rpm: f64,
    pub flags: u32,
    /// The description's `sim:profile`.
    pub model: u32,
}

impl From<PhysicsV1> for PhysicsRow {
    fn from(p: PhysicsV1) -> Self {
        Self {
            ns: tick::ns(p.ticks),
            sequence: p.sequence,
            roll: p.roll,
            pitch: p.pitch,
            accel: p.accel,
            yaw_rate: p.yaw_rate,
            suspension: p.suspension,
            compression: p.compression,
            angle: p.angle,
            speed: p.speed,
            rim: p.rim,
            load: p.load,
            swivel: p.swivel,
            roller: p.roller,
            bumper: p.bumper,
            cap: p.cap,
            head: p.head,
            rpm: p.rpm,
            flags: p.flags,
            model: p.model,
        }
    }
}

/// The step as the physics wrote it: one run, not restarted.
impl From<&PhysicsRow> for PhysicsV1 {
    fn from(p: &PhysicsRow) -> Self {
        Self {
            abi: 1,
            size: crate::observe::physics_history::SIZE,
            run: 1,
            epoch: 0,
            sequence: p.sequence,
            ticks: tick::from_ns(p.ns),
            roll: p.roll,
            pitch: p.pitch,
            accel: p.accel,
            yaw_rate: p.yaw_rate,
            suspension: p.suspension,
            compression: p.compression,
            angle: p.angle,
            speed: p.speed,
            rim: p.rim,
            load: p.load,
            swivel: p.swivel,
            roller: p.roller,
            bumper: p.bumper,
            cap: p.cap,
            head: p.head,
            rpm: p.rpm,
            flags: p.flags,
            model: p.model,
        }
    }
}

const _: () = assert!(
    size_of::<TruthRow>() == 128 && size_of::<LiveRow>() == 168 && size_of::<PhysicsRow>() == 216
);
const _: () = assert!(
    offset_of!(TruthRow, flags) == 120
        && offset_of!(LiveRow, flags) == 120
        && offset_of!(PhysicsRow, flags) == 208
);
