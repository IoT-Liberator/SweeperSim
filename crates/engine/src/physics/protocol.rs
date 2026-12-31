// SPDX-License-Identifier: Apache-2.0
//! What the physics worker is asked and what it replies: plain data.

use super::*;
use crate::session::Removable;

// ── stimuli returned to the MCU thread ──────────────────────────────

/// One input of the MCU taking a new level.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Signal {
    /// The single optical channel of the left (0) or right (1) wheel.
    Encoder {
        wheel: usize,
        high: bool,
    },
    /// Left or right bumper switch.
    Bumper {
        side: usize,
        closed: bool,
    },
    /// Hanging suspension and physical scanner-cap compression.
    Drop {
        side: usize,
        lifted: bool,
    },
    Cap {
        pressed: bool,
    },
    /// Robot-owned switch, queued on the MCU thread by a bin command.
    Part {
        part: Removable,
        fitted: bool,
    },
    /// Floor sensor in ADC rank order LF RF LB RB: whether it sees no floor.
    Floor {
        sensor: usize,
        missing: bool,
    },
    /// The wall-follow receiver's output as a share of full scale, sampled at
    /// the start of the step that reports it. Never produced by a model without
    /// `sim:adc_response`.
    Wall {
        level: f64,
    },
    /// Contact pair and IR visibility at the beginning of a physics span.
    Dock {
        seated: bool,
        masks: [u8; 3],
    },
    /// Visibility at a transmitted falling edge inside the span.
    DockIr {
        masks: [u8; 3],
    },
}

/// A signal change at its own board tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Event {
    pub tick: u64,
    pub signal: Signal,
}

/// What one step produces for the MCU. Only this module's tests read it:
/// the engine takes the events from `Reply::Step`.
#[cfg(test)]
#[derive(Debug, Default)]
pub struct Stimuli {
    /// Input changes inside the span that the step integrated, ordered by
    /// tick; changes at the same tick keep the order encoders, bumper, wheel
    /// drop and scanner cap, floor sensors, wall sensor, dock.
    pub events: Vec<Event>,
}

/// The robot at one instant: the planar pose the rest of the engine uses,
/// completed to six degrees of freedom.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Body {
    /// Axle midpoint on the floor (z = 0 in the model frame) and heading,
    /// world frame.
    pub pose: [f64; 3],
    /// Height of that point, m, and chassis roll and pitch, rad.
    pub z: f64,
    pub roll: f64,
    pub pitch: f64,
    /// The scanner's turntable axis projected on the floor, and its
    /// heading.
    pub scanner: [f64; 3],
    /// Height of that axis at the optical plane, m.
    pub scanner_z: f64,
}

impl Body {
    pub(super) fn lerp(&self, other: &Self, f: f64) -> Self {
        let mix = |a: f64, b: f64| a + f * (b - a);
        Self {
            pose: std::array::from_fn(|i| mix(self.pose[i], other.pose[i])),
            z: mix(self.z, other.z),
            roll: mix(self.roll, other.roll),
            pitch: mix(self.pitch, other.pitch),
            scanner: std::array::from_fn(|i| mix(self.scanner[i], other.scanner[i])),
            scanner_z: mix(self.scanner_z, other.scanner_z),
        }
    }

    pub(super) fn placement(&self) -> lidar::Placement {
        lidar::Placement {
            axle: self.pose,
            scanner: self.scanner,
            scanner_z: self.scanner_z,
            tilt: [self.roll, self.pitch],
        }
    }

    /// Rotation from the body frame to the world frame.
    pub(super) fn rotation(&self) -> [[f64; 3]; 3] {
        rotation(self.roll, self.pitch, self.pose[2])
    }
}

/// Full snapshot for the MCU thread, rays included, at the latest
/// instant the worker has been told about.
#[derive(Debug, Default)]
pub struct Snapshot {
    pub pose: [f64; 3],
    pub z: f64,
    pub roll: f64,
    pub pitch: f64,
    /// Rim speeds of the left and right wheel, m/s.
    pub wheels: [f64; 2],
    /// Rising encoder edges before this instant.
    pub pulses: [u64; 2],
    /// Some part of the robot touches a wall or unknown space.
    #[cfg(test)]
    pub contact: bool,
    /// Bumper switches (bit 0 left) and floor sensors without floor (bit i
    /// for rank i) before this instant.
    pub bumper: u8,
    pub cliff: u8,
    /// Shell displacement seen by the left and right switch, mm.
    #[cfg(test)]
    pub compression: [f64; 2],
    /// Wheels hanging past their drop switch trigger.
    #[cfg(test)]
    pub wheel_drop: [bool; 2],
    /// The LDS cap pressed past its trigger; absent without a cap.
    #[cfg(test)]
    pub lds_cap: Option<bool>,
    /// Events of the current span from this instant on, as an interval
    /// still has them to apply.
    #[cfg(test)]
    pub pending: Vec<Event>,
    /// The samples since the scan was last cleared.
    pub rays: Vec<lidar::Ray>,
    /// The turn it draws for a turntable at a standstill, if one is due.
    pub preview: Vec<lidar::Ray>,
    /// `pose` in the scene, where there is one.
    pub scene_pose: [f64; 3],
    /// Turns a second of the scanner.
    pub scanner_hz: Option<f64>,
}

// ── request / reply protocol ────────────────────────────────────────

pub enum Request {
    /// Enable recording from the first boundary, independent of UI readers.
    Record,
    /// The duty and supply of the span that starts at the end of the current
    /// one, given before the owner gets there so that the body is integrated
    /// while the processor runs. It is not answered. Everything asked until
    /// the span's [`Request::Step`] is answered as if the body had not moved
    /// yet; a disturbance waits for that `Step` and acts from the span after.
    Ahead {
        duty: [f64; 2],
        supply_v: Option<f64>,
    },
    /// Integrate the span `[now, now + SPAN)` with the duties read at `now`
    /// (those of its [`Request::Ahead`], where one was sent)
    /// and return its input changes. `brushes` says whether the main and the
    /// side brush motor and `fan` whether the fan's are driven at `now`.
    Step {
        /// None where no supply is modelled: the duties alone drive the wheels.
        supply_v: Option<f64>,
        now: u64,
        duty: [f64; 2],
        brushes: [bool; 2],
        fan: bool,
    },
    /// A change to the world or a fault, from the next step on.
    Disturb(crate::physics::disturbances::Disturbance),
    /// The session's seed, mixed into the noise of the IMU and the scanner.
    Reseed(u64),
    /// Test-only gearbox clamp and traction-free floor.
    #[cfg(test)]
    BlockWheel { side: usize, blocked: bool },
    #[cfg(test)]
    NoTraction,
    /// One IMU sample of the current span.
    Imu,
    /// What the IMU's chip makes its samples late by itself, seconds,
    /// gyroscope then accelerometer: the samples take that much off the
    /// latency the description declares.
    ImuLatency([f64; 2]),
    /// The axle pose (x, y, yaw, robot frame) at the end of the integrated
    /// time, with no other effect. Sent only by the duty trace.
    Pose,
    /// A whole control tick in one round trip, in this order inside the
    /// worker: when a physics boundary falls at `now` (the first call, or
    /// `now` is the end of the current span: the rule and the assertion of
    /// [`Request::Step`]) the span from `now` is integrated with `duty` and
    /// `brushes`, which are ignored otherwise; `fan` holds
    /// from this tick's sample on, at a boundary or not; the LiDAR is advanced
    /// through `now`; then the reply is built from the state at `now`: the
    /// rays acquired since the last `Tick` or `Observe`, an IMU sample of
    /// the current span when `imu` is set, and the snapshot fields without
    /// the copies of the rays. It leaves the worker exactly where `Step`,
    /// `Observe`, `Imu` and `Snapshot` would, in that order. A caller on a
    /// grid that does not hit every boundary (1 ms against 2.5 ms) sends
    /// the `Tick` at the boundary instant itself.
    ///
    /// `duty` is the world's for the span: the mean over the span before it,
    /// whoever drives the wheels.
    Tick {
        now: u64,
        duty: [f64; 2],
        brushes: [bool; 2],
        fan: bool,
        imu: bool,
    },
    /// Motor supply for the electrical drive model from the next `Tick` on;
    /// with none the duties alone drive the wheels.
    Supply(Option<f64>),
    /// Take what the steps since the last one hold for the board model.
    TakeBoard,
    /// Install a new LiDAR scene and build the static world from its floor
    /// plan (boxed to avoid a full-map copy on each step).
    LoadLidar(Box<lidar::Lidar>),
    /// Set / clear the stair edge line.
    SetEdge(Option<[f64; 4]>),
    /// Test rig on an otherwise empty floor. The solver still determines
    /// displacement, switch travel and the resulting floor sensor readings.
    #[cfg(test)]
    Lift([bool; 2]),
    #[cfg(test)]
    PressCap(bool),
    /// Advance the LiDAR clock through the inclusive tick.
    // Sent only by this module's tests; the engine flushes with
    // `LidarFlushSnapshot` or `Observe`.
    #[cfg(test)]
    LidarFlush(u64),
    /// Flush LiDAR through the inclusive tick and return a full snapshot.
    LidarFlushSnapshot(u64),
    /// Flush through the inclusive deadline and transfer the native frame delta.
    Observe(u64),
    /// Clear per-frame LiDAR delta rays.
    LidarClearDelta,
    /// The scanner's turntable as the board drives it from tick `at` on.
    /// The scanner is flushed to `at` first, so what came before is
    /// sampled at the old speed. Without a LiDAR scene it does nothing.
    SetTable { at: u64, table: lidar::Table },
    /// Report every input whose level differs from what the MCU was last
    /// told, as events at the given tick (after the scene changed, or when
    /// the board restarted).
    ContactUpdate(u64),
    /// Return a full snapshot.
    // Sent only by this module's tests; the engine takes its snapshots with
    // `LidarFlushSnapshot` and `Tick`.
    #[cfg(test)]
    Snapshot,
    /// The board restarted: the robot stays where it is and as it moves, with
    /// the span schedule; the events not yet applied are dropped and every
    /// input is reported again.
    BoardRestarted { edge: Option<[f64; 4]> },
    /// Terminate the worker.
    Shutdown,
}

/// The robot at the instant of a [`Request::Tick`].
#[derive(Debug, Default)]
pub struct TickReply {
    pub captured: Option<Box<Captured>>,
    /// A viewer's row of the tick, for the caller to complete and publish.
    pub live: Option<latest_io::RobotLiveV1>,
    // What exists only in test builds is what this module's tests compare with
    // a [`Snapshot`]: the engine takes it from other replies.
    /// Input changes of the step taken in this tick; empty when none was.
    #[cfg(test)]
    pub stimuli: Stimuli,
    /// The IMU sample, when it was asked for.
    pub imu: Option<ImuSample>,
    /// Axle pose in the robot's own frame, as [`Snapshot::pose`], height of
    /// the axle point, roll and pitch.
    #[cfg(test)]
    pub pose: [f64; 3],
    pub z: f64,
    pub roll: f64,
    pub pitch: f64,
    /// Axle pose in scene coordinates, as [`Reply::Observation`]; absent
    /// without a LiDAR scene.
    pub scene_pose: Option<[f64; 3]>,
    /// Rim speeds, m/s, and rising encoder edges so far.
    pub wheels: [f64; 2],
    pub pulses: [u64; 2],
    /// Bumper switches (bit 0 left) and floor sensors without floor.
    pub bumper: u8,
    pub cliff: u8,
    /// Rays acquired through `now` and not yet taken, in scene coordinates.
    pub rays: Vec<lidar::Ray>,
}

/// What the board model of a firmware session needs beyond the tick.
#[derive(Debug, Default)]
pub struct BoardStep {
    /// Input changes of the steps since the last one was taken.
    pub events: Vec<Event>,
    pub winding_a: Option<[f64; 2]>,
    pub brush_contact: [f64; 2],
    /// Wheels hanging past their drop switch.
    pub wheel_drop: [bool; 2],
    /// The wall receiver's ADC code.
    pub wall: Option<f64>,
}

/// Internal hand-off for the emulated board only. The optional mechanical
/// sample travels alongside the events, never inside a guest-facing report.
pub struct StepReply {
    pub captured: Option<Box<Captured>>,
    /// Brush drag multipliers at the start of the span, main then side.
    pub brush_contact: [f64; 2],
    /// Winding currents at the start of this span, using its initial speed.
    pub winding_a: Option<[f64; 2]>,
    pub events: Vec<Event>,
    pub live: Option<latest_io::RobotLiveV1>,
}

/// One sample of the inertial sensor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuSample {
    /// The chip's words: gyro, accelerometer.
    pub raw: ([i16; 3], [i16; 3]),
    /// m/s².
    pub accel: [f64; 3],
    /// rad/s.
    pub gyro: [f64; 3],
}

pub enum Reply {
    Step(StepReply),
    Imu(ImuSample),
    Snapshot(Snapshot),
    /// The answer to [`Request::Pose`].
    Pose([f64; 3]),
    /// The answer to [`Request::Tick`].
    Tick(Box<TickReply>),
    Observation {
        /// Axle pose and the rays, in scene coordinates.
        pose: Option<[f64; 3]>,
        /// Height of the axle point, roll and pitch.
        z_roll_pitch: Option<[f64; 3]>,
        rays: Vec<lidar::Ray>,
    },
    ContactUpdate(Vec<Event>),
    Board(Box<BoardStep>),
    Ok,
}
