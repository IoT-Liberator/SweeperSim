// SPDX-License-Identifier: Apache-2.0
//! Persistent `s50-physics` worker thread. Owns the robot's 3D rigid-body
//! dynamics ([`dynamics::Dynamics`], Rapier), the static scene built from
//! the floor plan, and optionally the LiDAR's optical model
//! ([`lidar::Lidar`]). It never calls `s50_stm32`: everything the MCU should
//! see comes back as plain data for the MCU thread to commit.
//!
//! Communication is a bounded (capacity-0) synchronous `mpsc` channel pair,
//! so every request blocks until the worker replies: no free-running clock,
//! no copies of the full map, deterministic ordering.
//!
//! # Time and causality
//!
//! The dynamics advances in spans of [`SPAN`] board ticks (2.5 ms), one
//! Rapier step each, on a grid fixed by the first step. At a boundary `T`
//! the MCU thread reads the bridge duties and sends [`Request::Step`]; the
//! worker integrates `[T, T + SPAN)` with those duties held and returns
//! every input change of that span with its own tick, `T <= tick < T +
//! SPAN`. The MCU thread queues them and applies each at its tick. A change
//! is stamped with the tick in which it happens, found by interpolating
//! the quantity behind it (wheel angle, shell displacement, floor range)
//! linearly over the span, as the integrator moves the bodies.
//!
//! Observations at an instant inside a span (`Observe`, `Snapshot`,
//! `LidarFlush`) see the robot interpolated to that instant, never the end
//! of the span the worker has already computed.

use crate::{dynamics, imu, lidar, physics_history as history, robot, robot_live, scene, truth};
use std::sync::mpsc;
use std::thread::{self, JoinHandle};

/// Board ticks per physics step: 2.5 ms of the 72 MHz clock.
pub const SPAN: u64 = super::MS * 5 / 2;
const _: () = assert!(SPAN as f64 == dynamics::DT * 72e6);
/// Steps of zero duty (one second) the robot gets to settle on the floor
/// before time starts: it was standing there before the board powered up.
const SETTLE: usize = 400;
/// Coulomb coefficient of walls against the shell (estimate: plastic on
/// painted plaster). The robot model gives none for the shell.
const WALL_FRICTION: f64 = 0.5;
/// How far a lifted robot is held above where it stood, m.
const LIFT_HEIGHT: f64 = 0.12;
/// Half width of the band around the centre line where a contact closes
/// both bumper switches, m.
const CENTRE_BAND: f64 = 0.010;

// ── stimuli returned to the MCU thread ──────────────────────────────

/// One input of the MCU taking a new level.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Signal {
    /// The single optical channel of the left (0) or right (1) wheel.
    Encoder { wheel: usize, high: bool },
    /// Left (PD8) or right (PD10) bumper switch.
    Bumper { side: usize, closed: bool },
    /// Hanging suspension and physical scanner-cap compression.
    Drop { side: usize, lifted: bool },
    Cap { pressed: bool },
    /// Robot-owned switch, queued on the MCU thread by a bin command.
    Bin { removed: bool },
    /// Floor sensor in ADC rank order LF RF LB RB: whether it sees no floor.
    Floor { sensor: usize, missing: bool },
    /// The wall-follow receiver's ADC code (12 bit), sampled at the start
    /// of the step that reports it. Never produced by a model without
    /// `sim:adc_response`.
    Wall { code: u16 },
    /// Contact pair and IR visibility at the beginning of a physics span.
    Dock { seated: bool, masks: [u8; 3] },
    /// Visibility at a transmitted falling edge inside the span.
    DockIr { masks: [u8; 3] },
}

/// A signal change at its own board tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    pub tick: u64,
    pub signal: Signal,
}

/// What one step produces for the MCU. Only this module's tests read it:
/// the binary takes the events from `Reply::Step`.
#[cfg(test)]
#[derive(Debug, Default)]
pub struct Stimuli {
    /// Input changes inside the span that the step integrated, ordered by
    /// tick; changes at the same tick keep the order encoders, bumper,
    /// floor sensors, wall sensor, dock.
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
    fn lerp(&self, other: &Self, f: f64) -> Self {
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

    fn placement(&self) -> lidar::Placement {
        lidar::Placement {
            axle: self.pose,
            scanner: self.scanner,
            scanner_z: self.scanner_z,
            tilt: [self.roll, self.pitch],
        }
    }

    /// Rotation from the body frame to the world frame.
    fn rotation(&self) -> [[f64; 3]; 3] {
        rotation(self.roll, self.pitch, self.pose[2])
    }
}

/// Full snapshot for JSON serialisation on the MCU thread, at the latest
/// instant the worker has been told about.
#[derive(Debug, Default)]
pub struct Snapshot {
    pub pose: [f64; 3],
    pub z: f64,
    pub roll: f64,
    pub pitch: f64,
    // `duty`, `returns`, `wheel_drop` and `lds_cap` are part of the snapshot
    // contract and are checked against the model by dynamics.rs, but no
    // consumer in any target reads them yet; `pending` is read only by this
    // module's tests (the MCU thread takes its events from `Reply::Step`).
    /// Duties held over the current span.
    #[allow(dead_code)]
    pub duty: [f64; 2],
    /// Rim speeds of the left and right wheel, m/s.
    pub wheels: [f64; 2],
    /// Rising encoder edges before this instant.
    pub pulses: [u64; 2],
    /// Some part of the robot touches a wall or unknown space.
    pub contact: bool,
    /// Bumper switches (bit 0 left) and floor sensors without floor (bit i
    /// for rank i) before this instant.
    pub bumper: u8,
    pub cliff: u8,
    /// Shell displacement seen by the left and right switch, mm.
    pub compression: [f64; 2],
    /// Floor sensors that see their light return: floor below and the
    /// emitters on (PD15 at the latest step).
    #[allow(dead_code)]
    pub returns: [bool; 4],
    /// Wheels hanging past their drop switch trigger.
    #[allow(dead_code)]
    pub wheel_drop: [bool; 2],
    /// The LDS cap pressed past its trigger; absent without a cap.
    #[allow(dead_code)]
    pub lds_cap: Option<bool>,
    /// Events of the current span from this instant on: what the MCU
    /// thread still has to apply at the end of an interval.
    #[allow(dead_code)]
    pub pending: Vec<Event>,
    /// Pre-rendered lidar JSON fragment (empty when no scene loaded).
    pub lidar_json: String,
}

// ── request / reply protocol ────────────────────────────────────────

pub enum Request {
    /// Enable recording from the first boundary, independent of UI readers.
    Record,
    /// Integrate the span `[now, now + SPAN)` with the duties read at `now`
    /// and return its input changes. `illuminated` is PD15, the floor
    /// sensors' emitters, at `now`.
    Step {
        /// None is the mechanical input of a legacy trace or native rig.
        supply_v: Option<f64>,
        now: u64,
        duty: [f64; 2],
        illuminated: bool,
    },
    /// A change to the world or a fault, from the next step on.
    Disturb(crate::disturb::Disturbance),
    /// The session's seed, mixed into the IMU's noise.
    Reseed(u64),
    /// Test-only gearbox clamp and traction-free floor.
    #[cfg(test)]
    BlockWheel { side: usize, blocked: bool },
    #[cfg(test)]
    NoTraction,
    /// One IMU sample of the current span.
    Imu,
    /// The axle pose (x, y, yaw, robot frame) at the end of the integrated
    /// time, with no other effect. Sent only by the duty trace.
    Pose,
    /// A whole control tick in one round trip, in this order inside the
    /// worker: when a physics boundary falls at `now` (the first call, or
    /// `now` is the end of the current span: the rule and the assertion of
    /// [`Request::Step`]) the span from `now` is integrated with `duty` and
    /// `illuminated`, which are ignored otherwise; the LiDAR is advanced
    /// through `now`; then the reply is built from the state at `now`: the
    /// rays acquired since the last `Tick` or `Observe`, an IMU sample of
    /// the current span when `imu` is set, and the snapshot fields without
    /// the LiDAR JSON. It leaves the worker exactly where `Step`,
    /// `Observe`, `Imu` and `Snapshot` would, in that order. A caller on a
    /// grid that does not hit every boundary (1 ms against 2.5 ms) sends
    /// the `Tick` at the boundary instant itself.
    ///
    /// The native path (`sil.rs`) passes in `duty` what its MCU plugin
    /// returns for the step: one value per step, not a PWM waveform, so no
    /// averaging over the span applies there. The averaging of
    /// `motion.rs` belongs to the emulated board, whose outputs are
    /// registers that change between boundaries.
    Tick {
        now: u64,
        duty: [f64; 2],
        illuminated: bool,
        imu: bool,
    },
    /// Motor supply for the electrical drive model from the next `Tick` on;
    /// none is the mechanical input of native ABI v1.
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
    // Sent only by this module's tests; the `s50` binary flushes with
    // `LidarFlushSnapshot` or `Observe`, and the library target is compiled
    // from the same sources under lib.rs's crate-wide `allow(dead_code)`.
    #[allow(dead_code)]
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
    /// Return a full snapshot for JSON.
    // Sent only by this module's tests; the `s50` binary takes its snapshots
    // with `LidarFlushSnapshot` and `Tick`.
    #[allow(dead_code)]
    Snapshot,
    /// Reset worker state. `keep` keeps the robot where it is and as it
    /// moves, with the span schedule, for a board that restarted; the
    /// events not yet applied are dropped and every input is reported
    /// again. Otherwise the robot starts afresh at the origin.
    Reset {
        keep: bool,
        edge: Option<[f64; 4]>,
    },
    /// Terminate the worker.
    Shutdown,
}

/// The robot at the instant of a [`Request::Tick`].
#[derive(Debug, Default)]
pub struct TickReply {
    pub captured: Option<Box<Captured>>,
    // `stimuli` exists only in test builds and `pose` is read only by this
    // module's tests (the `s50` binary takes events and pose from other
    // replies), `contact` and
    // `compression` by no consumer yet: native mode adopts them with the rest
    // of the reply.
    /// Input changes of the step taken in this tick; empty when none was.
    #[cfg(test)]
    pub stimuli: Stimuli,
    /// The IMU sample (raw words, accelerometer, gyro) when it was asked for.
    pub imu: Option<(([i16; 3], [i16; 3]), [f64; 3], [f64; 3])>,
    /// Axle pose in the robot's own frame, as [`Snapshot::pose`], height of
    /// the axle point, roll and pitch.
    #[allow(dead_code)]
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
    /// Some part of the robot touches a wall or unknown space.
    #[allow(dead_code)]
    pub contact: bool,
    /// Bumper switches (bit 0 left) and floor sensors without floor.
    pub bumper: u8,
    pub cliff: u8,
    /// Shell displacement seen by the left and right switch, mm.
    #[allow(dead_code)]
    pub compression: [f64; 2],
    /// Rays acquired through `now` and not yet taken, in scene coordinates.
    pub rays: Vec<lidar::Ray>,
}

/// What the software-in-the-loop board model needs beyond the tick.
#[derive(Debug, Default)]
pub struct BoardStep {
    /// Input changes of the steps since the last one was taken.
    pub events: Vec<Event>,
    pub winding_a: Option<[f64; 2]>,
    pub brush_contact: [f64; 2],
    /// Wheels hanging past their drop switch.
    pub wheel_drop: [bool; 2],
    /// The wall receiver's ADC code.
    pub wall: Option<u16>,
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
    pub live: Option<robot_live::RobotLiveV1>,
}

pub enum Reply {
    Step(StepReply),
    Imu {
        raw: ([i16; 3], [i16; 3]),
        accel: [f64; 3],
        gyro: [f64; 3],
    },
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

// ── geometry ────────────────────────────────────────────────────────

/// Rz(yaw) · Ry(pitch) · Rx(roll), the convention of the robot model.
fn rotation(roll: f64, pitch: f64, yaw: f64) -> [[f64; 3]; 3] {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
}

fn apply(m: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2])
}

/// The transpose rotates back.
fn unapply(m: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| m[0][i] * v[0] + m[1][i] * v[1] + m[2][i] * v[2])
}

/// Distance along a ray in the world frame to the first wall box within
/// `max`, m: 0 when the origin is inside one. The boxes are the scene's
/// mechanical walls and unknown cells; the direction need not be unit.
fn wall_ray(walls: &[dynamics::Block], origin: [f64; 3], direction: [f64; 3], max: f64) -> Option<f64> {
    let norm = direction.iter().map(|d| d * d).sum::<f64>().sqrt();
    if !(norm > 0.0 && norm.is_finite()) {
        return None;
    }
    let direction = direction.map(|d| d / norm);
    walls
        .iter()
        .filter_map(|b| {
            // Cheap plan-view rejection before the slab test.
            let reach = b.half[0].hypot(b.half[1]) + max;
            if (b.center[0] - origin[0]).hypot(b.center[1] - origin[1]) > reach {
                return None;
            }
            // Into the box's own frame: rotation about Z by -yaw.
            let (sin, cos) = (-b.yaw).sin_cos();
            let turn = |v: [f64; 3]| [cos * v[0] - sin * v[1], sin * v[0] + cos * v[1], v[2]];
            let o = turn(std::array::from_fn(|k| origin[k] - b.center[k]));
            let d = turn(direction);
            let (mut near, mut far) = (0.0f64, max);
            for k in 0..3 {
                if d[k].abs() < 1e-12 {
                    if o[k].abs() > b.half[k] {
                        return None;
                    }
                    continue;
                }
                let (t0, t1) = ((-b.half[k] - o[k]) / d[k], (b.half[k] - o[k]) / d[k]);
                near = near.max(t0.min(t1));
                far = far.min(t0.max(t1));
                if near > far {
                    return None;
                }
            }
            Some(near)
        })
        .min_by(f64::total_cmp)
}

/// The ADC counts the receiver puts out for a ray of `distance` metres, as
/// the model's curve has it: linear between knots, the near code for a
/// return nearer than the first knot after zero, the miss code for no
/// return or one beyond the last knot.
fn wall_code(response: &robot::WallResponse, distance: Option<f64>) -> u16 {
    let Some(mm) = distance.map(|d| d * 1000.0) else {
        return response.miss;
    };
    let last = (response.counts.len() - 1) as f64 * response.spacing;
    if mm < response.spacing {
        return response.near;
    }
    if mm > last {
        return response.miss;
    }
    let knot = ((mm / response.spacing) as usize).min(response.counts.len() - 2);
    let (a, b) = (response.counts[knot], response.counts[knot + 1]);
    let along = mm / response.spacing - knot as f64;
    (a + (b - a) * along).round().clamp(0.0, 4095.0) as u16
}

#[cfg(test)]
mod wall_tests {
    use super::*;

    const DEG: f64 = std::f64::consts::PI / 180.0;
    const TABLE: [f64; 12] = [
        4096.0, 3415.0, 2886.0, 2520.0, 2214.0, 1978.0, 1773.0, 1623.0, 1477.0, 1368.0, 1275.0, 1188.0,
    ];

    fn response() -> robot::WallResponse {
        robot::active().model.sensors.iter().find_map(|s| s.wall.clone()).expect("the S50 model has a wall response")
    }

    /// The firmware's own conversion of a 20 ms mean, established by
    /// interoperability analysis:
    /// zero above the first knot, 55 below the last, else interpolation
    /// rounded to the nearest millimetre.
    fn firmware_mm(mean: f64) -> u32 {
        if mean > TABLE[0] {
            return 0;
        }
        if mean < TABLE[11] {
            return 55;
        }
        let i = (0..11).find(|&i| mean >= TABLE[i + 1]).unwrap();
        (5.0 * i as f64 + 5.0 * (TABLE[i] - mean) / (TABLE[i] - TABLE[i + 1]) + 0.5).floor() as u32
    }

    /// A walled 4 m room of 5 cm cells, the robot facing +X at `at`.
    fn in_room(at: [f64; 3]) -> Worker {
        let room: String = (0..80)
            .flat_map(|j| (0..80).map(move |i| (i, j)))
            .map(|(i, j)| if i == 0 || j == 0 || i == 79 || j == 79 { '#' } else { '.' })
            .collect();
        let mut w = Worker::new();
        let scan = lidar::Lidar::new(80, 80, 0.05, &room, at, 0, [0.0; 3])
            .unwrap()
            .with_sensor(robot::active().scanner());
        w.handle(Request::LoadLidar(Box::new(scan)));
        // What the bench's ContactUpdate does after a scene is attached.
        w.reading = w.read();
        w
    }

    /// The robot beside the south wall (its face at y = 0.05), which is on
    /// its right, with `gap` m between the widest part of its shell and the
    /// wall.
    fn beside_wall(gap: f64) -> Worker {
        in_room([2.0, 0.05 + 0.1765 + gap, 0.0])
    }

    fn walls(events: &[Event]) -> Vec<(u64, u16)> {
        events
            .iter()
            .filter_map(|e| match e.signal {
                Signal::Wall { code } => Some((e.tick, code)),
                _ => None,
            })
            .collect()
    }

    #[test]
    fn the_model_gives_the_firmware_table() {
        let r = response();
        assert_eq!(r.counts, TABLE);
        assert_eq!((r.pin, r.select, r.spacing, r.miss, r.near), ([0, 0], [false, false], 5.0, 1023, 3415));
    }

    #[test]
    fn the_curve_inverts_the_table_and_clamps_at_both_ends() {
        let r = response();
        let mm = |d: f64| wall_code(&r, Some(d / 1000.0));
        for (i, counts) in TABLE.iter().enumerate().skip(1) {
            assert_eq!(f64::from(mm(5.0 * i as f64)), *counts, "knot {i}");
        }
        // Halfway between knots: the mean of their counts, rounded up.
        assert_eq!(mm(7.5), 3151);
        assert_eq!(mm(52.5), 1232);
        assert_eq!(mm(29.48), 1794);
        // Nearer than the first knot, down to touching or inside the wall.
        assert_eq!([mm(4.999), mm(2.0), mm(0.0)], [3415; 3]);
        // No return, or one beyond the last knot.
        assert_eq!(wall_code(&r, None), 1023);
        assert_eq!([mm(55.001), mm(100.0), mm(150.0)], [1023; 3]);
        // The firmware turns every code back into the distance the ray had,
        // within the rounding of its table and of the millimetre.
        let mut d = 5.0;
        while d <= 55.0 {
            let (code, got) = (mm(d), f64::from(firmware_mm(f64::from(mm(d)))));
            assert!((got - d).abs() <= 0.6, "{d} mm: code {code} reads {got} mm");
            d += 0.01;
        }
        assert_eq!([firmware_mm(1023.0), firmware_mm(f64::from(wall_code(&r, None)))], [55, 55]);
    }

    #[test]
    fn a_ray_sees_a_box_wall_at_the_distance_its_geometry_gives() {
        let hit = |origin: [f64; 3], direction: [f64; 3]| {
            let wall = dynamics::Block { center: [0.0, 1.0, 0.5], half: [2.0, 0.1, 0.5], yaw: 0.0, friction: 0.5 };
            wall_ray(&[wall], origin, direction, 2.0)
        };
        // Wall face at y = 0.9.
        assert!((hit([0.0, 0.0, 0.2], [0.0, 3.0, 0.0]).unwrap() - 0.9).abs() < 1e-12);
        assert!((hit([0.0, 0.0, 0.2], [1.0, 1.0, 0.0]).unwrap() - 0.9 * 2f64.sqrt()).abs() < 1e-12);
        // Away from it, parallel to it, past its end, over it, too short.
        assert_eq!(hit([0.0, 0.0, 0.2], [0.0, -1.0, 0.0]), None);
        assert_eq!(hit([0.0, 0.0, 0.2], [1.0, 0.0, 0.0]), None);
        assert_eq!(hit([5.0, 0.0, 0.2], [0.0, 1.0, 0.0]), None);
        assert_eq!(hit([0.0, 0.0, 1.2], [0.0, 1.0, 0.0]), None);
        assert_eq!(wall_ray(&[], [0.0; 3], [1.0, 0.0, 0.0], 2.0), None);
        assert_eq!(hit([0.0, 0.0, 0.2], [0.0; 3]), None);
        // Inside the box: zero.
        assert_eq!(hit([0.0, 1.0, 0.2], [0.0, 1.0, 0.0]), Some(0.0));
        // A turned box: a 45 degree wall through (1, 0), face nearest the origin.
        let turned = dynamics::Block { center: [1.0, 0.0, 0.5], half: [2.0, 0.1, 0.5], yaw: std::f64::consts::FRAC_PI_4, friction: 0.5 };
        let d = wall_ray(&[turned], [0.0, 0.0, 0.2], [1.0, 0.0, 0.0], 3.0).unwrap();
        // The face lies 0.1 m from the line through (1, 0) at 45 degrees:
        // x - 0.1 sqrt(2) along the x axis.
        assert!((d - (1.0 - 0.1 * 2f64.sqrt())).abs() < 1e-12, "{d}");
    }

    #[test]
    fn the_edge_offset_is_the_beams_path_inside_the_navigation_circle() {
        let fit = Worker::new().fit;
        let w = fit.wall.as_ref().unwrap();
        // From (39.18, -160.21) mm along -64 degrees the beam leaves the
        // 175 mm circle after 10.29 mm.
        assert!((w.edge * 1000.0 - 10.29).abs() < 0.01, "{}", w.edge);
        assert!((w.range - (0.055 + w.edge)).abs() < 1e-12);
        // Its bearing there is -75.54 degrees, near the navigation's -75.7.
        let end = [w.position[0] + w.edge * w.look[0], w.position[1] + w.edge * w.look[1]];
        assert!((end[0].hypot(end[1]) - 0.175).abs() < 1e-9);
        assert!((end[1].atan2(end[0]) / DEG + 75.54).abs() < 0.01, "{}", end[1].atan2(end[0]) / DEG);
        // The navigation's own origin, 43.22 mm and -169.58 mm, is 10.19 mm
        // out on the beam and 0.47 mm off it.
        let (dx, dy) = (0.04322 - w.position[0], -0.16958 - w.position[1]);
        let (out, off) = (dx * w.look[0] + dy * w.look[1], dx * w.look[1] - dy * w.look[0]);
        assert!((out * 1000.0 - 10.19).abs() < 0.01 && (off * 1000.0).abs() < 0.5, "{out} {off}");
        // An origin outside the circle, or a beam that points away, has none.
        assert_eq!(edge_offset([0.3, 0.0, 0.0], [1.0, 0.0, 0.0], 0.175), 0.0);
        assert!((edge_offset([0.0; 3], [0.0, -1.0, 0.0], 0.175) - 0.175).abs() < 1e-12);
    }

    #[test]
    fn beside_a_wall_the_distance_is_the_ray_minus_the_edge_offset() {
        // The ray keeps the chassis configuration's pose: origin (39.18,
        // -160.21) mm, yaw -64 degrees about +Z. The wall is parallel to the
        // heading, so the ray is the lateral distance over sin 64.
        let w = beside_wall(0.010);
        let fit = w.fit.wall.as_ref().unwrap();
        let (look, at, edge) = (fit.look, fit.position, fit.edge);
        assert!((look[0] - (-64.0 * DEG).cos()).abs() < 1e-5 && (look[1] - (-64.0 * DEG).sin()).abs() < 1e-5, "{look:?}");
        assert!((at[0] - 0.03918).abs() < 1e-9 && (at[1] + 0.16021).abs() < 1e-9 && (at[2] - 0.042).abs() < 1e-9, "{at:?}");
        let r = response();
        // The shell is a cylinder of 176.5 mm: the ray is (16.29 + g) / sin
        // 64 and the reported distance that minus 10.29 mm.
        let ray = |gap: f64| (0.1765 + gap - 0.16021) / (64.0 * DEG).sin() * 1000.0;
        let edge_mm = edge * 1000.0;
        for (gap, ray_want, d_want) in [
            (0.0, 18.12, 7.83),
            (0.0037, 22.24, 11.95),
            (0.005, 23.69, 13.40),
            (0.010, 29.25, 18.96),
            (0.020, 40.38, 30.09),
            (0.040, 62.63, 52.34),
            (0.050, 73.75, 63.46),
        ] {
            let w = beside_wall(gap);
            let seen = w.read().wall.map(|d| d * 1000.0);
            let code = wall_code(&r, w.read().wall);
            println!("gap {:5.1} mm: d {seen:?} mm, code {code}, firmware {} mm (ray {:.2})", gap * 1000.0, firmware_mm(f64::from(code)), ray(gap));
            assert!((ray(gap) - ray_want).abs() < 0.01 && (ray(gap) - edge_mm - d_want).abs() < 0.02, "gap {gap}");
            if d_want <= 55.0 {
                let seen = seen.expect("a wall in range");
                assert!((seen - d_want).abs() < 0.02, "gap {gap}: {seen} vs {d_want}");
            } else {
                // Beyond the last knot after the subtraction: no hit.
                assert_eq!(seen, None, "gap {gap}");
                assert_eq!(code, 1023);
            }
        }
        // The navigation software regulates the reading to 12 mm
        // (interoperability analysis): g = 3.7 mm.
        let w = beside_wall(0.0037);
        let reported = f64::from(firmware_mm(f64::from(wall_code(&r, w.read().wall))));
        assert!((reported - 12.0).abs() <= 0.5, "{reported}");
        // At contact the reading is 7.8 mm, so 12 mm needs no pushing in.
        let w = beside_wall(0.0);
        let reported = f64::from(firmware_mm(f64::from(wall_code(&r, w.read().wall))));
        assert!((reported - 7.83).abs() <= 0.5, "{reported}");
        // Open floor with no wall in sight: the miss code.
        let free = Worker::new();
        assert_eq!(free.read().wall, None);
        assert_eq!(wall_code(&r, free.read().wall), 1023);
    }

    #[test]
    fn the_shell_is_the_outer_surface_the_gap_is_measured_from() {
        for (gap, touching) in [(0.003, false), (-0.003, true)] {
            let mut w = beside_wall(gap);
            let mut now = 0;
            let mut touched = false;
            for _ in 0..8 {
                w.step(now, [0.0; 2]);
                now += SPAN;
                touched |= w.dynamics.state().touching;
            }
            assert_eq!(touched, touching, "gap {gap}");
        }
    }

    /// Steps of a drive beside the wall, from the worker's events.
    fn drive(duty: [f64; 2], spans: u64) -> (Vec<Event>, Worker) {
        let mut w = beside_wall(0.010);
        let mut events = Vec::new();
        for k in 0..spans {
            let now = k * SPAN;
            let span = w.step(now, duty);
            assert!(span.iter().all(|e| e.tick >= now && e.tick < now + SPAN), "{span:?} outside the span at {now}");
            assert!(span.windows(2).all(|p| p[0].tick <= p[1].tick));
            events.extend(span);
        }
        (events, w)
    }

    #[test]
    fn wall_events_are_reported_at_the_span_start_only_when_the_code_changes() {
        let (events, w) = drive([0.4, 0.35], 300);
        let codes = walls(&events);
        let distinct: std::collections::BTreeSet<_> = codes.iter().map(|c| c.1).collect();
        println!("{} wall events, {} distinct codes, first {:?}, last {:?}", codes.len(), distinct.len(), codes[0], codes.last().unwrap());
        // The first step reports the level the MCU does not have yet, at
        // its start; every event sits on a span boundary, and no event
        // repeats the code before it.
        assert_eq!(codes[0].0, 0);
        assert!(codes.iter().all(|(t, _)| t % SPAN == 0));
        assert!(codes.windows(2).all(|p| p[0].1 != p[1].1 && p[0].0 < p[1].0));
        assert!(distinct.len() > 5, "the robot moves along the wall: {distinct:?}");
        assert_eq!(w.wall, Some(codes.last().unwrap().1));
        // The same inputs give the same events, bit for bit.
        let (again, _) = drive([0.4, 0.35], 300);
        assert_eq!(events, again);
    }

    #[test]
    fn a_robot_at_rest_reports_its_code_once_and_the_queue_is_state() {
        let mut w = beside_wall(0.010);
        let code = wall_code(&response(), w.read().wall);
        let first = w.step(0, [0.0; 2]);
        assert_eq!(walls(&first), [(0, code)]);
        let again = w.step(SPAN, [0.0; 2]);
        assert!(walls(&again).is_empty(), "{again:?}");
        // The snapshot carries the events still to be applied.
        let Reply::Snapshot(snap) = w.handle(Request::LidarFlushSnapshot(SPAN)) else { panic!() };
        assert!(walls(&snap.pending).is_empty());
        let mut w = beside_wall(0.010);
        w.step(0, [0.0; 2]);
        let Reply::Snapshot(snap) = w.handle(Request::LidarFlushSnapshot(0)) else { panic!() };
        assert_eq!(walls(&snap.pending).len(), 1);
        // A board that restarted holds no code: it is reported again, and a
        // robot with the code already applied reports nothing.
        w.handle(Request::Reset { keep: true, edge: None });
        assert_eq!(w.wall, None);
        let Reply::ContactUpdate(events) = w.handle(Request::ContactUpdate(5 * SPAN)) else { panic!() };
        let [(tick, code)] = walls(&events)[..] else { panic!("{events:?}") };
        assert_eq!((tick, Some(code)), (5 * SPAN, w.wall));
        let Reply::ContactUpdate(events) = w.handle(Request::ContactUpdate(6 * SPAN)) else { panic!() };
        assert!(walls(&events).is_empty());
        // A wall that appears after the robot stood still is reported.
        w.handle(Request::LoadLidar(Box::new(
            lidar::Lidar::new(1, 1, 1.0, ".", [0.5, 0.5, 0.0], 0, [0.0; 3]).unwrap().with_sensor(robot::active().scanner()),
        )));
        let Reply::ContactUpdate(events) = w.handle(Request::ContactUpdate(7 * SPAN)) else { panic!() };
        assert_eq!(walls(&events), [(7 * SPAN, 1023)]);
    }

    #[test]
    fn a_model_without_the_response_produces_no_wall_events() {
        let s6 = robot::Robot::parse(include_str!("../../../robots/roborock-s6-pure.sdf")).unwrap();
        assert!(s6.model.sensors.iter().all(|s| s.wall.is_none()));
        let mut w = Worker::with_model(&s6.model);
        assert!(w.fit.wall.is_none());
        let mut events = Vec::new();
        for k in 0..60 {
            events.extend(w.step(k * SPAN, [0.3, 0.2]));
        }
        events.extend(w.contact_update(60 * SPAN));
        assert!(walls(&events).is_empty() && w.wall.is_none(), "{events:?}");
    }
}

/// Where the robot's sensors sit, from its model. Positions are relative
/// to the axle midpoint on the floor, in the body frame.
struct Fit {
    /// Model and unloaded spring positions for the physics viewer.
    model: u32,
    spring_reference: [f64; 2],
    /// The axle midpoint on the floor in the model frame.
    axle: [f64; 3],
    /// Rolling radius of each drive wheel and rim travel per pulse, m.
    wheel: [f64; 2],
    pitch: [f64; 2],
    imu: [f64; 3],
    scanner: [f64; 3],
    /// Up to four floor sensors in ADC rank order: position, viewing
    /// direction, range and the range beyond which there is no floor.
    floor: Vec<([f64; 3], [f64; 3], f64, f64)>,
    bumper_trigger: f64,
    wheel_drop: [f64; 2],
    lds_cap: Option<f64>,
    /// Static tyre friction of the first named floor surface: every floor's,
    /// except the floor regions a scene's surface file gives a surface of
    /// their own (see `ground`), whose coefficient is read from the same
    /// table when the scene loads.
    floor_friction: f64,
    /// The wall-follow receiver, when the model says how it reaches the MCU.
    wall: Option<WallFit>,
}

/// The wall-follow sensor: one ray, and its conversion to ADC counts.
struct WallFit {
    /// Ray origin relative to the axle midpoint, body frame, and direction.
    position: [f64; 3],
    look: [f64; 3],
    /// Longest distance the ray measures, m (the response's reach plus
    /// `edge`).
    range: f64,
    /// Length of the beam's path inside the navigation software's robot
    /// circle (radius from interoperability analysis), m: subtracted from the ray length to give the reported
    /// distance.
    edge: f64,
    response: robot::WallResponse,
}

/// Length of the part of the ray from `origin` along `look` (plan view, body
/// frame about the robot centre) that lies inside the circle of `radius`:
/// the distance to the point where the beam leaves it. Zero when the origin
/// is outside the circle or the beam never meets it.
fn edge_offset(origin: [f64; 3], look: [f64; 3], radius: f64) -> f64 {
    let norm = look[0].hypot(look[1]);
    let (ux, uy) = (look[0] / norm, look[1] / norm);
    let along = origin[0] * ux + origin[1] * uy;
    let inside = origin[0] * origin[0] + origin[1] * origin[1];
    let disc = along * along - inside + radius * radius;
    if !(norm > 0.0) || inside >= radius * radius || disc <= 0.0 {
        return 0.0;
    }
    disc.sqrt() - along
}

impl Fit {
    fn new(model: &robot::Model) -> Self {
        let joint = |name: &str| model.joints.iter().find(|j| j.name == name);
        let drive = ["drive_left", "drive_right"].map(|n| joint(n).expect("checked by Model::parse"));
        let axle = [
            (drive[0].origin[0] + drive[1].origin[0]) / 2.0,
            (drive[0].origin[1] + drive[1].origin[1]) / 2.0,
            0.0,
        ];
        let wheel = drive.map(|d| {
            model.links[d.child]
                .collisions
                .iter()
                .find_map(|c| match (c.name.as_str(), c.shape) {
                    ("tyre", robot::Shape::Cylinder { radius, .. }) => Some(radius),
                    _ => None,
                })
                .expect("checked by Model::parse")
        });
        let pitch = std::array::from_fn(|i| std::f64::consts::TAU * wheel[i] / model.encoder_ticks[i]);
        // A sensor's pose in the model frame, from its link's pose.
        let place = |sensor: &robot::Sensor| {
            let link = model.links[sensor.link].pose;
            let frame = rotation(link[3], link[4], link[5]);
            let [x, y, z, roll, pitch, yaw] = sensor.pose;
            let at = apply(&frame, [x, y, z]);
            let position = std::array::from_fn(|i| link[i] + at[i] - axle[i]);
            let look = apply(&frame, apply(&rotation(roll, pitch, yaw), [1.0, 0.0, 0.0]));
            (position, look)
        };
        let named = |name: &str| model.sensors.iter().find(|s| s.name == name);
        let floor = model
            .sensors
            .iter()
            .filter(|s| s.name.starts_with("cliff_"))
            .take(4)
            .map(|s| {
                let (position, look) = place(s);
                let range = s.lidar.map_or(0.1, |l| l.range[1]);
                (position, look, range, s.threshold.unwrap_or(range))
            })
            .collect();
        Self {
            model: crate::sil_contract::model_id(&model.name),
            spring_reference: ["suspension_left", "suspension_right"]
                .map(|name| joint(name).expect("checked by Model::parse").spring_reference),
            axle,
            wheel,
            pitch,
            imu: named("imu").map_or([0.0; 3], |s| place(s).0),
            scanner: named("lds").map_or([0.0; 3], |s| place(s).0),
            floor,
            bumper_trigger: model.bumper_trigger,
            wheel_drop: model.wheel_drop_trigger,
            lds_cap: model.lds_cap_trigger,
            floor_friction: model.floor_friction.first().map_or(0.7, |f| f.1[0]),
            wall: named("wall_follow").and_then(|s| {
                let (position, look) = place(s);
                let response = s.wall.clone()?;
                // The model origin lies on the axle line, so the sensor's
                // plan position about the axle midpoint is also about the
                // robot centre that radius is measured from.
                let edge = response.edge_radius.map_or(0.0, |r| edge_offset(position, look, r));
                Some(WallFit {
                    position,
                    look,
                    range: s.lidar.map_or(0.1, |l| l.range[1]) + edge,
                    edge,
                    response,
                })
            }),
        }
    }
}

/// How the robot moves over one span: linear between its ends, as the
/// integrator moves it.
#[derive(Clone, Copy, Debug)]
struct Path {
    start: u64,
    from: Body,
    to: Body,
}

impl Path {
    fn still(body: Body) -> Self {
        Self {
            start: 0,
            from: body,
            to: body,
        }
    }

    fn at(&self, tick: u64) -> Body {
        let f = (tick.saturating_sub(self.start) as f64 / SPAN as f64).min(1.0);
        self.from.lerp(&self.to, f)
    }
}

/// What the sensors measure at one instant, before thresholds.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Reading {
    /// Wheel angles relative to their hubs, rad.
    angle: [f64; 2],
    /// Suspension and scanner cap joint coordinates in metres (down negative).
    suspension: [f64; 2],
    cap: Option<f64>,
    /// Bumper shell displacement, m, positive pushed in, and the lateral
    /// position of the contact that pushes it.
    bumper: f64,
    side: Option<f64>,
    /// Floor sensor ranges, m; the full range when nothing is in view.
    floor: [f64; 4],
    /// Wall-follow ray length, m; none when it meets no wall within range.
    wall: Option<f64>,
}

/// Contacts at a boundary. The switch events update them within the span.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Touch {
    /// Some part of the robot touches a wall or unknown space.
    contact: bool,
    wheel_drop: [bool; 2],
    lds_cap: Option<bool>,
}

/// The switch and floor sensor levels for one reading.
fn levels(fit: &Fit, r: &Reading) -> (u8, u8) {
    let pressed = r.bumper >= fit.bumper_trigger;
    let mut switches = 0;
    if let Some(y) = r.side {
        switches |= u8::from(pressed && y >= -CENTRE_BAND);
        switches |= u8::from(pressed && y <= CENTRE_BAND) << 1;
    }
    let mut missing = 0;
    for (i, (.., threshold)) in fit.floor.iter().enumerate() {
        missing |= u8::from(r.floor[i] > *threshold) << i;
    }
    (switches, missing)
}

/// A single-channel disc with an unmeasured initial phase at the
/// centre of a dark half-pitch. Integrate the signed wheel coordinate.
/// A reversal retraces the same slots. Repeated motion inside a gap
/// cannot accumulate a fictitious edge. The speed within one span is
/// approximated by the actual angular displacement divided by its time.
fn encoder_slots(
    wheel: usize,
    now: u64,
    start: f64,
    end: f64,
    events: &mut Vec<Event>,
) -> u64 {
    // A solver that blew up must not count edges for ever.
    if !(end - start).is_finite() || (end - start).abs() > 1e3 {
        return 0;
    }
    // Coordinates in pitches, with half-open intervals at slot boundaries.
    let a = 2. * start + 0.5;
    let b = 2. * end + 0.5;
    let mut slot = a.floor() as i64;
    let last = b.floor() as i64;
    let mut rises = 0;
    while slot != last {
        let next = if last > slot { slot + 1 } else { slot - 1 };
        let boundary = slot.max(next) as f64;
        let fraction = (boundary - a) / (b - a);
        let high = next & 1 != 0;
        events.push(Event {
            tick: now + ((fraction * SPAN as f64) as u64).min(SPAN - 1),
            signal: Signal::Encoder { wheel, high },
        });
        rises += u64::from(high);
        slot = next;
    }
    rises
}

/// Tick in `[start, start + SPAN)` at which a quantity going linearly
/// from `a` to `b` over the span reaches `level`; the middle of the span
/// when it does not pass it.
fn crossing(start: u64, a: f64, b: f64, level: f64) -> u64 {
    let f = if (a < level) != (b < level) {
        ((level - a) / (b - a)).clamp(0.0, 1.0)
    } else {
        0.5
    };
    start + ((f * SPAN as f64) as u64).min(SPAN - 1)
}

/// The prismatic coordinates decrease on extension or compression. Compare
/// positive travel to each trigger so equality has the same meaning as in
/// `crossing`. On reset re-assert held switches and recover any later edge
/// from the retained physical span, without looking ahead on the new board.
fn travel_events(
    fit: &Fit,
    start: u64,
    before: &Reading,
    after: &Reading,
    reset_at: Option<u64>,
    events: &mut Vec<Event>,
) {
    let mut relay = |a: f64, b: f64, threshold: f64, signal: &dyn Fn(bool) -> Signal| {
        let (was, is) = (a >= threshold, b >= threshold);
        let edge = (was != is).then(|| crossing(start, a, b, threshold));
        if let Some(now) = reset_at {
            let held = if edge.is_some_and(|t| t <= now) {
                is
            } else {
                was
            };
            // The bench restores its last driven levels. A release due at
            // this very tick may still have been pending on the old board.
            if held || edge == Some(now) {
                events.push(Event {
                    tick: now,
                    signal: signal(held),
                });
            }
        }
        if let Some(tick) = edge.filter(|&t| reset_at.is_none_or(|now| t > now)) {
            events.push(Event {
                tick,
                signal: signal(is),
            });
        }
    };
    for side in 0..2 {
        relay(
            -before.suspension[side],
            -after.suspension[side],
            -fit.wheel_drop[side],
            &|lifted| Signal::Drop { side, lifted },
        );
    }
    if let (Some(a), Some(b), Some(trigger)) = (before.cap, after.cap, fit.lds_cap) {
        relay(-a, -b, trigger, &|pressed| Signal::Cap { pressed });
    }
}

/// The current span: its motion and what it produced.
struct Span {
    path: Path,
    duty: [f64; 2],
    /// Rim speeds during the span, m/s.
    wheels: [f64; 2],
    /// The IMU point's velocity and the body's angular velocity during the
    /// span, world frame.
    velocity: [f64; 3],
    spin: [f64; 3],
    events: Vec<Event>,
    /// Sensor readings and contacts at the start, rising edges and input
    /// levels before the span.
    reading: Reading,
    touch: Touch,
    pulses: [u64; 2],
    inputs: (u8, u8),
    /// The wall-follow code the MCU had before the span.
    wall: Option<u16>,
}

// ── worker state (lives on the physics thread) ─────────────────────

/// Kept private to this worker until the controller supplies matching inputs.
/// The board and plugin paths complete the live row at different instants.
#[derive(Debug)]
pub struct Captured {
    pub physics: history::PhysicsV1,
    pub truth: truth::TruthV1,
    pub live: robot_live::RobotLiveV1,
}

// First boundary on or after each 1/60 s target. In 50 ms there are
// exactly 20 boundaries and three targets. No floating point drift.
fn record_step(sequence: u64) -> bool {
    matches!((sequence - 1) % 20, 0 | 7 | 14)
}

#[test]
fn simulated_sampling_has_no_drift() {
    let ticks: Vec<_> = (1..=4000).filter(|&n| record_step(n)).map(|n| (n-1)*SPAN).collect();
    assert_eq!(ticks.len(), 600);
    for (i,t) in ticks.into_iter().enumerate() {
        let target = i as u64 * 1_200_000;
        assert!(t >= target && t < target + SPAN);
    }
}

/// The viewer's own differentiation state. Sampling must never touch the
/// IMU's sample clock, noise, or previous measurement.
struct Viewer {
    recording: bool,
    captured: Option<Box<Captured>>,
    history: &'static history::History,
    skins: &'static crate::soft_view::Slot,
    sequence: u64,
    velocity: Option<[f64; 3]>,
    /// Only robot workers have an inspector. A standalone MCU bench can
    /// take the process-wide truth slot without taking these readings.
    inspector: Option<&'static robot_live::Slot>,
    boundary: Option<robot_live::RobotLiveV1>,
    /// Acquisition counter at the last stop, independent of the ray stream.
    sweep_start: u64,
}

impl Viewer {
    fn new(
        history: &'static history::History,
        skins: &'static crate::soft_view::Slot,
        run: u32,
        inspector: Option<&'static robot_live::Slot>,
    ) -> Self {
        history.begin(run);
        skins.begin(run);
        if let Some(slot) = inspector {
            slot.begin(run);
        }
        Self {
            history,
            skins,
            sequence: 0,
            velocity: None,
            inspector,
            boundary: None,
            recording: false,
            captured: None,
            sweep_start: 0,
        }
    }
}

struct Worker {
    cleaning: Option<robot::CleaningDrives>,
    fit: Fit,
    dynamics: dynamics::Dynamics,
    lidar: Option<lidar::Lidar>,
    edge: Option<[f64; 4]>,
    span: Option<Span>,
    /// The latest instant a request named.
    clock: u64,
    /// Sensor readings and contacts at the end of the integrated time.
    reading: Reading,
    touch: Touch,
    /// The new board starts with released switch levels.
    reassert_travel: bool,
    /// Accumulated rim travel of each wheel, either direction, m, and the
    /// half pitches it has passed.
    odometer: [f64; 2],
    halves: [u64; 2],
    pulses: [u64; 2],
    /// Bumper and floor levels the MCU has once it applied the events so
    /// far.
    switches: u8,
    missing: u8,
    /// The wall-follow code the MCU has once it applied the events so far;
    /// none before the first one.
    wall: Option<u16>,
    /// The scene's walls and unknown cells, which the wall-follow ray meets:
    /// the same boxes as the dynamics' obstacles.
    walls: Vec<dynamics::Block>,
    /// In a scene with a mesh, the mesh, which the wall-follow ray meets
    /// instead, and the pose that carries the world frame into its map
    /// frame.
    mesh: Option<(std::sync::Arc<crate::mesh_scene::MeshScene>, rapier3d_f64::prelude::Pose)>,
    illuminated: bool,
    /// The previous IMU sample's span, IMU point velocity and attitude,
    /// and its specific force.
    imu: Option<(u64, [f64; 3], [f64; 3], [f64; 3])>,
    noise: imu::Noise,
    /// Zero without a session seed: the model's own noise sequence.
    seed_mix: u64,
    faults: crate::disturb::Physical,
    supply_v: Option<f64>,
    board_step: BoardStep,
    /// Publishes the true state for a viewer; reads nothing back.
    truth: truth::Writer,
    viewer: Option<Viewer>,
}

impl Worker {
    fn new() -> Self {
        Self::with_model(&robot::active().model)
    }

    fn with_model(model: &robot::Model) -> Self {
        let fit = Fit::new(model);
        let mut dynamics = dynamics::Dynamics::new(model, fit.floor_friction);
        for _ in 0..SETTLE {
            dynamics.step([0.0; 2]);
        }
        // Settled; put the axle back on the origin, heading along +X.
        let axle = dynamics.state().axle;
        let origin = dynamics.state().origin;
        dynamics.place(origin[0] - axle[0], origin[1] - axle[1], 0.0);
        let mut worker = Self {
            cleaning: None,
            fit,
            dynamics,
            lidar: None,
            edge: None,
            span: None,
            clock: 0,
            reading: Reading::default(),
            touch: Touch::default(),
            reassert_travel: true,
            odometer: [0.0; 2],
            halves: [1; 2],
            pulses: [0; 2],
            switches: 0,
            missing: 0,
            wall: None,
            walls: Vec::new(),
            mesh: None,
            illuminated: false,
            imu: None,
            noise: imu::Noise::new(
                model.sensors.iter().find_map(|s| s.imu),
                model.sensors.iter().find_map(|s| s.imu).map_or(robot::IMU_SEED, |f| f.seed),
            ),
            seed_mix: 0,
            faults: Default::default(),
            supply_v: None,
            board_step: Default::default(),
            truth: truth::Writer::idle(),
            viewer: None,
        };
        worker.reading = worker.read();
        worker.touch = worker.touch();
        worker
    }

    fn touch(&self) -> Touch {
        let s = self.dynamics.state();
        Touch {
            contact: s.touching,
            wheel_drop: std::array::from_fn(|i| s.suspension[i] <= self.fit.wheel_drop[i]),
            lds_cap: self.fit.lds_cap.zip(s.lds_cap).map(|(trigger, q)| -q >= trigger),
        }
    }

    /// The robot as the dynamics has it now, at the end of the integrated
    /// time.
    fn body(&self) -> Body {
        let s = self.dynamics.state();
        let [roll, pitch, yaw] = s.attitude;
        let turn = rotation(roll, pitch, yaw);
        let scanner = apply(&turn, self.fit.scanner);
        Body {
            pose: [s.axle[0], s.axle[1], yaw],
            z: s.axle[2],
            roll,
            pitch,
            scanner: [s.axle[0] + scanner[0], s.axle[1] + scanner[1], yaw],
            scanner_z: s.axle[2] + scanner[2],
        }
    }

    fn path(&self) -> Path {
        self.span.as_ref().map_or_else(|| Path::still(self.body()), |s| s.path)
    }

    /// Approximate bristle engagement from the physical floor under the
    /// roller and rotating sweep. Independent of cliff inputs and commands.
    fn brush_contact(&self, spec: &robot::CleaningDrives) -> [f64; 2] {
        let body = self.body();
        let turn = body.rotation();
        let axle = [body.pose[0], body.pose[1], body.z];
        let down = apply(&turn, [0., 0., -1.]);
        let engagement = |at: [f64; 3], x, y, travel: f64| {
            let local = [at[0] + x, at[1] + y, at[2]];
            let offset = apply(&turn, std::array::from_fn(|i| local[i] - self.fit.axle[i]));
            let origin = std::array::from_fn(|k| axle[k] + offset[k]);
            self.dynamics.floor_ray(origin, down, at[2] + travel)
                .map_or(0., |gap| (1. + (at[2] - gap) / travel).clamp(0., 2.))
        };
        let [main, side] = spec.position;
        let travel = spec.travel.min(spec.roller_radius - main[2]);
        let roller = [-spec.half_width, 0., spec.half_width]
            .map(|y| engagement(main, 0., y, travel)).iter().sum::<f64>() / 3.;
        let r = spec.sweep;
        let sweep = [(r, 0.), (-r, 0.), (0., r), (0., -r)]
            .map(|(x, y)| engagement(side, x, y, side[2])).iter().sum::<f64>() / 4.;
        [roller, sweep]
    }

    /// Wheel angles, shell and floor sensors at the end of the integrated
    /// time.
    fn read(&self) -> Reading {
        let s = self.dynamics.state();
        let body = self.body();
        let turn = body.rotation();
        let axle = [body.pose[0], body.pose[1], body.z];
        let mut floor = [0.0; 4];
        for (i, (at, look, range, _)) in self.fit.floor.iter().enumerate() {
            let offset = apply(&turn, *at);
            let origin = std::array::from_fn(|k| axle[k] + offset[k]);
            floor[i] = self
                .dynamics
                .floor_ray(origin, apply(&turn, *look), *range)
                .unwrap_or(*range);
        }
        for (value, (sight, (_, _, range, _))) in floor.iter_mut().zip(self.faults.cliff.iter().zip(&self.fit.floor)) {
            match sight {
                crate::disturb::Sight::Clear => {}
                crate::disturb::Sight::Dark => *value = *range,
                crate::disturb::Sight::Blocked => *value = 0.0,
            }
        }
        let wall = self.fit.wall.as_ref().and_then(|w| {
            let offset = apply(&turn, w.position);
            let origin = std::array::from_fn(|k| axle[k] + offset[k]);
            let ray = match &self.mesh {
                None => wall_ray(&self.walls, origin, apply(&turn, w.look), w.range),
                Some((mesh, to_map)) => {
                    use rapier3d_f64::prelude::Vector;
                    let at = *to_map * Vector::from(origin);
                    let look = to_map.rotation * Vector::from(apply(&turn, w.look)).try_normalize()?;
                    mesh.ray([at.x, at.y, at.z], [look.x, look.y, look.z], w.range)
                }
            };
            let ray = self.lidar.as_ref().and_then(|scan|
                scan.dock_ray(origin, apply(&turn, w.look), ray.unwrap_or(w.range))
            ).or(ray);
            let soft = self.dynamics.furnishings.iter().filter_map(|b|
                b.skin.ray(origin.into(), apply(&turn, w.look).into(), ray.unwrap_or(w.range))
            ).reduce(f64::min);
            soft.or(ray).map(|ray| (ray - w.edge).max(0.0))
        });
        let wall = match self.faults.wall {
            crate::disturb::Sight::Clear => wall,
            crate::disturb::Sight::Dark => None,
            crate::disturb::Sight::Blocked => Some(0.0),
        };
        Reading {
            angle: [s.wheels[0].angle, s.wheels[1].angle],
            suspension: s.suspension,
            cap: s.lds_cap,
            bumper: -s.bumper,
            // A shell pushed in without a contact (springing back) keeps
            // the side of the contact that pushed it.
            side: s.bumper_contact.or(if -s.bumper > 0.0 { self.reading.side } else { None }),
            floor,
            wall,
        }
    }

    /// Publish the robot and the turntable at `now`, the start of the span
    /// about to be integrated, for a viewer in another thread.
    fn publish_truth(&mut self, now: u64, body: &Body) {
        if self.truth.is_idle() {
            return;
        }
        let frame = match &self.lidar {
            Some(scan) => {
                let pose = scan.to_scene(body.pose);
                let at = scan.to_scene(body.scanner);
                truth::Frame {
                    ticks: now,
                    pose,
                    z: body.z,
                    roll: body.roll,
                    pitch: body.pitch,
                    floor_z: scan.floor_z(),
                    scanner: scan.head().map(|h| truth::Scanner {
                        at: [at[0], at[1]],
                        head: h.angle,
                        rpm: h.rpm,
                        spinning: h.spinning,
                        bin: h.bin,
                        bins: h.bins as u32,
                        z: scan.floor_z() + body.scanner_z,
                    }),
                }
            }
            None => truth::Frame {
                ticks: now,
                pose: body.pose,
                z: body.z,
                roll: body.roll,
                pitch: body.pitch,
                floor_z: 0.0,
                scanner: None,
            },
        };
        let published = self.truth.publish(&frame);

        // Independent of the latest-only slot: the desktop's standalone
        // bench may start while Linux or the example firmware is running.
        let Some(viewer) = &mut self.viewer else { return };
        let s = self.dynamics.state();
        let roller = self.dynamics.roller_angle();
        let turn = body.rotation();
        let mut force = match viewer.velocity.replace(s.velocity) {
            Some(before) => std::array::from_fn(|i| (s.velocity[i] - before[i]) / dynamics::DT),
            None => [0.0; 3],
        };
        force[2] += imu::GRAVITY;
        let (run, epoch) = self.truth.identity();
        // Latest-only surface snapshots at 50 Hz of virtual time.
        if viewer.sequence % 8 == 0 {
            let skins = self.lidar.as_ref().map_or(&[][..], |scan| scan.skins.as_slice());
            viewer.skins.publish(run, epoch, skins);
        }
        viewer.sequence += 1;
        let row = history::PhysicsV1 {
            abi: 1,
            size: history::SIZE,
            run,
            epoch,
            sequence: viewer.sequence,
            ticks: now,
            roll: body.roll,
            pitch: body.pitch,
            accel: unapply(&turn, force),
            yaw_rate: unapply(&turn, s.angular_velocity)[2],
            suspension: s.suspension,
            compression: std::array::from_fn(|i| s.suspension[i] - self.fit.spring_reference[i]),
            angle: s.wheels.map(|w| w.angle),
            speed: s.wheels.map(|w| w.speed),
            rim: std::array::from_fn(|i| s.wheels[i].speed * self.fit.wheel[i]),
            load: s.wheels.map(|w| w.load),
            swivel: s.swivel,
            roller: roller.unwrap_or_default(),
            bumper: s.bumper,
            cap: s.lds_cap.unwrap_or_default(),
            head: frame.scanner.map_or(0.0, |h| h.head),
            rpm: frame.scanner.map_or(0.0, |h| h.rpm),
            flags: u32::from(frame.scanner.is_some()) * truth::FLAG_HEAD
                | u32::from(frame.scanner.is_some_and(|h| h.spinning)) * truth::FLAG_SPINNING
                | u32::from(s.wheels[0].slipping) << 2
                | u32::from(s.wheels[1].slipping) << 3
                | u32::from(s.lds_cap.is_some()) << 4
                | u32::from(roller.is_some()) << 5
                | u32::from(viewer.inspector.is_none()) * history::BENCH,
            model: self.fit.model,
        };
        viewer.history.publish(row);
        if viewer.inspector.is_some() {
            let live = robot_live::RobotLiveV1 {
                abi: 1,
                size: robot_live::SIZE,
                run,
                epoch,
                sequence: row.sequence,
                ticks: now,
                velocity: [unapply(&turn, s.velocity)[0], row.yaw_rate],
                rim: row.rim,
                travel_mm: (-s.bumper).max(0.0) * 1000.0,
                pose: frame.pose,
                rpm: row.rpm,
                // Sequential bins wrap once per turn, so the latest sweep
                // fills one bearing per sample until all have been seen.
                rays: match (&self.lidar, frame.scanner) {
                    (Some(scan), Some(head)) if head.spinning => {
                        scan.sample_count().saturating_sub(viewer.sweep_start).min(u64::from(head.bins))
                    }
                    _ => 0,
                },
                flags: (row.flags & (truth::FLAG_HEAD | truth::FLAG_SPINNING))
                    | (((1 << self.fit.floor.len()) - 1) * robot_live::FIRST_CLIFF),
                ..Default::default()
            };
            viewer.boundary = Some(live);
            if viewer.recording && record_step(row.sequence) {
                viewer.captured = Some(Box::new(Captured { physics: row, truth: published, live }));
            }
        }
    }

    fn dock_input(&self, now: u64, body: &Body) -> Option<Signal> {
        let scan = self.lidar.as_ref()?;
        let dock = scan.dock.as_ref()?;
        let rx = &dock.board.as_ref()?.receivers;
        Some(Signal::Dock {
            seated: dock.seated(body),
            masks: self.faults.ir(dock.beacon.visible(now, rx, body, scan)),
        })
    }

    /// Re-evaluate the optical paths at actual bit starts. A start on the
    /// span boundary uses Dock itself. The MCU side times each trailing edge.
    fn dock_pulses(&self, path: Path, now: u64, events: &mut Vec<Event>) {
        let Some(scan) = &self.lidar else { return };
        let Some(dock) = &scan.dock else { return };
        let Some(board) = &dock.board else { return };
        let timing = dock.beacon.timing_ticks();
        let mut tick = crate::beacon::next_pulse(now, timing);
        while tick < path.start + SPAN {
            let masks = self.faults.ir(dock.beacon.visible(tick, &board.receivers, &path.at(tick), scan));
            events.push(Event {
                tick,
                signal: Signal::DockIr { masks },
            });
            tick = crate::beacon::next_pulse(tick, timing);
        }
    }

    #[cfg(test)]
    /// Integrate one span from `now` and stamp its input changes.
    fn step(&mut self, now: u64, duty: [f64; 2]) -> Vec<Event> {
        self.integrate(now, duty, None).0
    }

    fn integrate(&mut self, now: u64, duty: [f64; 2], supply_v: Option<f64>)
        -> (Vec<Event>, Option<[f64; 2]>)
    {
        if let Some(span) = &self.span {
            assert_eq!(now, span.path.start + SPAN, "physics step off its 2.5 ms schedule");
        }
        self.flush(now);
        let from = self.body();
        let dock = self.dock_input(now, &from);
        self.publish_truth(now, &from);
        let before = self.reading;
        let (pulses, inputs, wall) = (self.pulses, (self.switches, self.missing), self.wall);
        let winding_a = if let Some(v) = supply_v {
            Some(self.dynamics.step_powered(duty, v))
        } else {
            self.dynamics.step(duty);
            None
        };
        if !self.dynamics.furnishings.is_empty() {
            self.update_skins(Some(now));
        }
        let after = self.read();
        let mut events = Vec::new();

        for i in 0..2 {
            let (kept, counted, odometer, halves) = (events.len(), self.pulses[i], self.odometer[i], self.halves[i]);
            if winding_a.is_some() {
                let pitches = self.fit.wheel[i] / self.fit.pitch[i];
                self.pulses[i] += encoder_slots(
                    i, now, before.angle[i] * pitches, after.angle[i] * pitches, &mut events,
                );
                if self.faults.encoder_cut[i] {
                    events.truncate(kept);
                    self.pulses[i] = counted;
                }
                continue;
            }
            // Native and legacy mechanical traces keep their original
            // accumulated-rim-travel convention in both directions.
            let travel = (after.angle[i] - before.angle[i]).abs() * self.fit.wheel[i];
            // A solver that blew up must not count edges for ever.
            let travel = if travel.is_finite() && travel < 1.0 { travel } else { 0.0 };
            let (start, half) = (self.odometer[i], self.fit.pitch[i] / 2.0);
            let end = start + travel;
            loop {
                let at = (self.halves[i] + 1) as f64 * half;
                if at >= end {
                    break;
                }
                self.halves[i] += 1;
                let high = self.halves[i] % 2 == 0;
                let f = (at - start) / travel;
                let tick = now + ((f * SPAN as f64) as u64).min(SPAN - 1);
                events.push(Event {
                    tick,
                    signal: Signal::Encoder { wheel: i, high },
                });
                self.pulses[i] += u64::from(high);
            }
            self.odometer[i] = end;
            // A disconnected encoder: the disc turns, nothing arrives.
            if self.faults.encoder_cut[i] {
                events.truncate(kept);
                (self.pulses[i], self.odometer[i], self.halves[i]) = (counted, odometer, halves);
            }
        }

        // Switches and floor sensors: a level the MCU does not have yet at
        // the start is reported at the start; a change during the span at
        // the instant its quantity crosses the threshold.
        let (s0, m0) = levels(&self.fit, &before);
        let (s1, m1) = levels(&self.fit, &after);
        let (s0, s1) = (self.faults.switches(s0), self.faults.switches(s1));
        for side in 0..2 {
            let bit = 1 << side;
            let mut level = self.switches & bit;
            for (tick, want) in [(now, s0 & bit), (crossing(now, before.bumper, after.bumper, self.fit.bumper_trigger), s1 & bit)] {
                if want != level {
                    level = want;
                    events.push(Event {
                        tick,
                        signal: Signal::Bumper { side, closed: want != 0 },
                    });
                }
            }
            self.switches = (self.switches & !bit) | level;
        }
        travel_events(&self.fit, now, &before, &after, self.reassert_travel.then_some(now), &mut events);
        self.reassert_travel = false;
        for (sensor, (.., threshold)) in self.fit.floor.iter().enumerate() {
            let bit = 1 << sensor;
            let mut level = self.missing & bit;
            let mid = crossing(now, before.floor[sensor], after.floor[sensor], *threshold);
            for (tick, want) in [(now, m0 & bit), (mid, m1 & bit)] {
                if want != level {
                    level = want;
                    events.push(Event {
                        tick,
                        signal: Signal::Floor { sensor, missing: want != 0 },
                    });
                }
            }
            self.missing = (self.missing & !bit) | level;
        }

        // The wall-follow code is sampled once per step, at its start: the
        // robot as the MCU thread knows it at `now`, nothing from the span
        // that is still to be integrated. A code the MCU does not have yet
        // is reported at the start.
        if let Some(w) = &self.fit.wall {
            let code = wall_code(&w.response, before.wall);
            if self.wall != Some(code) {
                self.wall = Some(code);
                events.push(Event {
                    tick: now,
                    signal: Signal::Wall { code },
                });
            }
        }
        let path = Path { start: now, from, to: self.body() };
        if let Some(signal) = dock {
            events.push(Event { tick: now, signal });
            self.dock_pulses(path, now, &mut events);
        }
        events.sort_by_key(|e| e.tick);

        let s = self.dynamics.state();
        self.span = Some(Span {
            path,
            duty,
            wheels: std::array::from_fn(|i| s.wheels[i].speed * self.fit.wheel[i]),
            velocity: self.dynamics.point(self.imu_point()).1,
            spin: s.angular_velocity,
            events: events.clone(),
            reading: before,
            touch: self.touch,
            pulses,
            inputs,
            wall,
        });
        self.reading = after;
        self.touch = self.touch();
        self.clock = now;
        (events, winding_a)
    }

    /// The IMU position in the model frame.
    fn imu_point(&self) -> [f64; 3] {
        std::array::from_fn(|i| self.fit.imu[i] + self.fit.axle[i])
    }

    /// Advance the scanner through `now` along the current span.
    fn flush(&mut self, now: u64) {
        let path = self.path();
        if let Some(scan) = &mut self.lidar {
            scan.advance(now, |t| path.at(t).placement());
        }
        self.clock = self.clock.max(now);
    }

    /// One IMU sample from the current span: the IMU point's acceleration
    /// as the change of its velocity since the previous sample's span,
    /// gravity through roll and pitch, and the body's angular velocity.
    fn imu(&mut self) -> ([f64; 3], [f64; 3]) {
        let (start, velocity, spin, mid, activity) = match &self.span {
            Some(s) => (
                s.path.start,
                s.velocity,
                s.spin,
                s.path.at(s.path.start + SPAN / 2),
                imu::Activity::of_drive(s.duty, s.wheels),
            ),
            None => {
                let s = self.dynamics.state();
                (
                    self.clock,
                    self.dynamics.point(self.imu_point()).1,
                    s.angular_velocity,
                    self.body(),
                    imu::Activity::default(),
                )
            }
        };
        let attitude = [mid.roll, mid.pitch, mid.pose[2]];
        let now = mid.rotation();
        let kinematic = match self.imu {
            // Two samples in the same span see the same motion.
            Some((last, _, _, accel)) if last == start => accel,
            Some((last, before, previous, _)) if last < start => {
                let dt = (start - last) as f64 / 72e6;
                let accel = std::array::from_fn(|i| (velocity[i] - before[i]) / dt);
                // Rotated with the attitude halfway between the samples.
                let mean: [f64; 3] = std::array::from_fn(|i| (attitude[i] + previous[i]) / 2.0);
                unapply(&rotation(mean[0], mean[1], mean[2]), accel)
            }
            _ => [0.0; 3],
        };
        self.imu = Some((start, velocity, attitude, kinematic));
        let up = unapply(&now, [0.0, 0.0, imu::GRAVITY]);
        let accel = std::array::from_fn(|i| kinematic[i] + up[i]);
        let gyro = unapply(&now, spin);
        // Noise and vibration are a function of the sample's tick.
        let (mut accel, mut gyro) = self.noise.apply(start, activity, accel, gyro);
        if let Some((gyro_rms, accel_rms, seed)) = self.faults.imu_noise {
            (accel, gyro) = imu::Noise::white(gyro_rms, accel_rms, seed ^ self.seed_mix).apply(start, activity, accel, gyro);
        }
        for i in 0..3 {
            gyro[i] += self.faults.imu_bias[0][i];
            accel[i] += self.faults.imu_bias[1][i];
        }
        (accel, gyro)
    }

    /// Put the axle at a scene-independent world pose, chassis at `z`.
    fn set_down(&mut self, [x, y, yaw]: [f64; 3], z: f64) {
        let [fx, fy] = self.frame_of([x, y, yaw]);
        self.dynamics.hold(fx, fy, yaw, z);
    }

    /// Where the model frame is when the axle is at a world pose.
    fn frame_of(&self, [x, y, yaw]: [f64; 3]) -> [f64; 2] {
        let (s, c) = yaw.sin_cos();
        let [ax, ay, _] = self.fit.axle;
        [x - c * ax + s * ay, y - s * ax - c * ay]
    }

    fn disturb(&mut self, d: crate::disturb::Disturbance) {
        use crate::disturb::Disturbance::*;
        match d {
            WheelStall { side, on } => self.dynamics.block_wheel(side, on),
            WheelFree { side, on } => self.dynamics.open_wheel(side, on),
            EncoderCut { side, on } => self.faults.encoder_cut[side] = on,
            Bumper { side, stuck } => self.faults.bumper[side] = stuck,
            Cliff { index, sight } => self.faults.cliff[index] = sight,
            Wall(sight) => self.faults.wall = sight,
            DockIr { receiver, on } => self.faults.dock_ir_dark[receiver] = on,
            Lidar { dark } => {
                if let Some(scan) = &mut self.lidar {
                    scan.dark = dark;
                }
            }
            ImuBias { gyro, accel } => self.faults.imu_bias = [gyro, accel],
            ImuNoise { gyro_rms, accel_rms, seed } => {
                self.faults.imu_noise = (gyro_rms != 0. || accel_rms != 0.).then_some((gyro_rms, accel_rms, seed));
            }
            Lift(on) => match (on, self.faults.held) {
                (true, None) => {
                    let [x, y, yaw] = self.body().pose;
                    let z = self.dynamics.height();
                    self.faults.held = Some((z, [x, y, yaw]));
                    let [fx, fy] = self.frame_of([x, y, yaw]);
                    self.dynamics.hand(Some([fx, fy, yaw, z + LIFT_HEIGHT]));
                }
                (false, Some((z, pose))) => {
                    self.faults.held = None;
                    self.dynamics.hand(None);
                    self.set_down(pose, z);
                }
                _ => {}
            },
            Place(at) => {
                let pose = self.lidar.as_ref().map_or(at, |scan| scan.to_world(at));
                let z = self.faults.held.take().map_or_else(|| self.dynamics.height(), |held| held.0);
                self.dynamics.hand(None);
                self.set_down(pose, z);
            }
            Push(force) => {
                // The force is named in the scene; the world is turned by its start.
                let turn = self.lidar.as_ref().map_or(0., |scan| scan.to_scene([0.; 3])[2]);
                let (s, c) = turn.sin_cos();
                self.dynamics.push([c * force[0] + s * force[1], -s * force[0] + c * force[1]]);
            }
            // Switches the board owns; see the board models.
            Bin { .. } | Cap { .. } => {}
            // Only a software-in-the-loop session has the link.
            Link { .. } | Halt { .. } => {}
        }
    }

    /// Build the static world from the floor plan and the stair edge: the
    /// infinite floor without a plan. A scene with a mesh takes the mesh's
    /// floor and obstacles instead of the grid's, the stair edge with them;
    /// a relief changes the floor's height under the wheels, and floor
    /// regions of a mesh their friction (see `ground`).
    fn build_scene(&mut self) {
        self.build_static_scene();
        if let Some(scan) = &self.lidar {
            self.dynamics.set_soft(&scan.furnishings, scan.world_in_map().inverse());
            if !scan.furnishings.is_empty() {
                self.update_skins(None);
            }
        } else if !self.dynamics.furnishings.is_empty() {
            self.dynamics.set_soft(&[], rapier3d_f64::prelude::Pose::IDENTITY);
        }
        // A bench can change scene while paused, with no following step.
        if let Some(v) = &self.viewer {
            let (run, epoch) = self.truth.identity();
            let skins = self.lidar.as_ref().map_or(&[][..], |scan| scan.skins.as_slice());
            v.skins.publish(run, epoch, skins);
        }
    }

    fn update_skins(&mut self, start: Option<u64>) {
        if let Some(scan) = &mut self.lidar {
            let to_map = scan.world_in_map();
            scan.begin_skin_span(start);
            for body in &self.dynamics.furnishings {
                let mut skin = body.skin.clone();
                skin.pose = to_map * skin.pose;
                scan.skins.push(skin);
            }
        }
    }

    fn build_static_scene(&mut self) {
        self.build_scene_layers();
        if let Some(dock) = self.lidar.as_ref().and_then(|scan| scan.dock.as_ref()) {
            self.dynamics.add_dock(dock, WALL_FRICTION);
        }
    }

    fn build_scene_layers(&mut self) {
        let relief = self.lidar.as_ref().and_then(|scan| scan.relief());
        self.dynamics.set_surface(relief.clone());
        self.mesh = None;
        let Some(scan) = &self.lidar else {
            self.dynamics.set_floor(None);
            self.dynamics.set_obstacles(&[]);
            self.walls.clear();
            return;
        };
        if let Some((mesh, map_to_world)) = scan.mesh_frame() {
            self.walls.clear();
            self.dynamics.install_mesh(&mesh, map_to_world, WALL_FRICTION);
            // The floor layer has the first named surface's friction; the
            // triangles of floor regions have their own surface's for the
            // rolling parts. Without regions nothing is set.
            self.dynamics.set_floor_regions(&scan.region_friction());
            self.mesh = Some((mesh, map_to_world.inverse()));
            return;
        }
        let (width, height, cell, grid, start) = scan.plan();
        let options = scene::Options::default();
        // A degenerate edge cuts no floor, as contact::unsupported has it.
        let edge = self.edge.filter(|e| scene::open_floor(*e, options).is_ok());
        let plan = scene::build(width, height, cell, grid, edge, options)
            .expect("Lidar::new checked the floor plan")
            .to_world(start);
        let friction = |kind: scene::Kind| match kind {
            scene::Kind::Wall | scene::Kind::Unknown => WALL_FRICTION,
            // Every zone is the first named surface until zones get their
            // own.
            scene::Kind::Floor { .. } | scene::Kind::Pit => self.fit.floor_friction,
        };
        let block = |slab: &scene::Slab| dynamics::Block {
            center: slab.center,
            half: slab.half,
            yaw: slab.yaw,
            friction: friction(slab.kind),
        };
        let mut obstacles: Vec<_> = plan
            .slabs
            .iter()
            .filter(|s| matches!(s.kind, scene::Kind::Wall | scene::Kind::Unknown))
            .map(block)
            .collect();
        if let Some(surface) = &relief {
            obstacles.extend_from_slice(&surface.fixtures);
        }
        self.dynamics.set_obstacles(&obstacles);
        if let Some(surface) = &relief {
            for &(block, run, high_right) in &surface.thresholds {
                self.dynamics.add_threshold(block, run, high_right);
            }
        }
        self.walls = obstacles;
        let floors: Vec<_> = plan
            .slabs
            .iter()
            .filter(|s| matches!(s.kind, scene::Kind::Floor { .. } | scene::Kind::Pit))
            .collect();
        let uniform = floors.windows(2).all(|w| friction(w[0].kind) == friction(w[1].kind));
        match edge {
            // One plane under everything, the same collider as before.
            None if uniform => self.dynamics.set_floor(None),
            Some(edge) if uniform => {
                let open = scene::Scene {
                    slabs: scene::open_floor(edge, options).expect("checked above"),
                }
                .to_world(start);
                let blocks: Vec<_> = open.slabs.iter().map(block).collect();
                self.dynamics.set_floor(Some(&blocks));
            }
            // Zones of different friction need their own boxes, seams and
            // all.
            _ => {
                let blocks: Vec<_> = floors.into_iter().map(block).collect();
                self.dynamics.set_floor(Some(&blocks));
            }
        }
    }

    /// Input levels before `tick`: those before the span and its events
    /// before `tick`.
    fn inputs_at(&self, tick: u64) -> ([u64; 2], u8, u8, Touch) {
        let Some(span) = &self.span else {
            return (self.pulses, self.switches, self.missing, self.touch);
        };
        let mut touch = span.touch;
        if tick >= span.path.start + SPAN {
            touch.contact = self.touch.contact;
        }
        let (mut pulses, (mut switches, mut missing)) = (span.pulses, span.inputs);
        for e in span.events.iter().take_while(|e| e.tick < tick) {
            match e.signal {
                Signal::Encoder { wheel, high } => pulses[wheel] += u64::from(high),
                Signal::Bumper { side, closed } => {
                    switches = (switches & !(1 << side)) | (u8::from(closed) << side)
                }
                Signal::Floor { sensor, missing: m } => {
                    missing = (missing & !(1 << sensor)) | (u8::from(m) << sensor)
                }
                Signal::Drop { side, lifted } => touch.wheel_drop[side] = lifted,
                Signal::Cap { pressed } => touch.lds_cap = Some(pressed),
                Signal::Bin { .. } | Signal::Wall { .. } | Signal::Dock { .. } | Signal::DockIr { .. } => {}
            }
        }
        (pulses, switches, missing, touch)
    }

    /// The wall-follow code before `tick`, as [`Self::inputs_at`] has the
    /// other levels.
    fn wall_at(&self, tick: u64) -> Option<u16> {
        let Some(span) = &self.span else { return self.wall };
        span.events
            .iter()
            .take_while(|e| e.tick < tick)
            .fold(span.wall, |code, e| match e.signal {
                Signal::Wall { code } => Some(code),
                _ => code,
            })
    }

    fn snapshot(&self) -> Snapshot {
        self.view(true)
    }

    /// The state at the latest instant named; `describe` renders the LiDAR
    /// JSON, which is most of the cost.
    fn view(&self, describe: bool) -> Snapshot {
        let tick = self.clock;
        let body = self.path().at(tick);
        let (pulses, bumper, cliff, touch) = self.inputs_at(tick);
        // Shell displacement at this instant, seen by the switches on the
        // side of the contact.
        let b1 = self.reading.bumper;
        let b0 = self.span.as_ref().map_or(b1, |sp| sp.reading.bumper);
        let f = self.span.as_ref().map_or(1.0, |sp| {
            (tick.saturating_sub(sp.path.start) as f64 / SPAN as f64).min(1.0)
        });
        let shell = (b0 + f * (b1 - b0)).max(0.0) * 1000.0;
        let compression = match self.reading.side {
            Some(y) => [
                if y >= -CENTRE_BAND { shell } else { 0.0 },
                if y <= CENTRE_BAND { shell } else { 0.0 },
            ],
            None => [0.0; 2],
        };
        let mut lidar_json = String::new();
        if let Some(scan) = self.lidar.as_ref().filter(|_| describe) {
            scan.describe(&mut lidar_json);
        }
        Snapshot {
            pose: body.pose,
            z: body.z,
            roll: body.roll,
            pitch: body.pitch,
            duty: self.span.as_ref().map_or([0.0; 2], |sp| sp.duty),
            wheels: self.span.as_ref().map_or([0.0; 2], |sp| sp.wheels),
            pulses,
            contact: touch.contact,
            bumper,
            cliff,
            compression,
            returns: std::array::from_fn(|i| cliff & (1 << i) == 0 && self.illuminated),
            wheel_drop: touch.wheel_drop,
            lds_cap: touch.lds_cap,
            pending: self
                .span
                .as_ref()
                .map(|sp| sp.events.iter().filter(|e| e.tick >= tick).copied().collect())
                .unwrap_or_default(),
            lidar_json,
        }
    }

    /// Report at `now` every switch and floor sensor whose level, once the
    /// MCU has applied the events up to `now`, differs from what the
    /// sensors read at the end of the integrated time: after the scene
    /// changed or the board restarted.
    fn contact_update(&mut self, now: u64) -> Vec<Event> {
        self.reading = self.read();
        self.touch = self.touch();
        let (want_switches, want_missing) = levels(&self.fit, &self.reading);
        let (_, switches, missing, _) = self.inputs_at(now + 1);
        let later = |matches: &dyn Fn(&Signal) -> bool| {
            self.span
                .as_ref()
                .is_some_and(|sp| sp.events.iter().any(|e| e.tick > now && matches(&e.signal)))
        };
        let mut events = Vec::new();
        for side in 0..2 {
            let (bit, want) = (1 << side, want_switches & (1 << side));
            if switches & bit != want {
                events.push(Event {
                    tick: now,
                    signal: Signal::Bumper { side, closed: want != 0 },
                });
            }
            if !later(&|s| matches!(s, Signal::Bumper { side: k, .. } if *k == side)) {
                self.switches = (self.switches & !bit) | want;
            }
        }
        if self.reassert_travel {
            let (start, before) = self.span.as_ref()
                .map_or((now, &self.reading), |sp| (sp.path.start, &sp.reading));
            travel_events(&self.fit, start, before, &self.reading, Some(now), &mut events);
            self.reassert_travel = false;
        }
        for sensor in 0..self.fit.floor.len() {
            let (bit, want) = (1 << sensor, want_missing & (1 << sensor));
            if missing & bit != want {
                events.push(Event {
                    tick: now,
                    signal: Signal::Floor { sensor, missing: want != 0 },
                });
            }
            if !later(&|s| matches!(s, Signal::Floor { sensor: k, .. } if *k == sensor)) {
                self.missing = (self.missing & !bit) | want;
            }
        }
        if let Some(w) = &self.fit.wall {
            let want = wall_code(&w.response, self.reading.wall);
            if self.wall_at(now + 1) != Some(want) {
                events.push(Event {
                    tick: now,
                    signal: Signal::Wall { code: want },
                });
            }
            if !later(&|s| matches!(s, Signal::Wall { .. })) {
                self.wall = Some(want);
            }
        }
        if let Some(signal) = self.dock_input(now, &self.path().at(now)) {
            events.push(Event { tick: now, signal });
            if let Some(span) = &self.span {
                self.dock_pulses(span.path, now, &mut events);
            }
        }
        events.sort_by_key(|e| e.tick);
        // Discard any queued optical samples from a replaced scene.
        if let Some(span) = &mut self.span {
            span.events.retain(|e| e.tick < now || !matches!(e.signal, Signal::Dock { .. } | Signal::DockIr { .. }));
            span.events.extend(&events);
            span.events.sort_by_key(|e| e.tick);
        }
        self.clock = self.clock.max(now);
        events
    }

    /// One control tick, as [`Request::Tick`] has it.
    fn tick(&mut self, now: u64, duty: [f64; 2], illuminated: bool, imu: bool) -> TickReply {
        // The boundary rule of `Step`: the first call starts the grid; after
        // that one falls where the current span ends, and `step` asserts it
        // is exactly there when the caller is at or past it.
        let boundary = self.span.as_ref().map_or(true, |s| now >= s.path.start + SPAN);
        let mut brush_contact = [0.; 2];
        let supply_v = self.supply_v;
        let (events, winding_a) = if boundary {
            self.illuminated = illuminated;
            if supply_v.is_some() {
                brush_contact = self.cleaning.as_ref().map_or([0.; 2], |c| self.brush_contact(c));
            }
            self.integrate(now, duty, supply_v)
        } else {
            (Vec::new(), None)
        };
        self.flush(now);
        let (scene_pose, rays) = match &mut self.lidar {
            Some(scan) => {
                let (pose, rays) = scan.take_delta();
                (Some(pose), rays)
            }
            None => (None, Vec::new()),
        };
        let imu = imu.then(|| {
            let (accel, gyro) = self.imu();
            (imu::bosch_raw(accel, gyro), accel, gyro)
        });
        let snap = self.view(false);
        // Native SIL consumes Tick at 1 ms with an IMU sample. At a 2.5 ms
        // boundary inside a control tick, wait for that tick's actual inputs.
        // This path has no GPIO/ADC pins and no wall field in Sensors.
        let mut captured = None;
        if let (Some(v), Some(((gyro, accel), _, _))) = (&mut self.viewer, imu) {
            if let (Some(slot), Some(mut row)) = (v.inspector, v.boundary.take()) {
                row.ticks = now;
                row.pose = scene_pose.unwrap_or(snap.pose);
                row.flags |= robot_live::SIL | robot_live::IMU_VALID;
                row.duty = duty;
                row.rim = snap.wheels;
                row.pulses = snap.pulses;
                row.bumper = snap.bumper.into();
                row.cliff = snap.cliff.into();
                row.raw_gyro = gyro;
                row.raw_accel = accel;
                row.imu_hz = 1000;
                slot.publish(row);
                captured = v.captured.take();
                if let Some(snapshot) = &mut captured { snapshot.live = row; }
            }
        }
        // Kept only for a session whose libraries asked for the board.
        if supply_v.is_some() {
            self.board_step.winding_a = winding_a.or(self.board_step.winding_a);
            self.board_step.brush_contact = brush_contact;
            self.board_step.events.extend_from_slice(&events);
        }
        #[cfg(not(test))]
        drop(events);
        let mut wheels = snap.wheels;
        for (speed, cut) in wheels.iter_mut().zip(self.faults.encoder_cut) {
            if cut {
                *speed = 0.0;
            }
        }
        TickReply {
            captured,
            #[cfg(test)]
            stimuli: Stimuli { events },
            imu,
            pose: snap.pose,
            z: snap.z,
            roll: snap.roll,
            pitch: snap.pitch,
            scene_pose,
            wheels,
            pulses: snap.pulses,
            contact: snap.contact,
            bumper: snap.bumper,
            cliff: snap.cliff,
            compression: snap.compression,
            rays,
        }
    }

    /// Two floor halves form a 40 mm slot under the selected tyre.
    /// With both sides removed only the 140 mm central support remains,
    /// leaving the side cliff rays clear of the support. No sensor overrides.
    #[cfg(test)]
    fn lift(&mut self, lifted: [bool; 2]) {
        let [x, y, yaw] = self.body().pose;
        let (sin, cos) = yaw.sin_cos();
        let floor = |offset: f64, half| dynamics::Block {
            center: [x - offset * sin, y + offset * cos, -0.5],
            half: [5., half, 0.5],
            yaw,
            friction: self.fit.floor_friction,
        };
        match lifted {
            [false, false] => self.dynamics.set_floor(None),
            [true, true] => self.dynamics.set_floor(Some(&[floor(0., 0.070)])),
            _ => {
                let centre = if lifted[0] { 0.1195 } else { -0.1195 };
                self.dynamics.set_floor(Some(&[
                    floor(centre - 2.52, 2.5),
                    floor(centre + 2.52, 2.5),
                ]));
            }
        }
    }

    fn handle(&mut self, req: Request) -> Reply {
        match req {
            Request::Reseed(seed) => {
                self.seed_mix = seed.wrapping_mul(0x9e37_79b9_7f4a_7c15);
                self.noise = self.noise.reseeded(self.seed_mix);
                Reply::Ok
            }
            Request::Disturb(d) => {
                self.disturb(d);
                Reply::Ok
            }
            Request::Record => {
                if let Some(v) = &mut self.viewer { v.recording = true; }
                Reply::Ok
            }
            #[cfg(test)]
            Request::NoTraction => {
                self.dynamics.set_floor(Some(&[dynamics::Block {
                    center: [0., 0., -0.5], half: [5., 5., 0.5],
                    yaw: 0., friction: 0.,
                }]));
                Reply::Ok
            }
            #[cfg(test)]
            Request::BlockWheel { side, blocked } => {
                self.dynamics.block_wheel(side, blocked);
                Reply::Ok
            }
            Request::Step { now, duty, illuminated, supply_v } => {
                self.illuminated = illuminated;
                let brush_contact = self.cleaning.as_ref()
                    .map_or([0.; 2], |c| self.brush_contact(c));
                let (events, winding_a) = self.integrate(now, duty, supply_v);
                Reply::Step(StepReply {
                    brush_contact,
                    captured: self.viewer.as_mut().and_then(|v| v.captured.take()),
                    events,
                    winding_a,
                    live: self.viewer.as_mut().and_then(|v| v.boundary.take()),
                })
            }
            Request::Pose => Reply::Pose(self.body().pose),
            Request::Imu => {
                let (accel, gyro) = self.imu();
                let raw = imu::bosch_raw(accel, gyro);
                Reply::Imu { raw, accel, gyro }
            }
            Request::Tick {
                now,
                duty,
                illuminated,
                imu,
            } => Reply::Tick(Box::new(self.tick(now, duty, illuminated, imu))),
            Request::TakeBoard => {
                let mut step = std::mem::take(&mut self.board_step);
                step.wheel_drop = self.touch.wheel_drop;
                step.wall = self.wall;
                Reply::Board(Box::new(step))
            }
            Request::Supply(volts) => {
                self.supply_v = volts;
                Reply::Ok
            }
            Request::LoadLidar(scan) => {
                let mut scan = *scan;
                scan.place(self.path().at(self.clock).placement());
                if let Some(v) = &mut self.viewer {
                    v.sweep_start = 0;
                }
                self.lidar = Some(scan);
                self.build_scene();
                Reply::Ok
            }
            #[cfg(test)]
            Request::Lift(lifted) => {
                self.lift(lifted);
                Reply::Ok
            }
            #[cfg(test)]
            Request::PressCap(pressed) => {
                self.dynamics.press_cap(pressed);
                Reply::Ok
            }
            Request::SetEdge(e) => {
                self.edge = e;
                if self.lidar.is_some() {
                    self.build_static_scene();
                }
                Reply::Ok
            }
            Request::LidarFlush(tick) => {
                self.flush(tick);
                Reply::Ok
            }
            Request::LidarFlushSnapshot(tick) => {
                self.flush(tick);
                Reply::Snapshot(self.snapshot())
            }
            Request::Observe(tick) => {
                self.flush(tick);
                let (pose, rays) = match &mut self.lidar {
                    Some(scan) => {
                        let (pose, rays) = scan.take_delta();
                        (Some(pose), rays)
                    }
                    None => (None, Vec::new()),
                };
                let body = self.path().at(tick);
                Reply::Observation {
                    pose,
                    z_roll_pitch: pose.map(|_| [body.z, body.roll, body.pitch]),
                    rays,
                }
            }
            Request::LidarClearDelta => {
                if let Some(scan) = &mut self.lidar {
                    scan.clear_delta();
                }
                Reply::Ok
            }
            Request::SetTable { at, table } => {
                if self.lidar.is_some() {
                    self.flush(at);
                    if let Some(scan) = &mut self.lidar {
                        scan.set_table(table);
                        if table.rpm <= 0.0 {
                            if let Some(v) = &mut self.viewer {
                                v.sweep_start = scan.sample_count();
                            }
                        }
                    }
                }
                Reply::Ok
            }
            Request::ContactUpdate(now) => Reply::ContactUpdate(self.contact_update(now)),
            Request::Snapshot => Reply::Snapshot(self.snapshot()),
            Request::Reset { keep, edge } => {
                if keep {
                    // The restarted board's inputs are at rest; the next
                    // ContactUpdate or step reports the levels again.
                    if let Some(span) = &mut self.span {
                        span.events.clear();
                        span.inputs = (0, 0);
                        span.touch.wheel_drop = [false; 2];
                        span.touch.lds_cap = self.fit.lds_cap.map(|_| false);
                        span.wall = None;
                    }
                    self.reassert_travel = true;
                    self.switches = 0;
                    self.missing = 0;
                    self.wall = None;
                } else {
                    let lidar = self.lidar.take();
                    let truth = self.truth.restarted();
                    let mut viewer = self.viewer.take();
                    if let Some(v) = &mut viewer {
                        v.velocity = None;
                        v.boundary = None;
                        v.captured = None;
                        v.sweep_start = lidar.as_ref().map_or(0, |scan| scan.sample_count());
                    }
                    *self = Self::new();
                    self.viewer = viewer;
                    self.lidar = lidar;
                    self.truth = truth;
                }
                self.edge = edge;
                if keep {
                    self.build_static_scene();
                } else {
                    self.build_scene();
                }
                Reply::Ok
            }
            Request::Shutdown => Reply::Ok,
        }
    }
}

// ── public handle (lives on the MCU thread) ─────────────────────────

pub struct PhysicsHandle {
    tx: mpsc::SyncSender<Request>,
    rx: mpsc::Receiver<Reply>,
    join: Option<JoinHandle<()>>,
}

impl PhysicsHandle {
    #[cfg(test)]
    pub fn new() -> Self {
        Self::with_source(false)
    }

    pub(crate) fn with_source(bench: bool) -> Self {
        Self::with_robot(std::sync::Arc::new(robot::active().clone()), bench)
    }

    pub(crate) fn with_robot(robot: std::sync::Arc<robot::Robot>, bench: bool) -> Self {
        let (req_tx, req_rx) = mpsc::sync_channel::<Request>(0);
        let (rep_tx, rep_rx) = mpsc::sync_channel::<Reply>(0);

        let join = thread::Builder::new()
            .name("s50-physics".into())
            .spawn(move || {
                let mut worker = Worker::with_model(&robot.model);
                worker.cleaning = robot.motor_feedback.as_ref().and_then(|m| m.cleaning);
                worker.truth = truth::Writer::begin();
                let ring = if bench { &history::BENCH_HISTORY } else { &history::ROBOT_HISTORY };
                worker.viewer = Some(Viewer::new(
                    ring, crate::soft_view::slot(bench), worker.truth.identity().0,
                    (!bench).then_some(&robot_live::ROBOT),
                ));
                loop {
                    let Ok(req) = req_rx.recv() else { break };
                    let shutdown = matches!(req, Request::Shutdown);
                    let _ = rep_tx.send(worker.handle(req));
                    if shutdown {
                        break;
                    }
                }
            })
            .expect("failed to spawn s50-physics thread");

        Self {
            tx: req_tx,
            rx: rep_rx,
            join: Some(join),
        }
    }

    /// Send a request and block until the worker replies.
    pub fn send(&self, req: Request) -> Reply {
        self.tx.send(req).expect("s50-physics worker gone");
        self.rx.recv().expect("s50-physics worker gone")
    }

    /// Deterministic shutdown: waits for the worker to exit.
    pub fn shutdown(&mut self) {
        if self.join.is_some() {
            let _ = self.tx.send(Request::Shutdown);
            let _ = self.rx.recv();
            if let Some(h) = self.join.take() {
                let _ = h.join();
            }
        }
    }
}

impl Drop for PhysicsHandle {
    fn drop(&mut self) {
        self.shutdown();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    const DEG: f64 = PI / 180.0;

    #[test]
    fn cleaning_load_tracks_floor_below_each_sweep() {
        let mut w = Worker::new();
        let model = robot::active().motor_feedback.as_ref().unwrap().cleaning.unwrap();
        let flat = w.brush_contact(&model);
        assert!(flat.iter().all(|n| (0.5..1.5).contains(n)), "{flat:?}");
        w.dynamics.set_floor(Some(&[]));
        assert_eq!(w.brush_contact(&model), [0.; 2]);
        w.dynamics.set_floor(None);
        assert_eq!(w.brush_contact(&model), flat);
    }

    /// A walled room of `w` × `h` cells of 5 cm.
    fn room(w: usize, h: usize) -> String {
        (0..h)
            .flat_map(|j| (0..w).map(move |i| (i, j)))
            .map(|(i, j)| if i == 0 || j == 0 || i == w - 1 || j == h - 1 { '#' } else { '.' })
            .collect()
    }

    /// A worker in a 4 m square room, the robot at `at` in map coordinates.
    fn in_room(at: [f64; 3]) -> Worker {
        let mut w = Worker::new();
        let scan = lidar::Lidar::new(80, 80, 0.05, &room(80, 80), at, 0, [0.0; 3])
            .unwrap()
            .with_sensor(robot::active().scanner());
        w.handle(Request::LoadLidar(Box::new(scan)));
        w
    }

    fn steps(w: &mut Worker, now: &mut u64, spans: usize, duty: [f64; 2]) -> Vec<Event> {
        let mut events = Vec::new();
        for _ in 0..spans {
            let span = w.step(*now, duty);
            assert!(
                span.iter().all(|e| e.tick >= *now && e.tick < *now + SPAN),
                "{span:?} outside the span at {now}"
            );
            assert!(span.windows(2).all(|p| p[0].tick <= p[1].tick));
            events.extend(span);
            *now += SPAN;
        }
        events
    }

    fn channel(events: &[Event], pick: impl Fn(&Signal) -> Option<bool>) -> Vec<(u64, bool)> {
        events.iter().filter_map(|e| pick(&e.signal).map(|v| (e.tick, v))).collect()
    }

    #[test]
    fn no_soft_file_builds_the_same_ordered_grid_world() {
        // Compare with the static builder directly, bypassing the optional
        // furniture path. Both workers start from a freshly settled robot.
        let scan = || lidar::Lidar::new(80, 80, 0.05, &room(80, 80), [1., 2., 0.4], 0, [0.; 3]).unwrap();
        let mut before = Worker::new();
        before.lidar = Some(scan());
        before.build_static_scene();
        let mut loaded = Worker::new();
        loaded.handle(Request::LoadLidar(Box::new(scan())));
        loaded.dynamics.assert_same_grid_world(&before.dynamics);
        assert_eq!(loaded.walls, before.walls);
        assert!(loaded.lidar.as_ref().unwrap().skins.is_empty());
    }

    fn sack_room() -> lidar::Lidar {
        lidar::Lidar::new(80, 80, 0.05, &room(80, 80), [2., 1., FRAC_PI_2], 0, [0.; 3]).unwrap()
    }

    fn room_with_sack() -> lidar::Lidar {
        let mut scan = sack_room();
        scan.furnishings = crate::soft::parse(r#"<soft><sack center="2 1.8 0.25" size="1 1 0.64" /></soft>"#).unwrap();
        scan
    }

    #[test]
    fn dock_front_stops_the_laser_and_bumper_in_grid_and_mesh_scenes() {
        for mesh in [false, true] {
            // The robot and dock point along opposite map Y directions.
            let mut scan = sack_room().with_ground(&crate::dock::fixture([2., 1.45, -FRAC_PI_2])).unwrap();
            if mesh {
                scan = with_mesh(scan, &crate::mesh_scene::tests::square(4., 0.), &[], &[]);
            }
            assert!(scan.can_place([0.218, 0., 0.], 0.1765));
            assert!(!scan.can_place([0.25, 0., 0.], 0.1765));
            let mut w = Worker::new();
            w.handle(Request::LoadLidar(Box::new(scan)));
            let scan = w.lidar.as_ref().unwrap();
            let face = scan.ahead().end[1];
            assert!((face - 1.398).abs() < 1e-8, "wrong dock face {face}");
            // The spring plate top is a traversable surface for the caster.
            let down = w.dynamics.floor_ray([0.354, 0., 0.05], [0., 0., -1.], 0.1).unwrap();
            assert!((down - 0.049).abs() < 1e-8, "plate at {}", 0.05 - down);
            let events = steps(&mut w, &mut 0, 1200, [0.4; 2]);
            let samples: Vec<_> = events.iter().filter_map(|e| match e.signal {
                Signal::Dock { seated, .. } => Some((e.tick, seated)),
                _ => None,
            }).collect();
            assert_eq!(samples.first(), Some(&(0, false)));
            assert_eq!(samples.len(), 1200);
            assert!(samples.iter().enumerate().all(|(i, s)| s.0 == SPAN * i as u64));
            assert!(samples.iter().any(|s| s.1), "failed to seat at {:?}", w.body());
            assert!(events.iter().any(|e| matches!(e.signal, Signal::Bumper { closed: true, .. })));
            assert!((0.21..0.24).contains(&w.body().pose[0]));
            w.handle(Request::LoadLidar(Box::new(sack_room())));
            assert!(w.lidar.as_ref().unwrap().ahead().end[1] > 3.9);
            assert!(w.dynamics.obstacle_distance([0.42, 0., 0.05]) > 0.5);
        }
    }

    #[test]
    fn beacon_visibility_uses_the_pose_at_the_transmitted_bit() {
        let scan = lidar::Lidar::new(60, 60, 0.05, &room(60, 60), [1.6, 1.5, PI], 0, [0.; 3])
            .unwrap()
            .with_ground(&crate::dock::fixture([1., 1.5, 0.]))
            .unwrap();
        let mut w = Worker::new();
        w.handle(Request::LoadLidar(Box::new(scan)));
        let path = Path {
            start: SPAN,
            from: Body::default(),
            to: Body {
                pose: [0., 0.14, 0.],
                ..Body::default()
            },
        };
        let masks_at = |t| match w.dock_input(t, &path.at(t)).unwrap() {
            Signal::Dock { masks, .. } => masks,
            _ => unreachable!(),
        };
        let edge = 4 * crate::MS;
        let masks = masks_at(edge);
        assert_ne!(masks, masks_at(SPAN));
        assert_ne!(masks, masks_at(2 * SPAN));
        let mut events = Vec::new();
        w.dock_pulses(path, SPAN, &mut events);
        assert_eq!(
            events,
            [Event {
                tick: edge,
                signal: Signal::DockIr { masks }
            }]
        );
        let emitted = steps(&mut w, &mut 0, 16, [0.; 2]);
        let inside: Vec<_> = emitted
            .iter()
            .filter_map(|e| matches!(e.signal, Signal::DockIr { .. }).then_some(e.tick))
            .collect();
        // 0 and 20 ms fall exactly on physics boundaries. No ninth bit.
        assert_eq!(inside, [4, 8, 12, 16, 24, 28].map(|ms| ms * crate::MS));
    }

    #[test]
    fn dock_contact_is_present_before_the_first_span_and_on_restart() {
        let scan = sack_room().with_ground(&crate::dock::fixture([2., 1.232, -FRAC_PI_2])).unwrap();
        let mut w = Worker::new();
        w.handle(Request::LoadLidar(Box::new(scan)));
        for keep in [None, Some(true), Some(false)] {
            if let Some(keep) = keep {
                w.handle(Request::Reset { keep, edge: None });
            }
            let events = w.contact_update(0);
            assert!(events.iter().any(|e| matches!(e.signal, Signal::Dock { seated: true, .. })));
        }
        let events = steps(&mut w, &mut 0, 400, [0.; 2]);
        assert_eq!(events.iter().filter(|e| matches!(e.signal, Signal::Dock { seated: true, .. })).count(), 400);
    }

    #[test]
    fn soft_world_switches_and_scanner_follow_the_same_body_across_resets() {
        let mut w = Worker::new();
        w.handle(Request::LoadLidar(Box::new(room_with_sack())));
        let ahead = |w: &Worker| w.lidar.as_ref().unwrap().ahead().end[1];
        let first = ahead(&w);
        assert!((1.33..1.43).contains(&first), "wrong initial surface {first}");
        let clear = |w: &Worker| w.lidar.as_ref().unwrap().ir_clear(w.clock, [0., 0., 0.25], [0.34, 0., 0.25]);
        assert!(!clear(&w));
        let mut now = 0;
        let events = steps(&mut w, &mut now, 850, [0.65; 2]);
        assert!(events
            .iter()
            .any(|e| matches!(e.signal, Signal::Bumper { closed: true, .. })));
        w.flush(now);
        let shifted = w.lidar.as_ref().unwrap().skins[0].pose.translation;
        assert!(shifted.y > 1.8 && ahead(&w) > first);
        assert!(clear(&w), "IR must use the current skin pose");
        w.handle(Request::Reset { keep: true, edge: None });
        assert_eq!(w.lidar.as_ref().unwrap().skins[0].pose.translation, shifted);
        w.handle(Request::Reset {
            keep: false,
            edge: None,
        });
        assert!((w.lidar.as_ref().unwrap().skins[0].pose.translation.y - 1.8).abs() < 1e-12);
        assert_eq!(w.dynamics.soft_stats(0).dent, 0.);
        w.handle(Request::LoadLidar(Box::new(sack_room())));
        assert!(w.dynamics.furnishings.is_empty() && ahead(&w) > 3.9);
    }

    #[test]
    fn the_true_state_is_published_at_every_step_and_changes_nothing() {
        let slot: &'static truth::Slot = Box::leak(Box::new(truth::Slot::new()));
        let newest: &'static std::sync::atomic::AtomicU32 = Box::leak(Box::new(Default::default()));
        let run = |publish: bool| {
            let mut w = in_room([1.0, 1.0, 0.0]);
            if publish {
                w.truth = truth::Writer::begin_in(slot, newest);
            }
            w.handle(Request::SetTable { at: 0, table: lidar::Table { driven: true, rpm: 300.0 } });
            let (mut now, mut seen, mut heads) = (0, Vec::new(), Vec::new());
            for _ in 0..80 {
                w.step(now, [0.3, 0.3]);
                if let Some(t) = slot.read().filter(|_| publish) {
                    // The optical plane is where the model puts the scanner.
                    assert!((t.scanner_z - 0.088).abs() < 0.01 && t.floor_z == 0.0, "{} {}", t.scanner_z, t.floor_z);
                    seen.push((t.sequence, t.ticks, t.pose, t.flags));
                    heads.push(t.head);
                }
                now += SPAN;
            }
            let Reply::Snapshot(snap) = w.handle(Request::LidarFlushSnapshot(now)) else { panic!() };
            (seen, heads, format!("{:?} {:?}", snap.pose, snap.lidar_json.len()))
        };
        let (seen, heads, with) = run(true);
        let (_, _, without) = run(false);
        assert_eq!(with, without, "publishing changed the simulation");
        assert_eq!(seen.len(), 80);
        for (i, (sequence, ticks, pose, flags)) in seen.iter().enumerate() {
            assert_eq!((*sequence, *ticks), (i as u64 + 1, i as u64 * SPAN));
            assert_eq!(flags & 3, 3, "scanner present and turning");
            if i > 0 {
                assert!(pose[0] >= seen[i - 1].2[0], "driving forward");
            }
        }
        assert!(seen[79].2[0] > seen[0].2[0] + 0.01 && seen[0].2[0] > 0.9, "scene coordinates: {:?}", seen[0].2);
        // 300 rpm: 1.8 degrees per millisecond, 4.5 degrees per step.
        let turned = |a: f64, b: f64| (b - a).rem_euclid(std::f64::consts::TAU);
        for pair in heads.windows(2) {
            let d = turned(pair[0], pair[1]);
            let d = d.min(std::f64::consts::TAU - d);
            assert!((d - 4.5_f64.to_radians()).abs() < 0.02, "head step {d}");
        }
    }

    fn start_viewer(w: &mut Worker, h: &'static history::History, bench: bool) {
        static SKINS: crate::soft_view::Slot = crate::soft_view::Slot::new();
        let slot = Box::leak(Box::new(truth::Slot::new()));
        let newest = Box::leak(Box::new(Default::default()));
        w.truth = truth::Writer::begin_in(slot, newest);
        let inspector = (!bench).then(|| &*Box::leak(Box::new(robot_live::Slot::new())));
        w.viewer = Some(Viewer::new(h, &SKINS, w.truth.identity().0, inspector));
    }

    #[test]
    fn robot_live_counts_measured_bearings_across_drain_stop_and_restart() {
        static H: history::History = history::History::new();
        let mut w = in_room([1., 1., 0.]);
        start_viewer(&mut w, &H, false);
        let mut rays = 0;
        for k in 0..=86 {
            let now = k * SPAN;
            if k == 81 || k == 83 {
                let rpm = if k == 81 { 0. } else { 300. };
                w.handle(Request::SetTable { at: now, table: lidar::Table { driven: rpm > 0., rpm } });
                w.handle(Request::LidarClearDelta);
                rays = 0;
            }
            let Reply::Step(step) = w.handle(Request::Step { supply_v: None, now, duty: [0.; 2], illuminated: false }) else { panic!() };
            let row = step.live.unwrap();
            let Reply::Observation { rays: delta, .. } = w.handle(Request::Observe(now)) else { panic!() };
            rays += delta.len() as u64;
            assert_eq!(row.rays, rays.min(360));
            assert_eq!(row.flags & truth::FLAG_SPINNING != 0, !(81..83).contains(&k));
            if k == 80 {
                assert_eq!(row.rays, 360);
            }
            if k == 84 {
                assert!((4..=5).contains(&row.rays));
            }
        }
    }

    #[test]
    fn robot_live_tracks_native_inputs_and_does_not_change_tick_replies() {
        static H: history::History = history::History::new();
        let mut quiet = in_room([1.0, 1.0, 0.3]);
        let mut viewed = in_room([1.0, 1.0, 0.3]);
        start_viewer(&mut viewed, &H, false);
        let slot = viewed.viewer.as_ref().unwrap().inspector.unwrap();
        assert_eq!(slot.read(), None);
        let mut sequence = 0;
        // The native controller requests samples every ms, with a separate
        // unsampled step at each intermediate half-ms physics boundary.
        for ms in 0..=50 {
            let end = ms * crate::MS;
            let duty = if ms == 0 { [0.; 2] } else { [-0.3, 0.45] };
            if ms % 5 == 3 {
                let at = end - crate::MS / 2;
                let before = slot.read();
                assert_eq!(
                    tick_state(&quiet.tick(at, duty, true, false)),
                    tick_state(&viewed.tick(at, duty, true, false)),
                );
                assert_eq!(slot.read(), before, "intermediate step leaked as an MCU sample");
            }
            let expected = quiet.tick(end, duty, true, true);
            let actual = viewed.tick(end, duty, true, true);
            assert_eq!(tick_state(&actual), tick_state(&expected));
            let row = slot.read().unwrap();
            if ms % 5 == 0 || ms % 5 == 3 {
                sequence += 1;
                assert_eq!(row.ticks, end);
                assert_eq!(row.pose, actual.scene_pose.unwrap());
                assert_eq!(row.pulses, actual.pulses);
                assert_eq!(row.rim, actual.wheels);
                assert_eq!(row.duty, duty);
                assert_eq!((row.bumper, row.cliff), (actual.bumper.into(), actual.cliff.into()));
                assert_eq!((row.raw_gyro, row.raw_accel), actual.imu.unwrap().0);
                assert_eq!(row.imu_hz, 1000);
                assert_eq!(row.flags, 0xf00 | robot_live::SIL | robot_live::IMU_VALID | truth::FLAG_HEAD | truth::FLAG_SPINNING);
                assert!((row.rpm - 300.).abs() < 1e-9);
            }
            assert_eq!((row.sequence, row.epoch), (sequence, 0));
        }
        viewed.handle(Request::Reset { keep: false, edge: None });
        viewed.tick(0, [0.; 2], true, true);
        let last = slot.read().unwrap();
        assert_eq!((last.sequence, last.epoch, last.ticks), (sequence + 1, 1, 0));

        // An independent desktop bench never supplies an inspector row.
        static BENCH: history::History = history::History::new();
        start_viewer(&mut quiet, &BENCH, true);
        let Reply::Step(step) = quiet.handle(Request::Step {
            supply_v: None,
            now: 21 * SPAN, duty: [0.; 2], illuminated: true,
        }) else { panic!() };
        assert_eq!(step.live, None);
        assert_eq!(slot.read(), Some(last));
    }

    #[test]
    fn hammering_the_soft_view_leaves_identical_worker_state_bytes() {
        use crate::soft_view::{Slot, STRIDE};
        use std::{io::Write, sync::atomic::AtomicU32};
        // Private slots keep other simultaneous suite workers from retiring
        // this writer. Both runs publish, only the second has a reader.
        static HISTORY: history::History = history::History::new();
        static TRUTH: truth::Slot = truth::Slot::new();
        static NEWEST: AtomicU32 = AtomicU32::new(0);
        static SKINS: Slot = Slot::new();
        let trial = |busy: bool| {
            thread::scope(|scope| {
                let mut w = Worker::new();
                w.truth = truth::Writer::begin_in(&TRUTH, &NEWEST);
                let (run, epoch) = w.truth.identity();
                static LIVE: robot_live::Slot = robot_live::Slot::new();
                w.viewer = Some(Viewer::new(&HISTORY, &SKINS, run, Some(&LIVE)));
                w.handle(Request::LoadLidar(Box::new(room_with_sack())));
                w.handle(Request::SetTable {
                    at: 0,
                    table: lidar::Table {
                        driven: true,
                        rpm: 300.0,
                    },
                });
                let faces = w.lidar.as_ref().unwrap().skins[0].faces.len();
                let (hold, done) = mpsc::channel::<()>();
                let reader = busy.then(|| {
                    let (ready, wait) = mpsc::sync_channel(0);
                    let reader = scope.spawn(move || {
                        let mut out = vec![0.; STRIDE * faces];
                        assert_eq!(SKINS.read(run, epoch, &mut out), faces as i32);
                        let initial = out.clone();
                        ready.send(()).unwrap();
                        let mut copies = 0;
                        while let Err(mpsc::TryRecvError::Empty) = done.try_recv() {
                            if SKINS.read(run, epoch, &mut out) == faces as i32 {
                                copies += 1;
                            }
                        }
                        assert_eq!(SKINS.read(run, epoch, &mut out), faces as i32);
                        assert!(out != initial, "the reader never received a changed skin");
                        copies
                    });
                    wait.recv().unwrap();
                    reader
                });
                let mut bytes = Vec::new();
                let mut pressed = false;
                for step in 0..600 {
                    let tick = w.tick(step * SPAN, [0.65; 2], true, true);
                    let s = w.dynamics.state();
                    let stats = w.dynamics.soft_stats(0);
                    pressed |= stats.bumper > 0. && stats.dent > 0.;
                    // Include every sensor reply and link reading, plus the raw
                    // pose, velocity and vertex bits, without struct padding.
                    writeln!(bytes, "{tick:?} {s:?} {stats:?}").unwrap();
                    w.dynamics.append_mechanical_state(&mut bytes);
                }
                drop(hold);
                if let Some(reader) = reader {
                    let copies = reader.join().unwrap();
                    assert!(copies > 0);
                    println!("soft view: {copies} concurrent copies, {} worker bytes", bytes.len());
                }
                assert!(pressed);
                bytes
            })
        };
        let quiet = trial(false);
        let busy = trial(true);
        assert_eq!(quiet.len(), busy.len());
        assert_eq!(
            quiet.iter().zip(&busy).position(|(a, b)| a != b),
            None,
            "first differing byte"
        );
    }

    #[test]
    fn physics_history_follows_the_actual_joints_and_springs_of_each_model() {
        for (index, id) in robot::builtin_model_ids().iter().enumerate() {
            let selected = robot::resolve_value(id).unwrap();
            let model = &selected.robot.model;
            let mut w = Worker::with_model(model);
            let code = crate::sil_contract::model_id(&model.name);
            // Separate static storage for each private worker in this test.
            static RINGS: [history::History; 4] = [const { history::History::new() }; 4];
            let h = &RINGS[index];
            start_viewer(&mut w, h, true);
            let mut previous = None;
            let mut moved = false;
            for k in 0..80 {
                let s = *w.dynamics.state();
                let roller = w.dynamics.roller_angle().unwrap();
                let turn = w.body().rotation();
                w.step(k * SPAN, [0.2, 0.6]);
                let result = h.read(1, k, 1, |_, t| {
                    // The model code is a stable identity, not a list position.
                    assert_eq!((t.abi, t.size, t.model), (1, 232, code));
                    assert_eq!((t.sequence, t.ticks, t.epoch), (k + 1, k * SPAN, 0));
                    assert_eq!((t.roll, t.pitch), (s.attitude[0], s.attitude[1]));
                    assert_eq!(t.flags & 3, 0, "no scanner attached");
                    assert_ne!(t.flags & history::BENCH, 0);
                    assert_eq!(t.flags & 16 != 0, s.lds_cap.is_some());
                    assert_ne!(t.flags & 32, 0);
                    assert_eq!((t.bumper, t.cap), (s.bumper, s.lds_cap.unwrap_or_default()));
                    assert_eq!((t.swivel, t.roller), (s.swivel, roller));
                    assert_eq!(t.suspension, s.suspension);
                    for (i, name) in ["suspension_left", "suspension_right"].iter().enumerate() {
                        let j = model.joints.iter().find(|j| j.name == *name).unwrap();
                        assert_eq!(t.compression[i], s.suspension[i] - j.spring_reference);
                        assert_eq!(t.angle[i], s.wheels[i].angle);
                        assert_eq!(t.speed[i], s.wheels[i].speed);
                        assert_eq!(t.rim[i], s.wheels[i].speed * w.fit.wheel[i]);
                        assert_eq!(t.load[i], s.wheels[i].load);
                        assert_eq!(t.flags & (4 << i) != 0, s.wheels[i].slipping);
                    }
                    assert_eq!(t.yaw_rate, unapply(&turn, s.angular_velocity)[2]);
                    let force = apply(&turn, t.accel);
                    let before: [f64; 3] = previous.unwrap_or(s.velocity);
                    for i in 0..3 {
                        let g = if i == 2 { imu::GRAVITY } else { 0.0 };
                        assert!((force[i] - g - (s.velocity[i] - before[i]) * 400.0).abs() < 1e-10);
                    }
                    moved |= t.angle[1] > t.angle[0] && t.roller.abs() > 0.01;
                });
                assert_eq!(result, (1, 0));
                previous = Some(s.velocity);
            }
            assert!(moved, "{id} did not turn the wheels");
        }
    }

    #[test]
    fn physics_history_hammering_the_reader_changes_no_worker_reply() {
        use std::sync::atomic::{AtomicBool, Ordering};
        static H: history::History = history::History::new();
        let run = |viewed| {
            let mut w = in_room([1.0, 1.0, 0.0]);
            if viewed {
                start_viewer(&mut w, &H, false);
            }
            w.handle(Request::SetTable { at: 0, table: lidar::Table { driven: true, rpm: 300.0 } });
            let mut replies = Vec::new();
            for k in 0..160 {
                let now = k * SPAN;
                let tick = w.tick(now, [0.25, 0.52], true, true);
                replies.push(format!("{tick:?}"));
            }
            let Reply::Snapshot(s) = w.handle(Request::LidarFlushSnapshot(160 * SPAN)) else { panic!() };
            replies.push(format!("{s:?}"));
            w.handle(Request::Reset { keep: false, edge: None });
            replies.push(format!("{:?}", w.tick(160 * SPAN, [0.0; 2], true, true)));
            replies
        };
        let without = run(false);
        let done = AtomicBool::new(false);
        let with = thread::scope(|scope| {
            let reader = scope.spawn(|| {
                let mut count = 0;
                loop {
                    count += H.read(0, u64::MAX, 1, |_, t| {
                        assert_eq!(t.ticks, (t.sequence - 1) * SPAN);
                    }).0;
                    if done.load(Ordering::Acquire) {
                        return count;
                    }
                }
            });
            let with = run(true);
            done.store(true, Ordering::Release);
            assert!(reader.join().unwrap() > 0);
            with
        });
        assert_eq!(with, without);
        let result = H.read(0, 0, 200, |i, t| {
            assert_eq!(t.sequence, i as u64 + 1);
            assert_eq!(t.epoch, u32::from(i == 160));
            assert_eq!(t.flags & history::BENCH, 0);
            assert_eq!(t.flags & 3, 3);
            assert!((t.rpm - 300.0).abs() < 1e-9);
            if i == 0 || i == 160 {
                let norm = t.accel.iter().map(|x| x * x).sum::<f64>().sqrt();
                assert!((norm - imu::GRAVITY).abs() < 1e-10);
            }
        });
        assert_eq!(result, (161, 0));
    }

    #[test]
    fn rocking_inside_a_gap_never_generates_a_count_and_reversal_retraces_the_edge() {
        let mut events = Vec::new();
        for i in 0..100 {
            let at = if i % 2 == 0 { 0.24 } else { -0.24 };
            assert_eq!(encoder_slots(0, i * SPAN, at, -at, &mut events), 0);
        }
        assert!(events.is_empty());
        assert_eq!(encoder_slots(0, 0, 0., 0.5, &mut events), 1);
        assert_eq!(encoder_slots(0, SPAN, 0.5, 0., &mut events), 0);
        assert_eq!(encoder_slots(0, 2 * SPAN, 0., -0.5, &mut events), 1);
        for (i, event) in events.iter().enumerate() {
            assert_eq!(event.tick, (i as u64) * SPAN + SPAN / 2);
            assert_eq!(event.signal, Signal::Encoder { wheel: 0, high: i != 1 });
        }
    }

    #[test]
    fn powered_encoder_counts_follow_each_rotor_even_when_the_body_cannot_translate() {
        let mut w = Worker::new();
        w.handle(Request::NoTraction);
        w.handle(Request::BlockWheel { side: 1, blocked: true });
        let start = w.dynamics.state().wheels;
        let mut rises = [0; 2];
        for i in 0..400 {
            let (events, _) = w.integrate(i * SPAN, [1.; 2], Some(15.6));
            for e in events {
                if let Signal::Encoder { wheel, high: true } = e.signal {
                    rises[wheel] += 1;
                }
            }
        }
        let state = w.dynamics.state();
        assert!(state.wheels[0].slipping && state.wheels[0].speed > 1.);
        assert!(state.axle[0].hypot(state.axle[1]) < 0.001);
        assert_eq!(rises[1], 0);
        assert_eq!(rises, w.pulses);
        for i in 0..2 {
            let pitches = (state.wheels[i].angle - start[i].angle) * w.fit.wheel[i] / w.fit.pitch[i];
            assert!((rises[i] as f64 - pitches).abs() < 1.);
        }
    }

    #[test]
    fn encoder_edges_follow_the_wheel_in_both_directions() {
        let mut w = Worker::new();
        let (mut now, mut events) = (0, Vec::new());
        let mut travel = [0.0; 2];
        let mut angle = w.dynamics.state().wheels.map(|s| s.angle);
        let mut turned = [[false; 2]; 2];
        for (spans, duty) in [(400, [0.5, 0.3]), (400, [-0.5, -0.6]), (200, [0.0; 2])] {
            for _ in 0..spans {
                events.extend(steps(&mut w, &mut now, 1, duty));
                let next = w.dynamics.state().wheels.map(|s| s.angle);
                for i in 0..2 {
                    travel[i] += (next[i] - angle[i]).abs() * w.fit.wheel[i];
                    turned[i][usize::from(next[i] > angle[i])] = true;
                }
                angle = next;
            }
        }
        assert_eq!(turned, [[true; 2]; 2], "both wheels turn both ways");
        for i in 0..2 {
            let edges = channel(&events, |s| match *s {
                Signal::Encoder { wheel, high } if wheel == i => Some(high),
                _ => None,
            });
            // Rising and falling alternate, starting with a rising edge, at
            // strictly increasing ticks.
            assert!(edges.iter().enumerate().all(|(k, e)| e.1 == (k % 2 == 0)));
            assert!(edges.windows(2).all(|p| p[0].0 < p[1].0));
            let rising = edges.iter().filter(|e| e.1).count() as u64;
            let falling = edges.len() as u64 - rising;
            assert!(rising - falling <= 1);
            let expected = travel[i] / w.fit.pitch[i];
            println!("wheel {i}: {rising} pulses for {:.4} m, {expected:.3} pitches", travel[i]);
            assert!((rising as f64 - expected).abs() < 1.0, "{rising} vs {expected}");
            assert_eq!(rising, w.pulses[i]);
        }
    }

    #[test]
    fn observe_transfers_only_new_rays_in_scene_coordinates() {
        let mut worker = Worker::new();
        let start = [0.5, 0.5, 0.0];
        let scan = lidar::Lidar::new(1, 1, 1.0, ".", start, 0, [0.0; 3]).unwrap();
        worker.handle(Request::LoadLidar(Box::new(scan)));
        let Reply::Observation { pose, rays, .. } = worker.handle(Request::Observe(80_000)) else {
            panic!("expected observation");
        };
        let pose = pose.unwrap();
        assert!(pose.iter().zip(start).all(|(a, b)| (a - b).abs() < 1e-9), "{pose:?}");
        assert_eq!(rays.len(), 2);
        assert_eq!((rays[0].tick, rays[0].bin), (40_000, 0));
        assert_eq!((rays[1].tick, rays[1].bin), (80_000, 1));
        // The turntable 31 mm ahead of the axle; the settled chassis leans
        // forward by a few hundredths of a degree and rolls by less.
        let [x, y] = rays[0].origin;
        assert!((x - 0.531).abs() < 1e-4 && (y - 0.5).abs() < 1e-6, "{:?}", rays[0].origin);
        let Reply::Observation { rays, .. } = worker.handle(Request::Observe(80_000)) else {
            panic!("expected observation");
        };
        assert!(rays.is_empty());
        let Reply::Observation { rays, .. } = worker.handle(Request::Observe(120_000)) else {
            panic!("expected observation");
        };
        assert_eq!(rays.len(), 1);
        assert_eq!((rays[0].tick, rays[0].bin), (120_000, 2));
    }

    #[test]
    fn the_table_sets_the_pace_of_the_next_observation() {
        let mut worker = Worker::new();
        let table = |rpm| lidar::Table { driven: true, rpm };
        // Without a scene the request is harmless.
        worker.handle(Request::SetTable { at: 0, table: table(300.0) });
        let scan = lidar::Lidar::new(1, 1, 1.0, ".", [0.5, 0.5, 0.0], 0, [0.0; 3]).unwrap();
        worker.handle(Request::LoadLidar(Box::new(scan)));
        let ticks = |worker: &mut Worker, to| {
            let Reply::Observation { rays, .. } = worker.handle(Request::Observe(to)) else { panic!() };
            rays.iter().map(|r| (r.tick, r.bin)).collect::<Vec<_>>()
        };
        worker.handle(Request::SetTable { at: 0, table: table(0.0) });
        assert!(ticks(&mut worker, 400_000).is_empty());
        // The speed counts from `at`, and what came before is flushed at
        // the old one.
        worker.handle(Request::SetTable { at: 400_000, table: table(150.0) });
        assert_eq!(ticks(&mut worker, 640_000), [(480_000, 0), (560_000, 1), (640_000, 2)]);
        // 0.75 of a bin was turned since the sample at 640,000: a quarter
        // is left, which takes 10,000 ticks at 300 rpm.
        worker.handle(Request::SetTable { at: 700_000, table: table(300.0) });
        assert_eq!(ticks(&mut worker, 800_000), [(710_000, 3), (750_000, 4), (790_000, 5)]);
    }

    #[test]
    fn observations_inside_a_span_see_only_what_is_due() {
        let start = [2.0, 2.0, 0.3];
        let (mut a, mut b) = (in_room(start), in_room(start));
        let (mut rays_a, mut rays_b) = (Vec::new(), Vec::new());
        let duty = [0.5, 0.4];
        for k in 0..240u64 {
            let now = k * SPAN;
            a.handle(Request::Step { supply_v: None, now, duty, illuminated: true });
            b.handle(Request::Step { supply_v: None, now, duty, illuminated: true });
            if k < 40 {
                continue;
            }
            // b looks at an odd instant inside every span.
            let mid = now + 1 + (k * 37_003) % (SPAN - 1);
            let Reply::Observation { pose, rays, .. } = b.handle(Request::Observe(mid)) else {
                panic!("expected an observation")
            };
            assert!(rays.iter().all(|r| r.tick <= mid), "{rays:?} after {mid}");
            // The axle at that instant, between the ends of the span.
            let path = b.path();
            let [u, v, turn] = path.at(mid).pose;
            let (sin, cos) = start[2].sin_cos();
            let want = [start[0] + cos * u - sin * v, start[1] + sin * u + cos * v, start[2] + turn];
            assert_eq!(pose, Some(want));
            assert!(path.from.pose != path.to.pose && path.at(mid).pose != path.to.pose);
            rays_b.extend(rays);
            if k % 10 == 0 {
                let Reply::Observation { rays, .. } = a.handle(Request::Observe(now + SPAN)) else {
                    panic!("expected an observation")
                };
                rays_a.extend(rays);
            }
        }
        let end = 240 * SPAN;
        for (w, rays) in [(&mut a, &mut rays_a), (&mut b, &mut rays_b)] {
            if let Reply::Observation { rays: rest, .. } = w.handle(Request::Observe(end)) {
                rays.extend(rest);
            }
        }
        // Where the scanner was asked from does not change any ray.
        let skip = rays_a.iter().position(|r| r.tick > 40 * SPAN).unwrap();
        let first = rays_b.iter().position(|r| r.tick > 40 * SPAN).unwrap();
        assert!(rays_a.len() - skip > 800);
        assert_eq!(rays_a[skip..], rays_b[first..]);
    }

    /// IMU samples every fourth span, as DRDY does.
    fn imu_run(duty: [f64; 2], spans: u64) -> (Worker, Vec<(([i16; 3], [i16; 3]), [f64; 3], [f64; 3])>) {
        let mut w = Worker::new();
        let mut samples = Vec::new();
        for k in 0..spans {
            w.step(k * SPAN, duty);
            if k % 4 == 1 {
                let Reply::Imu { raw, accel, gyro } = w.handle(Request::Imu) else { panic!() };
                samples.push((raw, accel, gyro));
            }
        }
        (w, samples)
    }

    #[test]
    fn imu_at_rest_reads_gravity_alone() {
        let (w, samples) = imu_run([0.0; 2], 200);
        let body = w.path().at(w.clock);
        let up = unapply(&body.rotation(), [0.0, 0.0, imu::GRAVITY]);
        let level = imu::bosch_raw(up, [0.0; 3]);
        println!(
            "at rest: pitch {:.4}° roll {:.4}°, raw {:?}, level would read {:?}",
            body.pitch / DEG,
            body.roll / DEG,
            samples.last().unwrap().0,
            imu::bosch_raw([0.0, 0.0, imu::GRAVITY], [0.0; 3])
        );
        for (raw, accel, _) in &samples[2..] {
            assert_eq!(raw.0, [0; 3]);
            for i in 0..3 {
                assert!((raw.1[i] - level.1[i]).abs() <= 1, "{raw:?} vs {level:?}");
            }
            let norm = accel.iter().map(|a| a * a).sum::<f64>().sqrt();
            assert!((norm - imu::GRAVITY).abs() < imu::GRAVITY / 16_384.0, "{norm}");
        }
        // The robot settles nearly level on its suspension and castor.
        assert!(body.pitch.abs() < 0.1 * DEG && body.roll.abs() < 0.01 * DEG);
    }

    #[test]
    fn imu_in_a_pivot_sees_the_centripetal_acceleration() {
        let (w, samples) = imu_run([-0.4, 0.4], 1200);
        let body = w.path().at(w.clock);
        let up = unapply(&body.rotation(), [0.0, 0.0, imu::GRAVITY]);
        let (_, accel, gyro) = *samples.last().unwrap();
        let rate = gyro[2];
        let expected = -rate * rate * 0.11;
        let kinematic = [accel[0] - up[0], accel[1] - up[1]];
        println!(
            "pivot at {rate:.4} rad/s: x {:.4} m/s² (−w²·0.11 = {expected:.4}), y {:.4} m/s², gyro {gyro:?}",
            kinematic[0], kinematic[1]
        );
        assert!(rate > 0.9);
        assert!((kinematic[0] - expected).abs() < 0.05 * expected.abs(), "{kinematic:?}");
        assert!(kinematic[1].abs() < 0.05 * expected.abs(), "{kinematic:?}");
        assert!(gyro[0].abs() < 0.01 && gyro[1].abs() < 0.01);
    }

    /// A 3 m × 2.5 m room with a pillar, a pocket of unknown space, a
    /// diagonal run of single wall cells and an L-shaped wall.
    fn cluttered() -> (usize, usize, f64, Vec<u8>) {
        let (w, h) = (60usize, 50usize);
        let mut g = vec![b'.'; w * h];
        for j in 0..h {
            for i in 0..w {
                let wall = i == 0 || j == 0 || i == w - 1 || j == h - 1
                    || (20..23).contains(&i) && (10..14).contains(&j)
                    || (i >= 30 && i < 38 && j == i - 25)
                    || i == 8 && (30..44).contains(&j)
                    || (8..18).contains(&i) && j == 30;
                if wall {
                    g[j * w + i] = b'#';
                } else if (40..48).contains(&i) && (30..40).contains(&j) {
                    g[j * w + i] = b'?';
                }
            }
        }
        (w, h, 0.05, g)
    }

    /// Whether a cell blocks the robot: a wall or unknown cell, or the
    /// one-cell frame that `scene::build` puts round the plan.
    fn cell_blocks(w: usize, h: usize, g: &[u8], i: isize, j: isize) -> bool {
        let (wi, hi) = (w as isize, h as isize);
        if i < -1 || j < -1 || i > wi || j > hi {
            return false;
        }
        if i == -1 || j == -1 || i == wi || j == hi {
            return true;
        }
        matches!(g[j as usize * w + i as usize], b'#' | b'?')
    }

    /// Distance from a map point to the nearest blocking cell.
    fn grid_distance(plan: &(usize, usize, f64, Vec<u8>), [x, y]: [f64; 2]) -> f64 {
        let (w, h, cell, g) = plan;
        let mut best = f64::INFINITY;
        for j in -1..=*h as isize {
            for i in -1..=*w as isize {
                if cell_blocks(*w, *h, g, i, j) {
                    let (x0, y0) = (i as f64 * cell, j as f64 * cell);
                    let dx = (x0 - x).max(x - x0 - cell).max(0.0);
                    let dy = (y0 - y).max(y - y0 - cell).max(0.0);
                    best = best.min(dx.hypot(dy));
                }
            }
        }
        best
    }

    /// How deep a map point lies inside the blocking cells: its distance
    /// to the nearest free cell, zero outside them.
    fn grid_depth(plan: &(usize, usize, f64, Vec<u8>), [x, y]: [f64; 2]) -> f64 {
        let (w, h, cell, g) = plan;
        let (ci, cj) = ((x / cell).floor() as isize, (y / cell).floor() as isize);
        if !cell_blocks(*w, *h, g, ci, cj) {
            return 0.0;
        }
        let mut best = f64::INFINITY;
        for j in cj - 4..=cj + 4 {
            for i in ci - 4..=ci + 4 {
                let inside = i >= 0 && j >= 0 && i < *w as isize && j < *h as isize;
                if inside && !cell_blocks(*w, *h, g, i, j) {
                    let (x0, y0) = (i as f64 * cell, j as f64 * cell);
                    let dx = (x0 - x).max(x - x0 - cell).max(0.0);
                    let dy = (y0 - y).max(y - y0 - cell).max(0.0);
                    best = best.min(dx.hypot(dy));
                }
            }
        }
        best
    }

    #[test]
    fn the_solvers_walls_lie_on_the_cells_the_lidar_reads() {
        // The scene is attached after the robot has driven on the empty
        // plane, so the map transform turns and shifts the world, as
        // motion.rs computes it.
        let plan = cluttered();
        let (pw, ph, cell, grid) = plan.clone();
        let mut w = Worker::new();
        let mut now = 0;
        steps(&mut w, &mut now, 300, [0.5, 0.3]);
        let pose = w.body().pose;
        let at = [1.0, 1.25, 0.7];
        let yaw = at[2] - pose[2];
        let (sin, cos) = yaw.sin_cos();
        let transform = [
            at[0] - cos * pose[0] + sin * pose[1],
            at[1] - sin * pose[0] - cos * pose[1],
            yaw,
        ];
        let text = String::from_utf8(grid.clone()).unwrap();
        let scan = lidar::Lidar::new(pw, ph, cell, &text, transform, now, pose)
            .unwrap()
            .with_sensor(robot::active().scanner());
        w.handle(Request::LoadLidar(Box::new(scan)));
        let world = |[x, y]: [f64; 2]| {
            let (dx, dy) = (x - transform[0], y - transform[1]);
            [cos * dx + sin * dy, -sin * dx + cos * dy]
        };

        // Everywhere over the plan, the distance to the solver's boxes is
        // the distance to the blocking cells: the boxes are the cells.
        let mut rng = 0x2545_F491_4F6C_DD1D_u64;
        let mut unit = move || {
            rng ^= rng >> 12;
            rng ^= rng << 25;
            rng ^= rng >> 27;
            (rng.wrapping_mul(0x2545F4914F6CDD1D) >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut inside = 0;
        for _ in 0..4000 {
            let m = [unit() * (pw + 2) as f64 * cell - cell, unit() * (ph + 2) as f64 * cell - cell];
            let [x, y] = world(m);
            let solver = w.dynamics.obstacle_distance([x, y, 0.1]);
            let want = grid_distance(&plan, m);
            inside += usize::from(want == 0.0);
            assert!((solver - want).abs() < 1e-9, "at map {m:?}: solver {solver}, grid {want}");
        }
        assert!(inside > 400, "{inside}");

        // Driven round the room, into its walls and the clutter: the pose
        // reported in scene coordinates stands where the dynamics has the
        // robot against the boxes, and the shell's outline, its front arc
        // where the bumper has it, stays out of the blocking cells.
        let mut schedule = Vec::new();
        for _ in 0..24 {
            schedule.push([unit() * 1.2 - 0.6, unit() * 1.2 - 0.6]);
            schedule.push([0.5, 0.5]);
        }
        let (mut worst, mut deepest, mut touching) = (0.0_f64, 0.0_f64, 0);
        for duty in schedule {
            for _ in 0..160 {
                steps(&mut w, &mut now, 1, duty);
                let Reply::Observation { pose: Some([x, y, heading]), z_roll_pitch: Some([_, roll, pitch]), .. } =
                    w.handle(Request::Observe(now))
                else {
                    panic!("expected an observation with a pose")
                };
                let s = w.dynamics.state();
                let solver = w.dynamics.obstacle_distance([s.axle[0], s.axle[1], 0.1]);
                worst = worst.max((solver - grid_distance(&plan, [x, y])).abs());
                touching += usize::from(s.touching);
                // The shell's rims, 14 and 78 mm above the floor, carried by
                // the chassis' roll and pitch: pushing into a wall pitches
                // the nose up by about half a degree, which moves the top
                // rim back by some 0.7 mm from above the axle's floor point.
                let turn = rotation(roll, pitch, heading);
                for k in 0..360 {
                    let b = (k as f64).to_radians() - PI;
                    // The front arc is the shell's circle moved back along
                    // the bumper's joint.
                    let q = if b.abs() <= FRAC_PI_2 { s.bumper } else { 0.0 };
                    let r = q * b.cos() + (0.1765_f64.powi(2) - (q * b.sin()).powi(2)).sqrt();
                    for z in [0.014, 0.078] {
                        let [u, v, _] = apply(&turn, [r * b.cos(), r * b.sin(), z]);
                        deepest = deepest.max(grid_depth(&plan, [x + u, y + v]));
                    }
                }
            }
        }
        println!(
            "pose against the boxes off by {worst:.1e} m; touching in {touching} spans; \
             shell outline at most {:.3} mm inside the cells",
            deepest * 1e3
        );
        assert!(worst < 1e-6, "{worst}");
        assert!(touching > 200, "{touching}");
        assert!(deepest < 5e-4, "{deepest}");
    }

    fn head_on(yaw: f64) -> (Worker, Vec<Event>) {
        // The robot 0.2 m from the east wall's face at x = 3.95 m.
        let mut w = in_room([3.95 - 0.1765 - 0.2, 2.0, yaw]);
        let mut now = 0;
        let mut events = Vec::new();
        events.extend(steps(&mut w, &mut now, 1200, [0.4; 2]));
        (w, events)
    }

    #[test]
    fn bumper_switches_close_on_the_side_of_the_contact() {
        for (yaw, expected) in [(0.0, [true, true]), (0.45, [false, true]), (-0.45, [true, false])] {
            let (w, events) = head_on(yaw);
            let mut closed = [false; 2];
            for side in 0..2 {
                let changes = channel(&events, |s| match *s {
                    Signal::Bumper { side: k, closed } if k == side => Some(closed),
                    _ => None,
                });
                closed[side] = changes.last().is_some_and(|c| c.1);
            }
            let snap = w.snapshot();
            println!(
                "heading {:5.1}°: switches {closed:?}, shell {:?} mm, contact {}",
                yaw / DEG,
                snap.compression,
                snap.contact
            );
            assert_eq!(closed, expected);
            assert_eq!(snap.bumper, u8::from(expected[0]) | u8::from(expected[1]) << 1);
            assert!(snap.contact);
            for side in 0..2 {
                assert_eq!(snap.compression[side] >= 4.5, expected[side], "{:?}", snap.compression);
            }
        }
    }

    #[test]
    fn suspension_and_cap_recover_the_current_level_and_only_future_crossings() {
        let fit = Worker::new().fit;
        let before = Reading {
            suspension: [0., fit.wheel_drop[1] * 2.],
            cap: Some(0.),
            ..Default::default()
        };
        let after = Reading {
            suspension: [fit.wheel_drop[0] * 2., 0.],
            cap: Some(-fit.lds_cap.unwrap() * 2.),
            ..Default::default()
        };
        let edges = |reset_at| {
            let mut events = vec![];
            travel_events(&fit, 0, &before, &after, reset_at, &mut events);
            events.sort_by_key(|e| e.tick);
            events
        };
        let left = Signal::Drop {
            side: 0,
            lifted: true,
        };
        let right = |lifted| Signal::Drop { side: 1, lifted };
        let cap = Signal::Cap { pressed: true };
        let mid = SPAN / 2;
        let changes = [left, right(false), cap].map(|signal| Event { tick: mid, signal });
        assert_eq!(edges(None), changes);
        let mut expected = vec![Event {
            tick: mid - 1,
            signal: right(true),
        }];
        expected.extend(changes);
        assert_eq!(edges(Some(mid - 1)), expected);
        assert_eq!(edges(Some(mid)), changes);
        let tick = mid + 1;
        assert_eq!(edges(Some(tick)), [left, cap].map(|signal| Event { tick, signal }));
    }

    #[test]
    fn suspended_wheels_report_from_actual_joint_travel_and_recover_on_the_floor() {
        for lifted in [[true, false], [false, true], [true; 2]] {
            let mut w = Worker::new();
            let mut now = 0;
            w.handle(Request::Lift(lifted));
            let events = steps(&mut w, &mut now, 400, [0.; 2]);
            w.flush(now);
            let snap = w.snapshot();
            let s = w.dynamics.state();
            assert_eq!(
                snap.wheel_drop, lifted,
                "joint positions {:?}",
                s.suspension
            );
            assert_eq!(snap.lds_cap, Some(false));
            for side in 0..2 {
                let rises = events
                    .iter()
                    .filter(|e| e.signal == Signal::Drop { side, lifted: true });
                assert_eq!(rises.count() > 0, lifted[side]);
                assert_eq!(s.suspension[side] <= w.fit.wheel_drop[side], lifted[side]);
            }
            if lifted == [true; 2] {
                assert_ne!(snap.cliff, 0);
            }
            w.handle(Request::Lift([false; 2]));
            let events = steps(&mut w, &mut now, 400, [0.; 2]);
            w.flush(now);
            assert_eq!(w.snapshot().wheel_drop, [false; 2]);
            for side in 0..2 {
                if lifted[side] {
                    assert!(events.iter().any(|e| e.signal
                        == Signal::Drop {
                            side,
                            lifted: false
                        }));
                }
            }
        }
    }

    #[test]
    fn physical_cap_crossing_reaches_the_snapshot_at_its_tick_and_survives_reset() {
        let mut w = Worker::new();
        let mut now = 0;
        w.handle(Request::PressCap(true));
        let press = Signal::Cap { pressed: true };
        let first = loop {
            let events = steps(&mut w, &mut now, 1, [0.; 2]);
            if let Some(e) = events.iter().find(|e| e.signal == press) {
                break e.tick;
            }
            assert!(now < 100 * crate::MS, "no compression: {:?}", w.reading.cap);
        };
        w.flush(first);
        assert_eq!(w.snapshot().lds_cap, Some(false));
        w.flush(first + 1);
        assert_eq!(w.snapshot().lds_cap, Some(true));
        steps(&mut w, &mut now, 160, [0.; 2]);
        w.handle(Request::Reset {
            keep: true,
            edge: None,
        });
        let edges = w.contact_update(now);
        assert!(edges.contains(&Event {
            tick: now,
            signal: press
        }));
        assert!(!w.contact_update(now).iter().any(|e| e.signal == press));
        w.handle(Request::PressCap(false));
        let release = steps(&mut w, &mut now, 200, [0.; 2]);
        assert!(release
            .iter()
            .any(|e| e.signal == Signal::Cap { pressed: false }));
        w.flush(now);
        assert_eq!(w.snapshot().lds_cap, Some(false));
    }

    #[test]
    fn floor_sensors_and_the_stair_pit_follow_the_scene() {
        // The pit's edge 5 mm behind the front sensors, the castor clear.
        let mut w = in_room([1.0, 1.0, 0.0]);
        let edge = Some([1.15, 0.5, 1.15, 1.5]);
        let Reply::ContactUpdate(none) = w.handle(Request::ContactUpdate(5)) else { panic!() };
        // Only the wall-follow code, open floor all around, the board not yet told.
        assert_eq!(none, [Event { tick: 5, signal: Signal::Wall { code: 1023 } }]);
        w.handle(Request::SetEdge(edge));
        let Reply::ContactUpdate(gone) = w.handle(Request::ContactUpdate(7)) else { panic!() };
        let floor = |sensor, missing| Event { tick: 7, signal: Signal::Floor { sensor, missing } };
        assert_eq!(gone, [floor(0, true), floor(1, true)]);
        let Reply::ContactUpdate(again) = w.handle(Request::ContactUpdate(8)) else { panic!() };
        assert!(again.is_empty());
        // The robot stays on the floor, and the levels hold over a step.
        let mut now = 0;
        let events = steps(&mut w, &mut now, 40, [0.0; 2]);
        assert!(events.iter().all(|e| !matches!(e.signal, Signal::Floor { .. })), "{events:?}");
        assert_eq!(w.snapshot().cliff, 0b11);
        w.handle(Request::SetEdge(None));
        let Reply::ContactUpdate(back) = w.handle(Request::ContactUpdate(now)) else { panic!() };
        assert_eq!(back.len(), 2);
        // Applied at that tick: pending there, in the levels just after.
        assert_eq!(w.snapshot().pending, back);
        let Reply::Snapshot(snap) = w.handle(Request::LidarFlushSnapshot(now + 1)) else { panic!() };
        assert_eq!((snap.cliff, snap.pending.len()), (0, 0));
    }

    #[test]
    fn floor_sensors_see_the_pit_before_the_wheels_reach_it() {
        let mut w = in_room([1.0, 1.0, 0.0]);
        let edge = [1.4, 0.5, 1.4, 1.5];
        w.handle(Request::SetEdge(Some(edge)));
        let mut now = 0;
        let mut seen = None;
        for _ in 0..2400 {
            let events = steps(&mut w, &mut now, 1, [0.4; 2]);
            if let Some(e) = events.iter().find(|e| matches!(e.signal, Signal::Floor { .. })) {
                seen = Some((e.tick, w.path().at(e.tick).pose[0]));
                break;
            }
        }
        let (tick, axle) = seen.expect("the front sensors reach the pit");
        // In map coordinates the axle starts at x = 1.0 m.
        let ahead = 1.4 - (1.0 + axle);
        println!("floor gone at tick {tick} with the axle {:.1} mm before the edge", ahead * 1e3);
        assert!((ahead - 0.155).abs() < 0.002, "{ahead}");
    }

    #[test]
    fn a_restarted_board_is_told_every_input_again() {
        let (mut w, _) = head_on(0.0);
        let now = 1200 * SPAN;
        let events = w.step(now, [0.4; 2]);
        assert!(w.snapshot().bumper == 0b11);
        w.handle(Request::Reset { keep: true, edge: None });
        assert!(w.snapshot().pending.is_empty() && w.snapshot().bumper == 0);
        let Reply::ContactUpdate(again) = w.handle(Request::ContactUpdate(now + 5)) else { panic!() };
        let switch = |side| Event { tick: now + 5, signal: Signal::Bumper { side, closed: true } };
        let wall = Event { tick: now + 5, signal: Signal::Wall { code: 1023 } };
        assert_eq!(again, [switch(0), switch(1), wall], "{events:?}");
        // The robot did not move with the board, and the schedule goes on.
        let before = w.path().to;
        w.step(now + SPAN, [0.0; 2]);
        assert_eq!(w.path().from, before);
        // A fresh start puts the robot back at the origin, in the same room.
        w.handle(Request::Reset { keep: false, edge: None });
        assert!(w.span.is_none() && w.lidar.is_some());
        assert!(w.body().pose.iter().all(|v| v.abs() < 1e-9), "{:?}", w.body());
    }

    #[test]
    fn the_same_requests_give_bit_identical_replies() {
        let run = || {
            let mut w = in_room([2.0, 2.0, 0.7]);
            let mut log = Vec::new();
            w.handle(Request::SetEdge(Some([3.0, 1.0, 3.0, 3.0])));
            for k in 0..800u64 {
                let now = k * SPAN;
                let duty = match k / 200 {
                    0 => [0.6, 0.6],
                    1 => [0.6, -0.3],
                    2 => [-0.5, -0.4],
                    _ => [1.0, 0.2],
                };
                let Reply::Step(s) = w.handle(Request::Step { supply_v: None, now, duty, illuminated: k % 7 != 0 }) else {
                    panic!()
                };
                log.push(format!("{:?}", s.events));
                if k % 4 == 1 {
                    if let Reply::Imu { raw, accel, gyro } = w.handle(Request::Imu) {
                        log.push(format!("{raw:?} {accel:?} {gyro:?}"));
                    }
                }
                if let Reply::Observation { pose, z_roll_pitch, rays } =
                    w.handle(Request::Observe(now + (k * 7919) % SPAN))
                {
                    log.push(format!("{pose:?} {z_roll_pitch:?} {rays:?}"));
                }
                if k % 50 == 0 {
                    if let Reply::Snapshot(snap) = w.handle(Request::LidarFlushSnapshot(now + SPAN - 1)) {
                        log.push(format!("{snap:?}"));
                    }
                }
            }
            log
        };
        let (a, b) = (run(), run());
        let first = a.iter().zip(&b).position(|(x, y)| x != y);
        assert_eq!(first, None, "replies diverge at {first:?}");
        assert_eq!(a.len(), b.len());
    }

    // ── IMU rig: the worker driven the way the firmware does ──
    #[derive(Clone, Copy, Debug, PartialEq)]
    struct Sample {
        raw: ([i16; 3], [i16; 3]),
        accel: [f64; 3],
        gyro: [f64; 3],
    }

    struct Rig {
        /// Spans between two IMU samples.
        sample_stride: u64,
        w: Worker,
        k: u64,
        integ: [f64; 2],
        half_track: f64,
        /// Every IMU sample: raw gyro and accelerometer words, and the
        /// accelerometer and gyro values they come from.
        samples: Vec<Sample>,
        speed: Vec<f64>,
        /// Also ask what must not move the sequence: a snapshot, a flush
        /// and a second sample of the same span.
        busy: bool,
    }

    impl Rig {
        fn new() -> Self {
            let w = Worker::new();
            let m = &robot::active().model;
            let y = |n: &str| m.joints.iter().find(|j| j.name == n).unwrap().origin[1];
            let half_track = (y("drive_left") - y("drive_right")).abs() / 2.0;
            Self { sample_stride: 4, w, k: 0, integ: [0.0; 2], half_track, samples: Vec::new(), speed: Vec::new(), busy: false }
        }

        fn rim(&self) -> [f64; 2] {
            let s = self.w.dynamics.state();
            [0, 1].map(|i| s.wheels[i].speed * self.w.fit.wheel[i])
        }

        /// One span: duty from a PI controller on both rim speeds.
        fn run_pi(&mut self, secs: f64, v: f64, rate: f64) {
            let target = [v - rate * self.half_track, v + rate * self.half_track];
            for _ in 0..(secs / 0.0025).round() as u64 {
                let rim = self.rim();
                let mut duty = [0.0; 2];
                for i in 0..2 {
                    let err = target[i] - rim[i];
                    self.integ[i] = (self.integ[i] + 0.03 * err).clamp(-1.0, 1.0);
                    duty[i] = (self.integ[i] + 0.8 * err).clamp(-1.0, 1.0);
                }
                self.span(duty);
            }
        }

        fn run_duty(&mut self, secs: f64, duty: [f64; 2]) {
            for _ in 0..(secs / 0.0025).round() as u64 {
                self.span(duty);
            }
        }

        fn span(&mut self, duty: [f64; 2]) {
            self.w.step(self.k * SPAN, duty);
            if self.k % self.sample_stride == 1 {
                let Reply::Imu { raw, accel, gyro } = self.w.handle(Request::Imu) else { panic!() };
                self.samples.push(Sample { raw, accel, gyro });
                if self.busy {
                    self.w.handle(Request::Snapshot);
                    self.w.handle(Request::LidarFlush(self.k * SPAN + 1));
                    let again = self.w.handle(Request::Imu);
                    let Reply::Imu { raw: raw2, accel: accel2, gyro: gyro2 } = again else { panic!() };
                    assert_eq!((raw, accel, gyro), (raw2, accel2, gyro2), "two samples of one span");
                }
                self.speed.push({
                    let r = self.rim();
                    (r[0] + r[1]) / 2.0
                });
            }
            self.k += 1;
        }
    }

    // ── scenes with geometry ────────────────────────────────────────

    use crate::ground::Ground;
    use crate::mesh_scene::{tests::patch, MeshScene};
    use crate::surface::Surface;
    use std::sync::Arc;

    /// A scan of the grid with a relief from `xml`.
    fn with_relief(scan: lidar::Lidar, xml: &str, (w, h, cell): (usize, usize, f64), grid: &str, start: [f64; 3]) -> lidar::Lidar {
        let relief = Surface::parse(xml, w, h, cell, grid, start).unwrap();
        scan.attach_ground(Some(Arc::new(Ground { mesh: None, relief: Some(Arc::new(relief)), regions: Vec::new() }))).unwrap()
    }

    /// A scan whose ground is a mesh of these layers.
    fn with_mesh(scan: lidar::Lidar, floor: &[[f64; 9]], walls: &[[f64; 9]], trim: &[[f64; 9]]) -> lidar::Lidar {
        let layer = |rows: &[[f64; 9]]| (!rows.is_empty()).then(|| patch(rows));
        let mesh = MeshScene::new(patch(floor), layer(walls), layer(trim));
        scan.attach_ground(Some(Arc::new(Ground { mesh: Some(Arc::new(mesh)), relief: None, regions: Vec::new() }))).unwrap()
    }

    #[test]
    fn one_way_ramp_joins_a_raised_floor_without_a_second_drop() {
        let grid = room(80, 80);
        let start = [2., 2., 0.];
        let xml = r#"<surface width="80" height="80" cell=".05">
            <platform x="1" y="0" width="2" height="2" rise=".010"/>
            <threshold high="right" x="1" y="2" x2="3" y2="2" width=".045" bevel=".015" height=".010" friction=".28"/>
        </surface>"#;
        let scan = lidar::Lidar::new(80, 80, 0.05, &grid, start, 0, [0.; 3]).unwrap();
        let scan = with_relief(scan, xml, (80, 80, 0.05), &grid, start);
        let mut w = Worker::new();
        w.handle(Request::LoadLidar(Box::new(scan)));
        for (y, level) in [(0.03, 0.), (0.015, 0.005), (0.006, 0.01), (-0.021, 0.01), (-0.04, 0.01)] {
            let d = w.dynamics.floor_ray([0., y, 0.05], [0., 0., -1.], 0.1).unwrap();
            assert!((0.05 - d - level).abs() < 1e-7, "y={y} range={d}");
        }
    }

    #[test]
    fn surface_contacts_reach_bosch_words() {
        let run = |elements: &str| {
            let mut r = Rig::new();
            r.w.noise = imu_noise(false, false);
            let grid = "A".repeat(80 * 40);
            let start = [0.5, 1.0, 0.0];
            let scan = lidar::Lidar::new(80, 40, 0.05, &grid, start, 0, [0.; 3]).unwrap();
            let xml = format!(r#"<surface width="80" height="40" cell=".05">{elements}</surface>"#);
            let scan = with_relief(scan, &xml, (80, 40, 0.05), &grid, start);
            r.w.handle(Request::LoadLidar(Box::new(scan)));
            r.run_duty(0.5, [0.; 2]);
            r.run_pi(5., 0.305, 0.);
            let s = r.w.dynamics.state();
            assert!(s.origin[0] > 1.35);
            (r.samples, s.origin[2])
        };
        let (flat, z) = run("");
        let tile = r#"<tiles zones="A" x=".3" y="0" dx=".6" dy=".6" depth=".00006" span=".018" stagger="0"/>"#;
        let (tiles, _) = run(tile);
        let (rug, high) = run(r#"<rug x="1.3" y=".5" width="1.5" height="1" rise=".007" edge=".025" texture=".0014"/>"#);
        let (_, low) = run(r#"<drain x="2" y="1" drop=".03" polygon=".8 0 3.2 0 3.2 2 .8 2"/>"#);
        assert!(high - z > 0.004 && low - z < -0.024);
        assert_eq!(fingerprint(&tiles), fingerprint(&run(tile).0));
        for series in [&tiles, &rug] {
            assert_eq!(fingerprint(&series[..50]), fingerprint(&flat[..50]));
            let delta = |i: usize| {
                series[120..].iter().zip(&flat[120..]).map(|(a, b)| (a.accel[i] - b.accel[i]).abs()).fold(0., f64::max)
            };
            println!("peak delta Z {}", delta(2));
            assert!(delta(2) > 0.01);
            assert!(series[120..].iter().zip(&flat[120..]).any(|(a, b)| a.raw.1[2] != b.raw.1[2]));
        }
    }

    /// The rows of a closed angle profile lying across the floor with its
    /// edge up, from `y[0]` to `y[1]`, its edge above `x`: two legs `leg`
    /// long and `thick` thick at 45°, their ends on the floor. Faces wound
    /// outwards.
    fn angle_profile(x: f64, y: [f64; 2], leg: f64, thick: f64) -> Vec<[f64; 9]> {
        let s = std::f64::consts::FRAC_1_SQRT_2;
        // The section, its inside on the left going round: outer edge,
        // outer and inner left ends, inner edge, inner and outer right ends.
        let section = [
            (0.0, (leg + thick) * s),
            (-leg * s, thick * s),
            (-(leg - thick) * s, 0.0),
            (0.0, (leg - thick) * s),
            ((leg - thick) * s, 0.0),
            (leg * s, thick * s),
        ];
        let at = |i: usize, y: f64| [x + section[i % 6].0, y, section[i % 6].1];
        let tri = |a: [f64; 3], b: [f64; 3], c: [f64; 3]| [a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]];
        let mut rows = Vec::new();
        for i in 0..6 {
            let (a, b, c, d) = (at(i, y[0]), at(i + 1, y[0]), at(i + 1, y[1]), at(i, y[1]));
            rows.push(tri(a, c, b));
            rows.push(tri(a, d, c));
        }
        for i in 1..5 {
            rows.push(tri(at(0, y[0]), at(i, y[0]), at(i + 1, y[0])));
            rows.push(tri(at(0, y[1]), at(i + 1, y[1]), at(i, y[1])));
        }
        rows
    }

    /// The robot driven at a commanded 0.305 m/s for 5 s over a flat mesh
    /// floor, with an angle profile of 30 mm legs, 3 mm thick (the edge
    /// 23.3 mm up), across its path 0.75 m ahead of the axle, or without
    /// it. The axle's advance, its advance over the last second, and the
    /// share of the last second's steps in which a drive wheel slips.
    fn over_the_profile(profile: bool) -> (f64, f64, f64) {
        let mut r = Rig::new();
        r.w.noise = imu_noise(false, false);
        let grid = ".".repeat(60 * 40);
        let start = [0.5, 1.0, 0.0];
        let floor = [[0., 0., 0., 3., 0., 0., 3., 2., 0.], [0., 0., 0., 3., 2., 0., 0., 2., 0.]];
        let trim = if profile { angle_profile(1.25, [0.2, 1.8], 0.030, 0.003) } else { Vec::new() };
        let scan = lidar::Lidar::new(60, 40, 0.05, &grid, start, 0, [0.0; 3]).unwrap();
        r.w.handle(Request::LoadLidar(Box::new(with_mesh(scan, &floor, &[], &trim))));
        r.run_duty(0.5, [0.0; 2]);
        r.run_pi(4.0, 0.305, 0.0);
        let before = r.w.dynamics.state().axle[0];
        let mut slipping = 0;
        for _ in 0..400 {
            r.run_pi(0.0025, 0.305, 0.0);
            let s = r.w.dynamics.state();
            slipping += usize::from(s.wheels[0].slipping || s.wheels[1].slipping);
        }
        let end = r.w.dynamics.state().axle[0];
        (end, end - before, slipping as f64 / 400.0)
    }

    #[test]
    fn an_angle_profile_edge_up_stalls_the_drive_that_bare_floor_lets_pass() {
        let (bare, bare_last, _) = over_the_profile(false);
        let (held, held_last, slip) = over_the_profile(true);
        println!("bare floor: {bare:.4} m, {bare_last:.4} m in the last second");
        println!("profile: {held:.4} m, {held_last:.4} m in the last second, slipping {:.0} %", slip * 100.0);
        // Without the profile the robot runs on well past where it lies.
        assert!(bare > 0.75 + 0.3, "{bare}");
        // With it, the axle stays short of the edge and stops advancing
        // while the drive is still asked for 0.305 m/s.
        assert!(held < 0.75, "{held}");
        assert!(held_last < 0.01, "{held_last}");
    }

    #[test]
    fn a_mesh_scene_replaces_the_grids_floor_walls_and_stair_edge() {
        // A 4 m room in the grid, and a mesh with a wall 0.6 m ahead of
        // the robot, which the grid does not have, a 25 mm deep pit off its
        // path, and floor where the grid's stair edge cuts it.
        let grid = room(80, 80);
        let start = [1.0, 2.0, 0.0];
        let mut floor = Vec::new();
        for (x0, x1, y0, y1, z) in [
            (0.0, 4.0, 0.0, 2.3, 0.0),
            (0.0, 4.0, 2.6, 4.0, 0.0),
            (0.0, 1.1, 2.3, 2.6, 0.0),
            (1.1, 1.5, 2.3, 2.6, -0.025),
            (1.5, 4.0, 2.3, 2.6, 0.0),
        ] {
            floor.push([x0, y0, z, x1, y0, z, x1, y1, z]);
            floor.push([x0, y0, z, x1, y1, z, x0, y1, z]);
        }
        // The wall's face towards the robot, wound to face it.
        let wall = [[1.6, 0.0, 0.0, 1.6, 4.0, 1.0, 1.6, 4.0, 0.0], [1.6, 0.0, 0.0, 1.6, 0.0, 1.0, 1.6, 4.0, 1.0]];
        let scan = lidar::Lidar::new(80, 80, 0.05, &grid, start, 0, [0.0; 3])
            .unwrap()
            .with_sensor(robot::active().scanner());
        let mut w = Worker::new();
        w.handle(Request::SetEdge(Some([1.5, 0.5, 1.5, 3.5])));
        w.handle(Request::LoadLidar(Box::new(with_mesh(scan, &floor, &wall, &[]))));
        // The floor under the robot is the mesh's, at world z = 0, and the
        // grid's walls and stair edge are gone: the floor rays see the pit.
        assert_eq!(w.walls.len(), 0);
        let down = |w: &Worker, x: f64, y: f64| w.dynamics.floor_ray([x, y, 0.05], [0.0, 0.0, -1.0], 0.2);
        assert!((down(&w, 0.0, 0.0).unwrap() - 0.05).abs() < 1e-12);
        assert!((down(&w, 0.3, 0.45).unwrap() - 0.075).abs() < 1e-12);
        assert!((down(&w, 0.7, 0.0).unwrap() - 0.05).abs() < 1e-12);
        // A floor ray meets the mesh's obstacles too.
        assert!((w.dynamics.floor_ray([0.5, 0.0, 0.05], [1.0, 0.0, 0.0], 0.2).unwrap() - 0.1).abs() < 1e-12);
        // Driving straight, the bumper meets the mesh wall at 0.6 m, where
        // the grid has open floor.
        let mut now = 0;
        let events = steps(&mut w, &mut now, 1200, [0.5, 0.5]);
        let bumps = channel(&events, |s| match s {
            Signal::Bumper { closed, .. } => Some(*closed),
            _ => None,
        });
        assert!(bumps.iter().any(|b| b.1), "no bumper contact");
        let s = w.dynamics.state();
        assert!(s.axle[0] < 0.6 - 0.15 && s.axle[0] > 0.6 - 0.25, "{:?}", s.axle);
        assert!(s.touching);
    }

    #[test]
    fn a_relief_over_a_mesh_floor_is_felt_as_over_the_grid_floor() {
        let grid = "A".repeat(80 * 40);
        let start = [0.5, 1.0, 0.0];
        let rug = r#"<rug x="1.3" y=".5" width="1.5" height="1" rise=".007" edge=".025" texture=".0014"/>"#;
        let tile = r#"<tiles zones="A" x=".3" y="0" dx=".6" dy=".6" depth=".00006" span=".018" stagger="0"/>"#;
        let run = |mesh: bool, elements: &str| {
            let mut r = Rig::new();
            r.w.noise = imu_noise(false, false);
            let scan = lidar::Lidar::new(80, 40, 0.05, &grid, start, 0, [0.; 3]).unwrap();
            let xml = format!(r#"<surface width="80" height="40" cell=".05">{elements}</surface>"#);
            let relief = Arc::new(Surface::parse(&xml, 80, 40, 0.05, &grid, start).unwrap());
            let floor = mesh.then(|| {
                let rows = [[0., 0., 0., 4., 0., 0., 4., 2., 0.], [0., 0., 0., 4., 2., 0., 0., 2., 0.]];
                Arc::new(MeshScene::new(patch(&rows), None, None))
            });
            let scan = scan.attach_ground(Some(Arc::new(Ground { mesh: floor, relief: Some(relief.clone()), regions: Vec::new() }))).unwrap();
            r.w.handle(Request::LoadLidar(Box::new(scan)));
            r.run_duty(0.5, [0.; 2]);
            r.run_pi(5., 0.305, 0.);
            // A floor ray down onto the rug, 0.2 m off the robot's path.
            let at = [1.0, 0.3];
            let ray = r.w.dynamics.floor_ray([at[0], at[1], 0.05], [0., 0., -1.], 0.1).unwrap();
            (r.w.dynamics.state().origin[2], r.samples, 0.05 - ray - relief.profile(at[0], at[1])[0])
        };
        let (grid_flat, _, _) = run(false, "");
        let (mesh_flat, mesh_samples, _) = run(true, "");
        let (grid_rug, _, grid_ray) = run(false, rug);
        let (mesh_rug, rug_samples, mesh_ray) = run(true, rug);
        let (_, tile_samples, _) = run(true, tile);
        println!("rise on the rug: grid {:.6} m, mesh {:.6} m", grid_rug - grid_flat, mesh_rug - mesh_flat);
        // The rug lifts the robot by about its 7 mm over either floor, and a
        // floor ray meets its surface.
        assert!(grid_rug - grid_flat > 0.004 && mesh_rug - mesh_flat > 0.004);
        assert!(((grid_rug - grid_flat) - (mesh_rug - mesh_flat)).abs() < 0.001);
        assert!(grid_ray.abs() < 1e-9 && mesh_ray.abs() < 1e-9, "{grid_ray} {mesh_ray}");
        // Over the mesh too, the relief reaches the IMU words.
        for series in [&rug_samples, &tile_samples] {
            assert!(series[120..].iter().zip(&mesh_samples[120..]).any(|(a, b)| a.raw.1[2] != b.raw.1[2]));
        }
    }

    // ── floor regions ───────────────────────────────────────────────

    /// The rug ahead of the robot, the robot at (1, 2) heading +X: map
    /// metres `[x0, y0, x1, y1]`.
    const RUG: [f64; 4] = [1.2, 1.0, 2.2, 3.0];

    /// A 4 m room whose mesh floor carries rigid 7 mm slabs with square
    /// edges (`[x0, y0, x1, y1]`, map metres), the robot at (1, 2) heading
    /// +X, and a surface file of the elements `regions`, loaded as a scene
    /// loads it.
    fn slab_room(slabs: &[[f64; 4]], regions: &str) -> lidar::Lidar {
        use crate::dynamics::rug_rig::{prism, rug_profile};
        let grid = room(80, 80);
        let start = [1.0, 2.0, 0.0];
        let mut floor = crate::mesh_scene::tests::square(4.0, 0.0).to_vec();
        for &[x0, y0, x1, y1] in slabs {
            let half = (y1 - y0) / 2.0;
            prism(&mut floor, [x0, y0 + half], 0.0, &rug_profile(0.007, x1 - x0, 0.0), [-half, half]);
        }
        let mesh = MeshScene::new(patch(&floor), None, None);
        let xml = format!(r#"<surface width="80" height="80" cell=".05">{regions}</surface>"#);
        let surface = Surface::parse(&xml, 80, 80, 0.05, &grid, start).unwrap();
        let regions = Ground::resolve_regions(&mesh, &surface.regions, &robot::active().model.floor_friction).unwrap();
        let ground = Ground { mesh: Some(Arc::new(mesh)), relief: None, regions };
        let scan = lidar::Lidar::new(80, 80, 0.05, &grid, start, 0, [0.0; 3]).unwrap().with_sensor(robot::active().scanner());
        scan.attach_ground(Some(Arc::new(ground))).unwrap()
    }

    /// A region of `surface` on the slab `[x0, y0, x1, y1]`, drawn by its edges.
    fn region(surface: &str, [x0, y0, x1, y1]: [f64; 4]) -> String {
        format!(r#"<region surface="{surface}" x="{x0}" y="{y0}" width="{}" height="{}"/>"#, x1 - x0, y1 - y0)
    }

    /// The robot in `scan`, at rest for 0.5 s, then driven straight at
    /// 0.06 m/s on both wheels for `seconds`: every step's axle, height,
    /// attitude and wheel speeds, and the rig.
    fn drive_straight(scan: lidar::Lidar, seconds: f64) -> (Vec<[f64; 8]>, Rig) {
        let mut r = Rig::new();
        r.w.noise = imu_noise(false, false);
        r.w.handle(Request::LoadLidar(Box::new(scan)));
        r.run_duty(0.5, [0.0; 2]);
        let mut trace = Vec::new();
        for _ in 0..(seconds / 0.0025).round() as usize {
            r.run_pi(0.0025, 0.06, 0.0);
            let s = r.w.dynamics.state();
            let [roll, pitch, yaw] = s.attitude;
            trace.push([s.axle[0], s.axle[1], s.origin[2], roll, pitch, yaw, s.wheels[0].speed, s.wheels[1].speed]);
        }
        (trace, r)
    }

    #[test]
    fn a_robot_held_at_a_rug_edge_climbs_when_the_rug_is_carpet() {
        // A 35 mm tyre on a 7 mm corner needs μ ≥ 0.75 to climb at walking
        // pace without momentum. On the floor's laminate (the model's first
        // surface, 0.70) both drive wheels slip on the corner; with the rug
        // declared the model's low-pile carpet (0.88, static) the robot gets
        // up and carries on.
        let (held, _) = drive_straight(slab_room(&[RUG], ""), 8.0);
        let [end, _, z, ..] = *held.last().unwrap();
        assert!(end < 0.2 - 0.015 && z < 0.001, "held at the edge: axle x {end:.3} z {z:.4}");
        assert!(held[held.len() - 1200..].iter().all(|r| (r[0] - end).abs() < 0.002), "and stays there");
        let (up, _) = drive_straight(slab_room(&[RUG], &region("low_pile_carpet", RUG)), 8.0);
        let [end, _, z, ..] = *up.last().unwrap();
        assert!(end > 0.45 && (z - 0.007).abs() < 0.001, "on the rug: axle x {end:.3} z {z:.4}");
    }

    #[test]
    fn a_floor_region_acts_inside_its_outline_only() {
        // Six seconds towards the rug, the drive wheels on its corner from
        // about 3.5 s: a carpet region on another slab off the path, or the
        // rug declared the floor's own surface, leave the run as it is
        // without regions, step for step; the rug declared carpet does not.
        let away = [3.2, 0.1, 3.7, 0.6];
        let (plain, _) = drive_straight(slab_room(&[RUG, away], ""), 6.0);
        let (beside, _) = drive_straight(slab_room(&[RUG, away], &region("low_pile_carpet", away)), 6.0);
        assert!(plain == beside, "a region away from the robot changes nothing");
        let (laminate, _) = drive_straight(slab_room(&[RUG, away], &region("laminate_wood", RUG)), 6.0);
        assert!(plain == laminate, "a region of the floor's own surface changes nothing");
        let (carpet, _) = drive_straight(slab_room(&[RUG, away], &region("low_pile_carpet", RUG)), 6.0);
        let first = plain.iter().zip(&carpet).position(|(a, b)| a != b).expect("the rug's own surface acts");
        assert!(plain[first][0] > 0.15, "first apart with the wheels at the rug: axle x {:.3}", plain[first][0]);
    }

    #[test]
    fn the_floor_sensors_read_the_same_on_a_floor_region() {
        // Standing on a slab of carpet: the floor sensors see the mesh
        // floor as without the region. The floor collider is not marked as
        // a floor that carries a relief, whose rays would look for the
        // relief instead.
        let under = [0.5, 1.5, 1.5, 2.5];
        let (_, plain) = drive_straight(slab_room(&[under], ""), 0.0);
        let (_, carpet) = drive_straight(slab_room(&[under], &region("low_pile_carpet", under)), 0.0);
        assert_eq!(plain.w.missing, 0, "floor under every sensor");
        assert_eq!(plain.w.missing, carpet.w.missing);
        assert_eq!(plain.w.reading.floor, carpet.w.reading.floor);
        for w in [&plain.w, &carpet.w] {
            // World z = 0 is the slab's top under the robot.
            let down = |x: f64| w.dynamics.floor_ray([x, 0.0, 0.05], [0.0, 0.0, -1.0], 0.2).unwrap();
            assert!((down(0.3) - 0.05).abs() < 1e-9 && (down(0.8) - 0.057).abs() < 1e-9, "{} {}", down(0.3), down(0.8));
        }
    }

    #[test]
    fn standing_still_the_imu_words_hold_on_the_default_and_a_mesh_floor() {
        // The narrow treads rock a standing robot a little (`dynamics`:
        // 5e-5 rad/s on the default floor). Over 2 s at rest, after 1 s of
        // settling, the gyroscope's words do not move and the
        // accelerometer's by at most 2 counts, on the default floor or on a
        // mesh floor, which keeps the shoulders' contact pairs.
        for mesh in [false, true] {
            let mut r = Rig::new();
            r.w.noise = imu_noise(false, false);
            if mesh {
                let (w, h, cell) = (200, 120, 0.05);
                let start = [2.0, 3.0, 0.0];
                let scan = lidar::Lidar::new(w, h, cell, &".".repeat(w * h), start, 0, [0.0; 3]).unwrap();
                let floor = MeshScene::new(patch(&crate::mesh_scene::tests::square(10.0, 0.0)), None, None);
                let ground = Ground { mesh: Some(Arc::new(floor)), relief: None, regions: Vec::new() };
                r.w.handle(Request::LoadLidar(Box::new(scan.attach_ground(Some(Arc::new(ground))).unwrap())));
            }
            r.run_duty(1.0, [0.0; 2]);
            let from = r.samples.len();
            let mut peak = [0.0_f64; 3];
            for _ in 0..800 {
                r.run_duty(0.0025, [0.0; 2]);
                for (p, w) in peak.iter_mut().zip(r.w.dynamics.state().angular_velocity) {
                    *p = p.max(w.abs());
                }
            }
            let samples = &r.samples[from..];
            let spread = |word: fn(&Sample) -> [i16; 3]| -> [i32; 3] {
                std::array::from_fn(|i| {
                    let values = samples.iter().map(|s| i32::from(word(s)[i]));
                    values.clone().max().unwrap() - values.min().unwrap()
                })
            };
            let (gyro, accel) = (spread(|s| s.raw.0), spread(|s| s.raw.1));
            println!(
                "{}: chassis up to {:.1e} {:.1e} {:.1e} rad/s over {} samples; gyroscope words move by {gyro:?}, \
                 accelerometer words by {accel:?} counts; last {:?}",
                if mesh { "mesh floor" } else { "default floor" },
                peak[0],
                peak[1],
                peak[2],
                samples.len(),
                samples.last().unwrap().raw
            );
            assert!(peak.iter().all(|w| *w < 1e-4), "{peak:?}");
            assert_eq!(gyro, [0; 3]);
            assert!(accel.iter().all(|a| *a <= 2), "{accel:?}");
        }
    }

    mod default_scene {
        include!("default_scene.rs");
    }
    mod mesh_probe {
        include!("mesh_probe.rs");
    }

    mod step_probe {
        include!("step_probe.rs");
    }

    mod wheel_probe {
        include!("wheel_probe.rs");
    }

    #[test]
    #[ignore = "reads a local surface probe description"]
    fn surface_probe() {
        // `S50_PROBE` names a directory with `grid` (raw, no newline),
        // `surface.xml` and `routes`: NAME W H CELL X Y YAW SECONDS AX AY BX
        // BY per line. Paired CSV files, without and with the surface, go
        // to the same directory.
        let path = std::path::PathBuf::from(std::env::var_os("S50_PROBE").unwrap());
        let grid = std::fs::read_to_string(path.join("grid")).unwrap();
        let routes = std::fs::read_to_string(path.join("routes")).unwrap();
        for row in routes.lines() {
            let (name, spec) = row.split_once(' ').unwrap();
            let v: Vec<f64> = spec.split_whitespace().map(|s| s.parse().unwrap()).collect();
            for active in [false, true] {
                let mut r = Rig::new();
                r.sample_stride = 8;
                r.w.noise = imu_noise(false, false);
                let mut scan =
                    lidar::Lidar::new(v[0] as usize, v[1] as usize, v[2], &grid, [v[3], v[4], v[5]], 0, [0.; 3]).unwrap();
                if active {
                    let ground = crate::ground::GroundSpec { surface: Some(path.join("surface.xml")), ..Default::default() };
                    scan = scan.with_ground(&ground).unwrap();
                }
                r.w.handle(Request::LoadLidar(Box::new(scan)));
                r.w.handle(Request::SetEdge(Some([v[7], v[8], v[9], v[10]])));
                r.run_duty(0.5, [0.; 2]);
                let mut csv = String::from("time,x,y,z,az,gx,gy,raw_z,cliff,contact,rim_l,rim_r,slip_l,slip_r,bumper,yaw\n");
                for i in 0..(v[6] * 50.) as usize {
                    r.run_pi(0.02, 0.305, 0.);
                    let s = r.w.dynamics.state();
                    let a = r.samples.last().unwrap();
                    let (sn, cs) = v[5].sin_cos();
                    let [u, b, z] = s.axle;
                    csv.push_str(&format!(
                        "{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}\n",
                        i as f64 / 50.,
                        v[3] + cs * u - sn * b,
                        v[4] + sn * u + cs * b,
                        z,
                        a.accel[2],
                        a.gyro[0],
                        a.gyro[1],
                        a.raw.1[2],
                        r.w.missing,
                        s.touching,
                        r.rim()[0],
                        r.rim()[1],
                        s.wheels[0].slipping,
                        s.wheels[1].slipping,
                        -s.bumper,
                        s.attitude[2] + v[5]
                    ));
                }
                std::fs::write(path.join(format!("{name}-{active}.csv")), csv).unwrap();
            }
        }
    }

    /// FNV-1a over the bits of every sample.
    fn fingerprint(samples: &[Sample]) -> u64 {
        let mut hash = 0xCBF2_9CE4_8422_2325u64;
        let mut eat = |bytes: &[u8]| {
            for b in bytes {
                hash = (hash ^ u64::from(*b)).wrapping_mul(0x0000_0100_0000_01B3);
            }
        };
        for s in samples {
            s.raw.0.iter().chain(&s.raw.1).for_each(|w| eat(&w.to_le_bytes()));
            s.accel.iter().chain(&s.gyro).for_each(|v| eat(&v.to_bits().to_le_bytes()));
        }
        hash
    }

    /// A drive with every phase the IMU sees: rest, acceleration, a
    /// straight line, an arc, a reversal and a stop.
    fn drive(rig: &mut Rig) {
        rig.run_duty(0.5, [0.0; 2]);
        rig.run_pi(2.0, 0.3, 0.0);
        rig.run_pi(2.0, 0.3, 0.05);
        rig.run_duty(1.0, [-0.6, -0.6]);
        rig.run_duty(1.0, [0.0; 2]);
    }

    /// The S50's IMU figures with noise and vibration switched on or off, as
    /// a copy of the model file with the two flags edited would have them.
    fn imu_noise(noise: bool, vibration: bool) -> imu::Noise {
        let mut figures = robot::active().model.sensors.iter().find_map(|s| s.imu).unwrap();
        figures.noise_enabled = noise;
        figures.vibration.enabled = vibration;
        imu::Noise::new(Some(figures), 0x5EED)
    }

    /// Share of comparisons with the sample four before (40 ms) in which
    /// every accelerometer axis differs by at most the firmware's 25 mg.
    fn share_within_25_mg(samples: &[Sample]) -> f64 {
        let mg = |a: i16, b: i16| f64::from((i32::from(a) - i32::from(b)).abs()) * 1000.0 / 16384.0;
        let pairs = samples.len() - 4;
        let quiet = (4..samples.len())
            .filter(|n| (0..3).all(|i| mg(samples[*n].raw.1[i], samples[n - 4].raw.1[i]) <= 25.0))
            .count();
        quiet as f64 / pairs as f64
    }

    #[test]
    #[cfg_attr(
        debug_assertions,
        ignore = "fixture recorded with the release profile: unoptimised builds differ in the last printed digit (sin_cos is lowered differently); run with --release"
    )]
    fn imu_with_the_shipped_model_matches_the_sequence_recorded_before_the_noise_work() {
        // Recorded on 6c73859, before the noise became a function of the
        // tick and the vibration existed.
        let mut rig = Rig::new();
        drive(&mut rig);
        assert_eq!(rig.samples.len(), 650);
        let raw: Vec<_> = rig.samples.iter().skip(60).step_by(37).take(6).map(|s| s.raw).collect();
        assert_eq!(
            raw,
            [
                ([0, -68, 0], [1746, 0, 16401]),
                ([0, -5, 0], [234, 0, 16383]),
                ([0, 0, 0], [21, 0, 16383]),
                ([0, 0, 0], [-6, 0, 16384]),
                ([0, 0, 0], [-9, 0, 16384]),
                ([0, 0, 0], [-9, 0, 16384]),
            ]
        );
        // The fingerprint includes raw f64 bits. MSVC's release math differs
        // in low bits. This value comes from the original, unported physics
        // on x64 Windows. The raw sensor words above are common to both.
        let expected = if cfg!(all(target_arch = "x86_64", target_os = "windows", target_env = "msvc")) {
            0xbd12_d507_cebd_be65
        } else if cfg!(all(target_arch = "x86_64", target_os = "linux", target_env = "gnu")) {
            // Fedora x86_64, measured on the original engine, same raw IMU words.
            0x293d_063a_d3a4_aaac
        } else {
            0x16e0_7208_7e2f_7f39
        };
        assert_eq!(fingerprint(&rig.samples), expected);
        // Switching the parts on and off again does not leave a trace.
        let mut rig = Rig::new();
        rig.w.noise = imu_noise(false, false);
        drive(&mut rig);
        assert_eq!(fingerprint(&rig.samples), expected);
    }

    #[test]
    fn imu_vibration_repeats_whatever_else_is_asked() {
        let run = |busy: bool| {
            let mut rig = Rig::new();
            rig.busy = busy;
            rig.w.noise = imu_noise(true, true);
            drive(&mut rig);
            rig.samples
        };
        let (a, b, busy) = (run(false), run(false), run(true));
        assert_eq!(a, b, "two runs");
        assert_eq!(a, busy, "questions in between");
        assert_ne!(fingerprint(&a), 0x16e0_7208_7e2f_7f39);
    }

    #[test]
    fn imu_vibration_breaks_the_firmwares_rest_test_only_while_the_drive_runs() {
        // Active, 100 mg: almost no 40 ms comparison within 25 mg on all axes.
        let mut rig = Rig::new();
        rig.w.noise = imu_noise(false, true);
        rig.run_pi(3.0, 0.3, 0.0);
        let from = rig.samples.len();
        rig.run_pi(20.0, 0.3, 0.0);
        let active = share_within_25_mg(&rig.samples[from..]);
        // At rest, 2 mg: nearly all.
        let mut rig = Rig::new();
        rig.w.noise = imu_noise(false, true);
        rig.run_duty(1.0, [0.0; 2]);
        let from = rig.samples.len();
        rig.run_duty(20.0, [0.0; 2]);
        let rest = share_within_25_mg(&rig.samples[from..]);
        println!("comparisons within 25 mg: driving {:.3} %, at rest {:.3} %", active * 100.0, rest * 100.0);
        assert!(active < 0.01, "{active}");
        assert!(rest > 0.95, "{rest}");
        // Without the vibration the same drive passes the test every time.
        let mut rig = Rig::new();
        rig.run_pi(3.0, 0.3, 0.0);
        let from = rig.samples.len();
        rig.run_pi(20.0, 0.3, 0.0);
        assert_eq!(share_within_25_mg(&rig.samples[from..]), 1.0);
    }

    #[test]
    fn a_wheel_still_turning_after_the_duty_is_cut_counts_as_active() {
        let mut rig = Rig::new();
        rig.w.noise = imu_noise(false, true);
        rig.run_pi(3.0, 0.3, 0.0);
        // Duty zero from here: the wheels coast down.
        let step = rig.samples.len();
        rig.run_duty(0.05, [0.0; 2]);
        let span = rig.w.span.as_ref().unwrap();
        assert!(span.duty == [0.0; 2] && span.wheels.iter().any(|v| v.abs() > imu::DRIVE_TURNING), "{:?}", span.wheels);
        assert!(imu::Activity::of_drive(span.duty, span.wheels).any());
        assert!(step < rig.samples.len());
        rig.run_duty(5.0, [0.0; 2]);
        let span = rig.w.span.as_ref().unwrap();
        assert!(!imu::Activity::of_drive(span.duty, span.wheels).any(), "{:?}", span.wheels);
    }

    // ── Request::Tick ──

    /// The instants a 1 ms control loop talks to the worker in `ms`
    /// milliseconds, with the duty of each millisecond: the start of every
    /// millisecond, and a boundary that falls inside one.
    fn instants(duty: impl Fn(u64) -> [f64; 2], ms: u64) -> Vec<(u64, [f64; 2])> {
        let mut out = Vec::new();
        for m in 0..ms {
            let tick = m * 72_000;
            out.push((tick, duty(m)));
            let boundary = tick.next_multiple_of(SPAN);
            if boundary > tick && boundary < tick + 72_000 {
                out.push((boundary, duty(m)));
            }
        }
        out
    }

    /// 3 s: forward into the east wall, a reversal, then a turn.
    fn schedule(m: u64) -> [f64; 2] {
        match m {
            0..=39 => [0.0; 2],
            40..=1499 => [0.8, 0.8],
            1500..=2099 => [-0.5, -0.5],
            _ => [0.6, -0.3],
        }
    }

    /// What one tick leaves behind, as text that is equal when the bits are.
    fn tick_state(r: &TickReply) -> String {
        format!("{r:?}")
    }

    #[test]
    fn tick_gives_the_physics_of_the_separate_requests_bit_for_bit() {
        let start = [3.4, 2.0, 0.0];
        let (mut one, mut six) = (in_room(start), in_room(start));
        let (mut a, mut b) = (Vec::new(), Vec::new());
        let (mut edges, mut rays, mut samples, mut presses) = (0, 0, 0, 0);
        for (n, (now, duty)) in instants(schedule, 3000).into_iter().enumerate() {
            let imu = n % 4 == 1;
            let illuminated = n % 7 != 0;
            let Reply::Tick(r) = one.handle(Request::Tick { now, duty, illuminated, imu }) else { panic!() };
            // The same, one request each.
            let boundary = six.span.as_ref().map_or(true, |s| now >= s.path.start + SPAN);
            let events = if boundary {
                let Reply::Step(s) = six.handle(Request::Step { supply_v: None, now, duty, illuminated }) else { panic!() };
                s.events
            } else {
                Vec::new()
            };
            let Reply::Observation { pose, rays: seen, .. } = six.handle(Request::Observe(now)) else { panic!() };
            let sample = imu.then(|| {
                let Reply::Imu { raw, accel, gyro } = six.handle(Request::Imu) else { panic!() };
                (raw, accel, gyro)
            });
            let Reply::Snapshot(snap) = six.handle(Request::Snapshot) else { panic!() };
            let want = TickReply {
                captured: None,
                stimuli: Stimuli { events },
                imu: sample,
                pose: snap.pose,
                z: snap.z,
                roll: snap.roll,
                pitch: snap.pitch,
                scene_pose: pose,
                wheels: snap.wheels,
                pulses: snap.pulses,
                contact: snap.contact,
                bumper: snap.bumper,
                cliff: snap.cliff,
                compression: snap.compression,
                rays: seen,
            };
            edges += want.stimuli.events.len();
            rays += want.rays.len();
            samples += usize::from(want.imu.is_some());
            presses += usize::from(want.bumper != 0);
            a.push(tick_state(&r));
            b.push(tick_state(&want));
        }
        // The run has something to compare: edges, rays, samples, a bumper
        // press, and a reversal.
        assert!(edges > 500 && rays > 700 && samples > 800 && presses > 100, "{edges} {rays} {samples} {presses}");
        let first = a.iter().zip(&b).position(|(x, y)| x != y);
        assert_eq!(first, None, "{:?}\n{:?}", first.map(|i| &a[i]), first.map(|i| &b[i]));
        assert_eq!(a.len(), b.len());
        // Where the robot ended up is the same too, bit for bit.
        assert_eq!(format!("{:?}", one.body()), format!("{:?}", six.body()));
        let last = &a[a.len() - 1];
        assert!(last.contains("scene_pose: Some"), "{last}");
    }

    #[test]
    fn tick_between_boundaries_only_observes_and_off_schedule_is_refused() {
        let mut w = in_room([2.0, 2.0, 0.0]);
        let Reply::Tick(first) = w.handle(Request::Tick { now: 0, duty: [0.5; 2], illuminated: true, imu: false }) else {
            panic!()
        };
        assert!(first.imu.is_none());
        // Inside the span: no step, whatever duty is given.
        let before = w.path().to;
        let Reply::Tick(inside) = w.handle(Request::Tick { now: 72_000, duty: [-1.0; 2], illuminated: false, imu: true }) else {
            panic!()
        };
        assert!(inside.stimuli.events.is_empty() && inside.imu.is_some());
        assert_eq!(w.path().to, before);
        assert!(w.illuminated);
        let Reply::Tick(at_end) = w.handle(Request::Tick { now: SPAN, duty: [0.5; 2], illuminated: true, imu: false }) else {
            panic!()
        };
        assert!(at_end.pose[0] > inside.pose[0]);
        // Skipping a boundary is the schedule error `Step` reports.
        let skipped = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            w.handle(Request::Tick { now: 3 * SPAN, duty: [0.5; 2], illuminated: true, imu: false });
        }));
        assert!(skipped.is_err());
    }

    /// Cost of a control tick: the six separate requests against one
    /// `Tick`, in the worker alone and through the channel pair. Run with
    /// `cargo test --release -p sim-core --lib tick_cost -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn tick_cost() {
        use std::time::Instant;
        let start = [3.4, 2.0, 0.0];
        let work = instants(schedule, 3000);
        let scan = || {
            lidar::Lidar::new(80, 80, 0.05, &room(80, 80), start, 0, [0.0; 3])
                .unwrap()
                .with_sensor(robot::active().scanner())
        };
        // Six requests: step at a boundary, flush, observe, IMU, snapshot, clear.
        let separate = |send: &mut dyn FnMut(Request) -> Reply| {
            for (n, (now, duty)) in work.iter().enumerate() {
                if *now % SPAN == 0 {
                    send(Request::Step { supply_v: None, now: *now, duty: *duty, illuminated: true });
                }
                send(Request::LidarFlush(*now));
                send(Request::Observe(*now));
                if n % 4 == 1 {
                    send(Request::Imu);
                }
                send(Request::Snapshot);
                send(Request::LidarClearDelta);
            }
        };
        let batched = |send: &mut dyn FnMut(Request) -> Reply| {
            for (n, (now, duty)) in work.iter().enumerate() {
                send(Request::Tick { now: *now, duty: *duty, illuminated: true, imu: n % 4 == 1 });
            }
        };
        let requests = |flow: &dyn Fn(&mut dyn FnMut(Request) -> Reply)| {
            let mut count = 0;
            flow(&mut |r| {
                count += 1;
                { let _ = r; Reply::Ok }
            });
            count
        };
        println!(
            "{} instants; requests: separate {}, tick {}",
            work.len(),
            requests(&separate),
            requests(&batched)
        );
        for round in 0..3 {
            let mut times = Vec::new();
            for batch in [false, true] {
                // In the worker alone: the handler called directly.
                let mut w = Worker::new();
                w.handle(Request::LoadLidar(Box::new(scan())));
                let began = Instant::now();
                let mut call = |r| w.handle(r);
                if batch { batched(&mut call) } else { separate(&mut call) }
                let direct = began.elapsed();
                // Through the thread: every request a hand-off.
                let handle = PhysicsHandle::new();
                handle.send(Request::LoadLidar(Box::new(scan())));
                let began = Instant::now();
                let mut call = |r| handle.send(r);
                if batch { batched(&mut call) } else { separate(&mut call) }
                times.push((direct, began.elapsed()));
            }
            let per = |d: std::time::Duration| d.as_secs_f64() * 1e6 / work.len() as f64;
            println!(
                "round {round}: worker alone: separate {:.1} µs, tick {:.1} µs per instant; through the channels: separate {:.1} µs, tick {:.1} µs",
                per(times[0].0), per(times[1].0), per(times[0].1), per(times[1].1)
            );
        }
    }

    #[test]
    fn a_lifted_robot_hangs_level_and_stands_again_where_it_is_put() {
        let mut w = in_room([1.0, 1.0, 0.0]);
        let mut now = 0;
        steps(&mut w, &mut now, 40, [0.3, 0.3]);
        w.handle(Request::Disturb(crate::disturb::Disturbance::Lift(true)));
        steps(&mut w, &mut now, 800, [0.3, 0.3]);
        let s = *w.dynamics.state();
        assert_eq!(w.touch.wheel_drop, [true; 2]);
        assert!((s.axle[2] - LIFT_HEIGHT).abs() < 0.02, "{:?}", s.axle);
        assert!(s.attitude[0].abs() < 0.05 && s.attitude[1].abs() < 0.05, "{:?}", s.attitude);
        w.handle(Request::Disturb(crate::disturb::Disturbance::Place([2.0, 1.5, 1.0])));
        steps(&mut w, &mut now, 400, [0.0, 0.0]);
        let pose = w.lidar.as_ref().unwrap().to_scene(w.body().pose);
        assert!((pose[0] - 2.0).hypot(pose[1] - 1.5) < 0.02 && (pose[2] - 1.0).abs() < 0.05, "{pose:?}");
        assert_eq!(w.touch.wheel_drop, [false; 2]);
    }

}
