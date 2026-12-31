// SPDX-License-Identifier: Apache-2.0
//! Robot descriptions. One SDF 1.9 file per robot in `robots/` is the source of
//! truth: links with their inertia, joints with their springs and motor
//! limits, sensors, and `sim:` elements for what SDF has no place for. The
//! model frame is the geometric centre of the shell at floor level, +X
//! forward, +Y left, +Z up.
//!
//! [`Model`] keeps the full description for the 3D dynamics. [`Robot`]
//! adds the few figures the rest of the engine reads directly, expressed
//! relative to the drive axle.
//!
//! All models in `robots/` are built in; the Roborock S50 is the
//! default. Every session and bench has its own model; see [`resolve_value`].

use crate::{sensors::lidar, session::Removable};
use roxmltree::{Document, Node};
use std::path::Path;
#[cfg(test)]
use std::sync::OnceLock;

mod board_names;
mod choices;
pub(crate) mod format;
mod geometry;
pub(crate) mod include;
pub(crate) mod mesh_file;
pub(crate) mod mesh_from_shapes;
mod sdf;
mod selection;
pub(crate) use board_names::board_names;
pub use choices::*;
pub use selection::*;

#[cfg(test)]
const BUILT_IN: &str = include_str!("../../../../robots/s50/robot.sdf");

#[derive(Clone, Debug)]
pub struct Robot {
    pub name: String,
    /// Rim travel per encoder pulse of the left drive wheel, m: the unit of
    /// the firmware's speed command.
    pub pitch: f64,
    /// Radius of the circular shell with its bumper released, m, and its
    /// centre ahead of the axle midpoint.
    pub radius: f64,
    pub shell_x: f64,
    /// How far ahead of the axle the two charging contacts are, m.
    pub contacts_ahead_m: Option<f64>,
    /// The fastest the maker's firmware drives: m/s forward and rad/s of turn.
    pub drive_limits: Option<[f64; 2]>,
    /// Distance between the two tyre planes, m.
    pub track: f64,
    /// Floor sensor centres relative to the axle, in model order.
    pub cliff: Vec<[f64; 2]>,
    /// Absent on robots without a laser turret.
    pub lidar: Option<lidar::Sensor>,
    /// Opaque supports fixed to the chassis, independent of scanner spin.
    pub(crate) cap: lidar::Cover,
    /// What the scanner makes of each finish of a scene it has figures for.
    pub(crate) finishes: Vec<lidar::Answer>,
    /// Current sense and fan tachometer, only on boards that specify them.
    pub motor_feedback: Option<MotorFeedback>,
    /// Board contacts for the two suspension joints, scanner cap and bin.
    pub switches: Option<Switches>,
    /// `sim:mop_module` says that the mop is on the robot.
    pub(crate) mop_attached: bool,
    pub(crate) charging: Option<crate::dock::RobotSide>,
    /// `sim:station`: the text of the built-in station that is the robot's
    /// own. It stands wherever a scene stands a station, and a session starts
    /// with the robot seated on it.
    pub(crate) station: Option<&'static str>,
    /// `sim:board`: the built-in class the wiring fits.
    pub board: Option<String>,
    /// `sim:processors`, in the file's order.
    pub processors: Vec<ProcessorSpec>,
    /// The figures of the S50's charging circuit, on its board only.
    pub(crate) power_circuit:
        Option<crate::robot_classes::roborock_s50::wiring::power::PowerCircuit>,
    /// `sim:circuits`: the parts beside a processor, each with its slot.
    pub circuits: Vec<(String, sweepersim_worker_link::circuit::Circuit)>,
    /// `sim:wires`: where each signal of the board meets a processor.
    pub wires: std::collections::BTreeMap<String, Wire>,
    /// Whether emulated and library processors may never be mixed; `None`
    /// when the file says it is unknown.
    pub tightly_coupled: Option<bool>,
    /// The full mechanical model.
    pub model: Model,
}

impl Robot {
    /// Whether the description says where its panel keys are. One that says
    /// nothing gets all three as the software's stand-ins.
    pub(crate) fn keys_on_robot(&self) -> bool {
        ["key_start", "key_home", "key_spot"]
            .iter()
            .any(|wire| self.wires.contains_key(*wire))
    }

    /// The panel keys it has, of `start`, `dock` and `spot`: those its board
    /// wires, and all three for a description that wires none.
    pub(crate) fn buttons(&self) -> Vec<&'static str> {
        let keys = [
            ("start", "key_start"),
            ("dock", "key_home"),
            ("spot", "key_spot"),
        ];
        let wired: Vec<_> = keys
            .iter()
            .filter(|(_, wire)| self.wires.contains_key(*wire))
            .map(|k| k.0)
            .collect();
        if wired.is_empty() {
            keys.map(|key| key.0).to_vec()
        } else {
            wired
        }
    }
}

/// One `sim:wire`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Wire {
    /// `processor:place`.
    pub at: String,
    /// Which level means the signal's sense, where it has one.
    pub active_high: Option<bool>,
}

/// One `sim:processor`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ProcessorSpec {
    /// The slot: what sessions, events and recordings call this processor.
    pub name: String,
    pub chip: String,
    pub role: Role,
    /// The description says that it runs Linux.
    pub linux: bool,
}

/// Whether one processor drives the wheels for another that navigates, or does
/// both itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Topology {
    Distributed,
    Direct,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    Motion,
    Navigation,
    /// One processor that navigates and drives the wheels.
    Both,
    Neither,
}

impl ProcessorSpec {
    pub fn navigates(&self) -> bool {
        matches!(self.role, Role::Navigation | Role::Both)
    }
}

impl Robot {
    /// Whether the robot has `part` with a switch that tells of it.
    pub(crate) fn has_removable(&self, part: Removable) -> bool {
        self.wires.contains_key(part.signal())
            || part == Removable::DustBin && self.switches.is_some()
    }

    pub(crate) fn removable_parts(&self) -> impl Iterator<Item = Removable> + '_ {
        Removable::ALL
            .into_iter()
            .filter(|&part| self.has_removable(part))
    }

    /// The bin is in; the mop's parts are on where the description says so.
    pub(crate) fn fitted_at_start(&self, part: Removable) -> bool {
        part == Removable::DustBin || self.mop_attached
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Switches {
    /// Optional board revision straps, sampled before board-ready.
    pub revision: Option<u8>,
}

/// Effective DC motor and reduction gear, with angular velocity and torque
/// at the wheel axle. Both wheels share constants but rotate independently.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelMotor {
    pub resistance_ohm: f64,
    pub back_emf_v_per_rad_s: f64,
    pub torque_nm_per_a: f64,
    pub reference_v: f64,
}

impl WheelMotor {
    /// Signed winding current at the average bridge voltage, in amperes.
    pub fn current(self, duty: f64, supply_v: f64, speed: f64) -> f64 {
        (duty.clamp(-1., 1.) * supply_v - self.back_emf_v_per_rad_s * speed) / self.resistance_ohm
    }
}

#[derive(Clone, Debug)]
pub struct MotorFeedback {
    /// Duty curves in ADC3 order for the fan, main brush and side brush.
    pub counts: [[f64; 2]; 3],
    /// The wheel motors' ADC levels, where the description has no model of them.
    pub wheel_counts: Option<[f64; 2]>,
    pub fan_tach_hz: f64,
    pub current_ma: Option<[f64; 5]>,
    pub cleaning: Option<CleaningDrives>,
}

/// Optional board-specific model. Axle references are the cleaning shafts,
/// so motor inertia and constants include any gearing. All values use SI.
#[derive(Clone, Copy, Debug)]
pub struct CleaningDrives {
    pub reference_v: f64,
    pub inertia: [f64; 3],
    pub stall_a: [f64; 3],
    pub speed: [f64; 3],
    pub pulses_per_turn: f64,
    pub restriction: f64,
    pub drag: [f64; 2],
    pub position: [[f64; 3]; 2],
    pub half_width: f64,
    pub roller_radius: f64,
    pub travel: f64,
    pub sweep: f64,
}

impl Robot {
    /// Who drives the wheels.
    pub fn topology(&self) -> Topology {
        if self.processors.iter().any(|p| p.role == Role::Both) {
            Topology::Direct
        } else {
            Topology::Distributed
        }
    }

    /// Their names, which fault targets and sensor events use.
    pub(crate) fn floor_names(&self) -> Vec<String> {
        self.floor_sensors().map(|s| s.name.clone()).collect()
    }

    /// The floor sensors, in the description's order.
    pub(crate) fn floor_sensors(&self) -> impl Iterator<Item = &Sensor> {
        self.model
            .sensors
            .iter()
            .filter(|s| s.name.starts_with("cliff_"))
    }

    /// The name of the slot with this role.
    pub fn slot(&self, role: Role) -> Option<&str> {
        self.processors
            .iter()
            .find(|p| p.role == role)
            .map(|p| p.name.as_str())
    }

    /// Pose of the shell centre for a given axle pose.
    pub fn shell(&self, [x, y, yaw]: [f64; 3]) -> [f64; 3] {
        let (s, c) = yaw.sin_cos();
        [x + self.shell_x * c, y + self.shell_x * s, yaw]
    }

    /// The scanner fitted to this robot. A robot without one still uses the
    /// scene as its floor plan, but takes no measurements.
    pub fn scanner(&self) -> lidar::Sensor {
        self.lidar.unwrap_or(lidar::Sensor {
            enabled: false,
            ..lidar::Sensor::REFERENCE
        })
    }
}

// ── Frames ──────────────────────────────────────────────────────────

/// Rotation matrix of a pose's roll, pitch and yaw about the fixed X, Y and
/// Z axes in that order: Rz(yaw) · Ry(pitch) · Rx(roll).
pub(crate) fn rotation([_, _, _, roll, pitch, yaw]: [f64; 6]) -> [[f64; 3]; 3] {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
}

fn rotate(m: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2])
}

// ── Full model ──────────────────────────────────────────────────────

/// The mechanical description of a robot as its SDF file gives it. Poses
/// are `[x, y, z, roll, pitch, yaw]`.
#[derive(Clone, Debug, PartialEq)]
pub struct Model {
    pub name: String,
    /// `sim:profile`: the number recordings and the
    /// physics history carry; 0 when the file gives none.
    pub profile: u32,
    /// The first link is the root of the kinematic tree, the chassis.
    pub links: Vec<Link>,
    pub joints: Vec<Joint>,
    pub sensors: Vec<Sensor>,
    /// Bumper shell displacement that closes its switches, m.
    pub bumper_trigger: f64,
    /// `sim:release_displacement`: the displacement below which closed
    /// switches open again, m; the trigger when the file gives none.
    pub bumper_release: f64,
    /// `sim:angular_coverage_rad`: width of the front arc of the shell that
    /// moves with the bumper, centred on +X, rad.
    pub bumper_coverage: f64,
    /// Bearings in the body frame covered by the left and right bumper
    /// switches, rad, about the shell's axis.
    pub bumper_switches: [[f64; 2]; 2],
    /// Suspension height at which the left and right wheel-drop switches
    /// close, m (negative: wheel extended). See [`Travel`].
    pub wheel_drop_trigger: [f64; 2],
    /// Electrical drive model when supplied. Other robots retain joint effort and damping.
    pub wheel_motor: Option<WheelMotor>,
    /// Encoder pulses per revolution of the left and right wheel.
    pub encoder_ticks: [f64; 2],
    /// Odometry update rate of the left and right wheel encoder, Hz.
    pub encoder_rate: [Option<f64>; 2],
    /// Positions of the dock infrared receivers (`sim:receivers`).
    pub dock_receivers: Vec<[f64; 3]>,
    /// None without one, or under an attached mop that covers it.
    pub main_brush: Option<crate::session::MainBrush>,
    /// Left before right.
    pub side_brushes: Vec<crate::session::SideBrush>,
    /// Cap displacement that closes the LDS cap switch, m. Absent on robots
    /// without a laser turret cap.
    pub lds_cap_trigger: Option<f64>,
    /// Named floor surfaces with static and kinetic tyre friction.
    pub floor_friction: Vec<(String, [f64; 2])>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Link {
    pub name: String,
    /// Link frame in the model frame.
    pub pose: [f64; 6],
    pub mass: f64,
    /// Centre of mass and principal axes of inertia in the link frame.
    pub inertial: [f64; 6],
    /// Principal moments of inertia about the centre of mass, kg·m².
    pub inertia: [f64; 3],
    pub collisions: Vec<Collision>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Collision {
    pub name: String,
    /// Shape frame in the link frame. A cylinder's axis is the frame's Z.
    pub pose: [f64; 6],
    pub shape: Shape,
    /// Coulomb friction coefficient, 1 when the file gives none.
    pub mu: f64,
    /// `sim:bearing_offset`: how far from the middle of its width a rolling
    /// cylinder bears on the floor, m, away from the robot's middle; 0 when
    /// the file gives none.
    pub bearing_offset: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    Cylinder { radius: f64, length: f64 },
    Sphere { radius: f64 },
    Box { size: [f64; 3] },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointKind {
    Revolute,
    Prismatic,
    Fixed,
}

/// How a wheel travels on its suspension joint. Everything that speaks of a
/// suspension's height means the axle's height above its place in the model
/// pose, m, and gets it from the joint's coordinate here.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Travel {
    /// A slide: the coordinate is the height.
    Slide,
    /// An arm that turns about a sideways pivot: the coordinate is its angle,
    /// positive lifting the wheel. `reach` is how far the pivot lies from the
    /// axle fore and aft, `rise` how far the axle lies above the pivot.
    Arm { reach: f64, rise: f64 },
}

impl Travel {
    pub fn height(self, coordinate: f64) -> f64 {
        match self {
            Self::Slide => coordinate,
            Self::Arm { reach, rise } => {
                let (sin, cos) = coordinate.sin_cos();
                reach * sin + rise * (cos - 1.0)
            }
        }
    }

    /// The coordinate that puts the wheel at `height`.
    pub fn coordinate(self, height: f64) -> f64 {
        match self {
            Self::Slide => height,
            Self::Arm { reach, rise } => {
                let along = (height + rise) / reach.hypot(rise);
                along.clamp(-1.0, 1.0).asin() - rise.atan2(reach)
            }
        }
    }

    /// Height for each unit of the coordinate, at the model pose.
    pub fn lever(self) -> f64 {
        match self {
            Self::Slide => 1.0,
            Self::Arm { reach, .. } => reach,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Joint {
    pub name: String,
    pub kind: JointKind,
    /// Indices into [`Model::links`].
    pub parent: usize,
    pub child: usize,
    /// Joint origin in the model frame.
    pub origin: [f64; 3],
    /// Unit axis of motion in the model frame; positive motion moves the
    /// child along or about it.
    pub axis: [f64; 3],
    /// Range of motion; absent when a revolute joint turns freely.
    pub limits: Option<[f64; 2]>,
    /// Stall torque or force of a motor, absent on passive joints.
    pub effort: Option<f64>,
    /// No-load speed of a motor.
    pub velocity: Option<f64>,
    /// Viscous coefficient: torque or force per unit of joint speed.
    pub damping: f64,
    /// Dry friction torque or force.
    pub friction: f64,
    /// Spring force `-spring_stiffness × (q - spring_reference)`.
    pub spring_stiffness: f64,
    pub spring_reference: f64,
    /// `sim:rotor_inertia`: inertia of the motor's rotor as seen through
    /// the gearbox, on the joint's own coordinate, kg·m² (zero when
    /// absent). It resists only the joint's relative motion; the child
    /// link's tensor is its own, without it.
    pub rotor_inertia: f64,
}

impl Joint {
    /// How this suspension joint moves a wheel whose axle is at `axle` in the
    /// model frame.
    pub(crate) fn travel(&self, axle: [f64; 3]) -> Travel {
        match self.kind {
            JointKind::Revolute => Travel::Arm {
                reach: (self.origin[0] - axle[0]) * self.axis[1],
                rise: axle[2] - self.origin[2],
            },
            _ => Travel::Slide,
        }
    }
}

impl Model {
    /// How the left and right wheels travel.
    pub(crate) fn travel(&self) -> [Travel; 2] {
        // `parse` checks that these joints exist.
        let joint = |name: &str| {
            let found = self.joints.iter().find(|j| j.name == name);
            found.expect("checked by Model::parse")
        };
        ["left", "right"].map(|side| {
            let axle = joint(&format!("drive_{side}")).origin;
            joint(&format!("suspension_{side}")).travel(axle)
        })
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Sensor {
    pub name: String,
    /// The SDF sensor type, such as `imu` or `lidar`.
    pub kind: String,
    /// Index into [`Model::links`] of the link carrying the sensor.
    pub link: usize,
    /// Sensor frame in the link frame. A ray sensor looks along its X axis.
    pub pose: [f64; 6],
    pub update_rate: Option<f64>,
    pub lidar: Option<LidarScan>,
    pub imu: Option<ImuNoise>,
    /// `sim:clock_error` of an inertial sensor: the share by which its chip's
    /// own clock runs fast, so that it samples that much faster.
    pub clock_error: f64,
    /// `sim:latency` of an inertial sensor's `angular_velocity` and
    /// `linear_acceleration`, in this order: seconds from the body's motion to
    /// the value in the chip's data registers, its own filters included. 0:
    /// no more than the chip's own.
    pub latency: [f64; 2],
    /// QMC electronics. The sensor pose describes the mounting.
    pub qmc: Option<Qmc>,
    /// `sim:threshold_trigger`: range below which a floor sensor sees floor, m.
    pub threshold: Option<f64>,
    /// `sim:fov_rad`: cone of a proximity sensor, rad.
    pub fov: Option<f64>,
    /// `sim:adc_response`: how a wall-follow receiver reaches the MCU.
    pub wall: Option<WallResponse>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Qmc {
    pub trim: [i8; 3],
    pub seed: u64,
    pub noise_rms_ut: [f64; 3],
    pub offset_limit_ut: f64,
    pub counts_per_ut: [f64; 4],
    pub self_test_ut: [f64; 3],
    pub trim_step: f64,
    pub self_test_us: u32,
    pub min_mv: u32,
}

/// `sim:adc_response` of a wall-follow sensor: the pin its receiver is
/// wired to, the levels of the select lines while the MCU samples it, and
/// the conversion curve from ray length to ADC counts.
#[derive(Clone, Debug, PartialEq)]
pub struct WallResponse {
    /// ADC counts at 0, `spacing` mm, 2 `spacing` mm, ... along the ray.
    pub counts: [f64; 12],
    /// Distance between two knots of the curve, mm.
    pub spacing: f64,
    /// Counts for no return within the curve (miss or too far), and for a
    /// return nearer than the first knot after zero.
    pub miss: u16,
    pub near: u16,
    /// `sim:edge_radius`, m: the navigation software's robot radius, from
    /// interoperability analysis. The
    /// reported distance is the ray length minus the beam's path inside this
    /// circle about the robot centre; none means the ray length itself.
    pub edge_radius: Option<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LidarScan {
    pub samples: u32,
    /// First and last bearing of a scan, rad.
    pub angles: [f64; 2],
    /// Shortest and longest measurable range, m.
    pub range: [f64; 2],
}

/// Gaussian noise per sensor axis X, Y, Z.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ImuNoise {
    pub gyro_stddev: [f64; 3],
    pub gyro_bias_stddev: [f64; 3],
    pub accel_stddev: [f64; 3],
    pub accel_bias_stddev: [f64; 3],
    /// `bias_mean`: the bias this very robot has, beside the drawn part.
    pub gyro_bias_mean: [f64; 3],
    pub accel_bias_mean: [f64; 3],
    /// `sim:scale_error` of a gyro axis: how much too much it reads, as a
    /// share of the true rate.
    pub gyro_scale_error: [f64; 3],
    /// `dynamic_bias_stddev` and `dynamic_bias_correlation_time`: the spread
    /// of the drifting part of the bias, and the seconds it takes to change.
    pub gyro_drift: [f64; 3],
    pub gyro_drift_time: [f64; 3],
    pub accel_drift: [f64; 3],
    pub accel_drift_time: [f64; 3],
    /// `sim:noise_enabled`: whether the figures above are applied to the
    /// readings. Absent means off: an ideal sensor.
    pub noise_enabled: bool,
    pub vibration: Vibration,
    /// `sim:noise_seed`: the seed of every random value the IMU draws
    /// (noise, bias, vibration). A parameter of the simulation, not of the
    /// robot. Absent means [`IMU_SEED`].
    pub seed: u64,
}

/// The IMU seed of a model without `sim:noise_seed`.
pub const IMU_SEED: u64 = 0x5EED;

/// `sim:vibration` of an IMU sensor: vibration tied to what the robot does,
/// as RMS in the body's x, y and z, the accelerometer's in m/s² and the
/// gyroscope's in rad/s. A figure given once counts for all three axes.
/// Absent means off.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vibration {
    pub enabled: bool,
    /// While a wheel or a brush runs.
    pub active_rms: [f64; 3],
    /// Standing with nothing running.
    pub rest_rms: [f64; 3],
    /// Driving while turning fast; absent, `active_rms`.
    pub turning_rms: [f64; 3],
    /// Standing with only the fan; absent, `active_rms`.
    pub fan_rms: [f64; 3],
    /// The gyroscope's while the wheels run; absent, none.
    pub gyro_rms: [f64; 3],
    /// The gyroscope's while turning fast; absent, `gyro_rms`.
    pub gyro_turning_rms: [f64; 3],
}

#[cfg(test)]
mod tests;
