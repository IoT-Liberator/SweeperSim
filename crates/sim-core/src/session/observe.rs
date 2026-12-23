// SPDX-License-Identifier: Apache-2.0
use super::{
    ChannelId, Clock, Domain, LossCounts, SceneConfig, Stamp, VirtualDuration, VirtualTime,
};
use std::sync::Arc;

/// XY in metres in the named observation frame.
pub type Point2 = [f64; 2];

/// XYZ in metres and roll, pitch, yaw in radians. Truth uses scene axes;
/// estimates carry their firmware map frame identifier.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub position_m: [f64; 3],
    pub rpy_rad: [f64; 3],
}

#[derive(Clone, Debug, PartialEq)]
pub struct WheelState {
    pub wheel: String,
    pub angle_rad: f64,
    pub speed_rad_s: f64,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ContactSelector {
    Any,
    Collider(String),
}

/// Physical contact from the solver, independent of bumper delivery.
#[derive(Clone, Debug, PartialEq)]
pub struct Contact {
    pub colliders: [String; 2],
    pub point_m: [f64; 3],
    pub active: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct GroundTruth {
    pub at: VirtualTime,
    pub pose: Pose,
    /// Absent when the backend does not publish body velocity.
    pub linear_velocity_m_s: Option<[f64; 3]>,
    pub angular_velocity_rad_s: Option<[f64; 3]>,
    pub wheels: Vec<WheelState>,
    pub contacts: Vec<Contact>,
}

/// Actuator commands are kept separate from achieved motion.
#[derive(Clone, Debug, PartialEq)]
pub struct ActuatorState {
    pub channel: ChannelId,
    pub duty: f64,
}

/// Sensor identity is declared by the robot model.
#[derive(Clone, Debug, Eq, Hash, PartialEq)]
pub struct SensorId(pub String);

#[derive(Clone, Debug, PartialEq)]
pub struct LidarRay {
    pub at: VirtualTime,
    pub angle_rad: f64,
    pub range_m: Option<f64>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum SensorValue {
    LidarFrame {
        frame: String,
        rays: Arc<[LidarRay]>,
    },
    Imu {
        frame: String,
        accel_m_s2: [f64; 3],
        gyro_rad_s: [f64; 3],
    },
    EncoderEdge {
        high: bool,
        pulses: i64,
    },
    /// Cumulative pulses and the rim speed measured from them.
    EncoderCount {
        pulses: u64,
        rim_speed_m_s: f64,
    },
    Bumper(bool),
    Cliff(bool),
    DistanceM(f64),
    Voltage(f64),
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SensorStatus {
    Available,
    NoSignal,
    NotModelled,
    Faulted(super::InjectionId),
}

/// Timestamp is when the firmware receives the observation. Ray timestamps
/// preserve the individual sample times. No-signal observations have no value.
#[derive(Clone, Debug, PartialEq)]
pub struct SensorObservation {
    pub sensor: SensorId,
    pub delivered: Stamp,
    pub status: SensorStatus,
    pub value: Option<SensorValue>,
}

/// Ground-truth scene inputs and revision for renderer caching.
#[derive(Clone, Debug, PartialEq)]
pub struct SceneState {
    pub revision: u64,
    pub config: SceneConfig,
    pub objects: Vec<SceneObject>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SceneObject {
    pub id: String,
    pub pose: Pose,
    pub size_m: [f64; 3],
    pub material: Option<String>,
}

/// The map's local frame; numeric cell encoding belongs to the format ID.
#[derive(Clone, Debug, PartialEq)]
pub struct OccupancyMap {
    pub width: u32,
    pub height: u32,
    pub cell_metres: f64,
    pub origin: Pose,
    pub encoding: String,
    pub cells: Arc<[u8]>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FirmwareEstimate {
    pub sampled_at: VirtualTime,
    pub frame: String,
    pub pose: Option<Pose>,
    pub path: Option<Arc<[Pose]>>,
    pub map: Option<Arc<OccupancyMap>>,
    /// Firmware-format artifacts read as they are, before any decoding.
    pub raw: Vec<RawEstimate>,
}

/// One firmware data structure as found, identified by its own name.
#[derive(Clone, Debug, PartialEq)]
pub struct RawEstimate {
    pub name: String,
    pub bytes: u64,
    /// Content hash, with its algorithm (for example `fnv1a64:0123...`).
    pub digest: String,
    /// Where the adapter saved the bytes, if it did.
    pub file: Option<std::path::PathBuf>,
}

/// Empty views carry a reason. The UI can request references to retained
/// large frames/maps, which can be shared across successive polls.
#[derive(Clone, Debug, PartialEq)]
pub enum EstimateState {
    Unavailable { detail: String },
    Available(FirmwareEstimate),
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct ObservationRequest {
    pub include_lidar: bool,
    pub include_map: bool,
    pub include_path: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Observation {
    pub clock: Clock,
    pub scene: Arc<SceneState>,
    pub truth: GroundTruth,
    pub sensors: Vec<SensorObservation>,
    pub actuators: Vec<ActuatorState>,
    pub estimate: EstimateState,
}

/// Wall-clock counters are diagnostics and must never feed guest behavior.
#[derive(Clone, Debug, PartialEq)]
pub struct DomainMetrics {
    pub domain: Domain,
    pub offset_ns: i64,
    pub waited_for: Vec<WaitMetric>,
    pub processed_events: u64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct WaitMetric {
    pub domain: Domain,
    pub wall_ns: u64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct MetricsInterval {
    pub from: VirtualTime,
    pub to: VirtualTime,
    pub wall_ns: u64,
    pub pace_wait_ns: u64,
    pub real_time_ratio: Option<f64>,
    pub domains: Vec<DomainMetrics>,
    pub event_count: u64,
    pub drops: LossCounts,
    pub channel_counts: Vec<ChannelMetrics>,
    /// Counters the backend reports, by name. Names under `host_ns.` are
    /// wall-clock diagnostics; the rest are functions of virtual time.
    pub counters: Vec<(String, u64)>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ChannelMetrics {
    pub channel: ChannelId,
    pub events: u64,
    pub bytes: u64,
    pub drops: u64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MetricsQuery {
    /// The most recent interval: about the last second of active wall time.
    Latest,
    /// The trailing span of virtual time, as far as samples reach.
    Trailing(VirtualDuration),
    /// Everything since the session started, paused wall time excluded.
    Run,
}
