// SPDX-License-Identifier: Apache-2.0
//! AP-only planar odometry, scan matching and occupancy mapping.
//!
//! The event consumer uses completed AP ticks. At each tick callers push
//! events in delivery order, then call `advance_to` with that tick.

use sweepersim_error::Error;
pub mod record;
mod grid;
mod inputs;
mod matcher;
mod motion;
mod search;

use grid::{Field, Grid};
use inputs::{Assembler, TimedPacket};
#[cfg(test)]
use matcher::Tracking;
pub use inputs::{Input, Motion, Packet, Sample};
pub use matcher::{Config, DroppedInputs, Estimate, Matcher, PathPoint, Ray, State, Turn, TurnReport};
pub use grid::{GridView, CELL, SIZE};
pub use search::Quality;
use search::Window;

use crate::{derived::wrap, sensors::lidar::Sensor};
use motion::{MotionExtent, Odometry};
use std::{collections::VecDeque, f64::consts::TAU};

pub const AP_HZ: u64 = crate::processor::allwinner_r16::HZ;
pub const MS: u64 = AP_HZ / 1000;
pub const LDS_SLOTS: u8 = 90;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

impl Pose {
    pub fn point(self, [x, y]: [f64; 2]) -> [f64; 2] {
        let (s, c) = self.yaw.sin_cos();
        [self.x + c * x - s * y, self.y + s * x + c * y]
    }
    pub fn compose(self, rhs: Self) -> Self {
        let [x, y] = self.point([rhs.x, rhs.y]);
        Self {
            x,
            y,
            yaw: wrap(self.yaw + rhs.yaw),
        }
    }
    pub fn inverse(self) -> Self {
        let inv = Self {
            x: 0.0,
            y: 0.0,
            yaw: -self.yaw,
        };
        let [x, y] = inv.point([-self.x, -self.y]);
        Self { x, y, ..inv }
    }
    fn arc(ds: f64, yaw: f64) -> Self {
        let mid = yaw / 2.0;
        let chord = if mid.abs() < 1e-8 {
            ds
        } else {
            ds * mid.sin() / mid
        };
        Self {
            x: chord * mid.cos(),
            y: chord * mid.sin(),
            yaw,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Geometry {
    pub sensor: Sensor,
    pub scanner_y: f64,
    pub track: f64,
    /// Travel per count, left then right. Signs are calibrated for forward.
    pub metres_per_count: [f64; 2],
    pub max_wheel_m_s: [f64; 2],
    pub timing: Timing,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Timing {
    Table,
    Nominal,
}

/// Resolve a built-in model and validate the recorded public calibration.
/// A v1 recording may lack the sector constant; the built-in model supplies it.
pub fn recorded_geometry(
    header: &std::collections::BTreeMap<String, String>,
) -> Result<Geometry, Error> {
    use crate::{description, slam::record};
    let id = header.get("model").ok_or_else(|| Error::fault("missing model"))?;
    if !description::builtin_model_ids().contains(&id.as_str()) {
        return Err(Error::fault(format!("unknown built-in model {id}")));
    }
    let model = description::resolve_value(id)?;
    let expected = record::header_for(&model.robot, id, "");
    for (key, value) in expected.iter().flatten() {
        if key == "scene" || (key == "lds_sector_time_s" && !header.contains_key(key)) {
            continue;
        }
        let actual = header.get(key).ok_or_else(|| Error::fault(format!("missing {key}")))?;
        let same = if let (Ok(a), Ok(b)) = (actual.parse::<f64>(), value.parse::<f64>()) {
            a.is_finite() && (a - b).abs() <= 1e-12
        } else {
            actual == value
        };
        if !same {
            return Err(Error::fault(format!("header {key} differs from model")));
        }
    }
    let get = |key| {
        header
            .get(key)
            .and_then(|v| v.parse::<f64>().ok())
            .ok_or_else(|| Error::fault(format!("missing or invalid {key}")))
    };
    let sensor = model.robot.scanner();
    let metres_per_count = [
        get("wheel_left_m_per_count")?,
        get("wheel_right_m_per_count")?,
    ];
    let mut max_wheel_m_s = [0.0; 2];
    for (i, name) in ["drive_left", "drive_right"].into_iter().enumerate() {
        let rad_s = model
            .robot
            .model
            .joints
            .iter()
            .find(|j| j.name == name)
            .and_then(|j| j.velocity)
            .ok_or_else(|| Error::fault(format!("{name} has no declared velocity limit")))?;
        let radius = metres_per_count[i] * model.robot.model.encoder_ticks[i] / TAU;
        max_wheel_m_s[i] = rad_s * radius;
    }
    Ok(Geometry {
        sensor,
        scanner_y: if sensor.enabled { get("lds_y_m")? } else { 0.0 },
        track: get("wheel_track_m")?,
        metres_per_count,
        max_wheel_m_s,
        timing: Timing::Table,
    })
}

#[cfg(test)]
mod tests;
