// SPDX-License-Identifier: Apache-2.0
//! What the circuits beside the S50's microcontroller publish, looked up once.

use crate::processor::{Point, PointKind, Processor};

#[derive(Clone, Copy)]
pub(crate) struct Points {
    pub charge_current: Point,
    pub charge_voltage: Point,
    pub input_current: Point,
    pub imu_motion: Point,
    pub imu_next_sample: Point,
    pub imu_latches: Point,
    pub imu_interrupting: Point,
    pub imu_rate: Point,
    pub imu_samples: Point,
    pub imu_edges: Point,
    pub switch_selected: Point,
    /// Four times the bank plus the two select levels.
    pub switch_sources: [Point; 8],
}

impl Points {
    pub(crate) fn of(chip: &dyn Processor) -> Result<Self, String> {
        let at = |name: &str| chip.point(name, PointKind::Circuit);
        let mut switch_sources = [at("analog_switch.0")?; 8];
        for (i, source) in switch_sources.iter_mut().enumerate() {
            *source = at(&format!("analog_switch.{i}"))?;
        }
        Ok(Self {
            charge_current: at("charger.charge_current")?,
            charge_voltage: at("charger.charge_voltage")?,
            input_current: at("charger.input_current")?,
            imu_motion: at("imu.motion")?,
            imu_next_sample: at("imu.next_sample")?,
            imu_latches: at("imu.latches")?,
            imu_interrupting: at("imu.interrupting")?,
            imu_rate: at("imu.rate")?,
            imu_samples: at("imu.samples")?,
            imu_edges: at("imu.edges")?,
            switch_selected: at("analog_switch.selected")?,
            switch_sources,
        })
    }
}
