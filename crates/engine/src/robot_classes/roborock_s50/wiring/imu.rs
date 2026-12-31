// SPDX-License-Identifier: Apache-2.0
//! The S50's IMU as the bench serves it: what it feels when its next sample
//! is due, what it latched and its data-ready line.

use crate::{
    physics::ImuSample,
    processor::{Processor, Reading, Value},
    robot_classes::roborock_s50::wiring::circuits::ImuPoints,
    sensors::imu::Mounting,
    McuHalf,
};

impl McuHalf {
    fn imu_number(&self, point: impl FnOnce(ImuPoints) -> crate::processor::Point) -> Option<f64> {
        self.points
            .imu
            .and_then(|imu| self.chip.get(point(imu)).number())
    }

    /// Give the chip the clock of this robot's part.
    pub(crate) fn set_imu_clock(&mut self) {
        let sensors = &self.robot.model.sensors;
        let error = sensors
            .iter()
            .find(|s| s.imu.is_some())
            .map(|s| s.clock_error);
        if let (Some(imu), Some(error)) = (self.points.imu, error) {
            self.chip.set(imu.clock_error, Value::Numbers(vec![error]));
        }
    }

    pub(crate) fn imu_due(&self) -> Option<u64> {
        self.imu_number(|imu| imu.next_sample).map(|at| at as u64)
    }

    /// Samples taken since the IMU last started.
    pub(crate) fn imu_samples(&self) -> u64 {
        self.imu_number(|imu| imu.samples).unwrap_or(0.) as u64
    }

    pub(crate) fn imu_edges(&self) -> u64 {
        self.imu_number(|imu| imu.edges).unwrap_or(0.) as u64
    }

    pub(crate) fn imu_data_bytes(&self) -> u64 {
        self.imu_number(|imu| imu.data_bytes).unwrap_or(0.) as u64
    }

    /// The due sample.
    pub(crate) fn feed_imu(&mut self) {
        let Some(imu) = self.points.imu else { return };
        let before = self.imu_samples();
        let latches = self.chip.get(imu.latches).high();
        if latches {
            let own = self.points.imu.map(|imu| self.chip.get(imu.latency));
            self.notices
                .extend(own.and_then(|own| self.world.imu_latency(&own)));
        }
        let motion = match &mut self.motion {
            Some(m) if latches => self.world.imu().map(|ImuSample { accel, gyro, .. }| {
                (m.accel, m.gyro) = (accel, gyro);
                (accel, gyro)
            }),
            _ => None,
        };
        if let Some((accel, gyro)) = motion {
            let mounting = Mounting::of(&self.robot);
            self.chip
                .set(imu.accel, Value::Numbers(mounting.measures(accel).to_vec()));
            self.chip
                .set(imu.gyro, Value::Numbers(mounting.measures(gyro).to_vec()));
        }
        self.chip.advance_circuits();
        if self.imu_samples() > before && latches && self.chip.get(imu.interrupting).high() {
            if let (Some((gyro, accel)), Some(r)) = (self.imu_counts(), &mut self.recording) {
                r.imu(self.ticks, gyro, accel);
            }
        }
        self.watch_imu_line();
    }

    /// The words of the latest sample, gyroscope and accelerometer.
    pub(crate) fn imu_counts(&self) -> Option<([i16; 3], [i16; 3])> {
        match self.chip.get(self.points.imu?.counts) {
            Value::Numbers(n) if n.len() == 6 => {
                let three = |at: usize| std::array::from_fn(|i| n[at + i] as i16);
                Some((three(0), three(3)))
            }
            _ => None,
        }
    }

    /// Note a change of the IMU's interrupt line (trace channel 5).
    pub(crate) fn watch_imu_line(&mut self) {
        let level = self.chip.get(self.pinout.imu_ready).high();
        if self.imu_level != level {
            self.imu_level = level;
            self.events.push([self.ticks, 5, level.into(), 0]);
        }
    }
}
