// SPDX-License-Identifier: Apache-2.0
//! The S50's IMU as the bench serves it: what it feels when its next sample
//! is due, what it latched and its data-ready line.

use crate::{
    processor::{Processor, Reading, Value},
    s50_wiring::circuits::ImuPoints,
    tick, McuHalf, Options,
};

impl McuHalf {
    fn imu_number(&self, point: impl FnOnce(ImuPoints) -> crate::processor::Point) -> Option<f64> {
        self.points.imu.and_then(|imu| self.chip.get(point(imu)).number())
    }

    /// Start the IMU's sample clock, a little after the firmware is up.
    pub(crate) fn start_imu(&mut self, ready_at: u64) {
        let Some(imu) = self.points.imu else { return };
        let first = ready_at + 6 * tick::PER_MS;
        self.chip.set(imu.next_sample, Value::Numbers(vec![first as f64]));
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
    pub(crate) fn feed_imu(&mut self, opts: &Options) {
        let Some(imu) = self.points.imu else { return };
        let before = self.imu_samples();
        let latches = self.chip.get(imu.latches).high();
        let data = self.imu_data_bytes();
        let motion = match &mut self.motion {
            Some(m) if latches => self.world.imu().map(|(_, accel, gyro)| {
                (m.accel, m.gyro) = (accel, gyro);
                (accel, gyro)
            }),
            _ => None,
        };
        if let Some((accel, gyro)) = motion {
            self.chip.set(imu.accel, Value::Numbers(accel.to_vec()));
            self.chip.set(imu.gyro, Value::Numbers(gyro.to_vec()));
        }
        self.chip.advance_circuits();
        if self.imu_samples() > before {
            if opts.trace {
                eprintln!("t={} SPI2 sample phase={before} bytes={data}", self.ticks);
            }
            if latches && self.chip.get(imu.interrupting).high() {
                if let (Some((gyro, accel)), Some(r)) = (self.imu_counts(), &mut self.recording) {
                    r.imu(self.ticks, gyro, accel);
                }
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
