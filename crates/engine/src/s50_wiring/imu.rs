// SPDX-License-Identifier: Apache-2.0
//! The S50's IMU as the bench serves it: what it feels when its next sample
//! is due, what it latched and its data-ready line.

use crate::{
    processor::{Processor, Value},
    tick, Bench, Options,
};
use s50_stm32::peripherals::bosch;

impl Bench {
    /// Start the IMU's sample clock, a little after the firmware is up.
    pub(crate) fn start_imu(&mut self, ready_at: u64) {
        let first = ready_at + 6 * tick::PER_MS;
        self.chip.set(self.points.imu_next_sample, Value::Number(first as f64));
    }

    pub(crate) fn imu_due(&self) -> Option<u64> {
        match self.chip.get(self.points.imu_next_sample) {
            Value::Number(at) => Some(at as u64),
            _ => None,
        }
    }

    /// Samples taken since the IMU last started.
    pub(crate) fn imu_samples(&self) -> u64 {
        match self.chip.get(self.points.imu_samples) {
            Value::Number(n) => n as u64,
            _ => 0,
        }
    }

    /// The due sample. Without the live loop, the two readings are test words.
    pub(crate) fn sample_imu(&mut self, opts: &Options) {
        let before = self.imu_samples();
        let latches = self.chip.get(self.points.imu_latches) == Value::Level(true);
        let data = bosch::stats(self.chip.mcu.sys()).data_bytes;
        let motion = match (&mut self.motion, &self.physics) {
            _ if !latches => None,
            _ if !opts.live => {
                let (gx, ax) = if before == 0 { (0x1234, 0x5678) } else { (0xabcd_u16 as i16, 0xdef0_u16 as i16) };
                Some(([gx, 0, 0], [ax, 0, 0]))
            }
            (Some(m), Some(phy)) => Some(m.sensors(phy)),
            _ => None,
        };
        let felt = motion.map_or(Value::Open, |(gyro, accel)| Value::Motion { gyro, accel });
        self.chip.set(self.points.imu_motion, felt);
        if self.imu_samples() > before {
            if opts.trace {
                eprintln!("t={} SPI2 sample phase={before} bytes={data}", self.ticks);
            }
            if !opts.live && (before == 0 || !latches) {
                self.sample_counts.push(data);
            }
            let interrupting = self.chip.get(self.points.imu_interrupting) == Value::Level(true);
            if let Value::Motion { gyro, accel } = self.chip.get(self.points.imu_motion) {
                if latches && opts.live && interrupting {
                    if let Some(r) = &mut self.recording { r.imu(self.ticks, gyro, accel); }
                }
            }
        }
        self.watch_imu_line(opts.live);
    }

    /// Note a change of the IMU's interrupt line (trace channel 5).
    pub(crate) fn watch_imu_line(&mut self, live: bool) {
        let level = self.chip.get(self.pinout.imu_ready) == Value::Level(true);
        if self.imu_level != level {
            self.imu_level = level;
            if live { self.events.push([self.ticks, 5, level.into(), 0]); }
        }
    }
}
