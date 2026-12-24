// SPDX-License-Identifier: Apache-2.0
//! The BMI160 on SPI2 and its data-ready line.
use crate::{
    processor::{Processor, Value},
    Bench, Options,
};
use s50_stm32::peripherals::bosch;

impl Bench {
    fn imu_pin(&mut self, live: bool, level: bool) {
        if self.imu_level == level { return; }
        self.imu_level = level;
        self.chip.set(self.pinout.imu_ready, Value::Level(level));
        if live { self.events.push([self.ticks, 5, level.into(), 0]); }
    }

    /// Reading DATA clears the pulse at the next board boundary. Changing
    /// power, output enable, polarity or the interrupt map also affects PA15.
    pub(crate) fn imu_transaction(&mut self, opts: &Options) {
        if !opts.imu || self.ready.is_none() { return; }
        let stream = bosch::stream(self.chip.mcu.sys());
        let Some(period) = stream.period else {
            self.imu_pin(opts.live, false);
            self.next_sample = None;
            self.samples = 0;
            if let Some(m) = &mut self.motion { m.imu_sample = None; }
            return;
        };
        if !stream.asserted || stream.irq_high.is_none() {
            self.imu_pin(opts.live, stream.irq_high == Some(false));
        }
        if self.next_sample.is_none() && (opts.live || self.samples < 4) {
            self.next_sample = Some(self.ticks + period);
        }
    }

    /// READY establishes only the phase of the first observation. The PMU
    /// and ODR registers control which clock edges produce an actual sample.
    pub(crate) fn sample_imu(&mut self, opts: &Options) {
        let stream = bosch::stream(self.chip.mcu.sys());
        let Some(period) = stream.period else {
            self.next_sample = None;
            self.imu_transaction(opts);
            return;
        };
        if stream.starting {
            self.imu_pin(opts.live, false);
            self.next_sample = Some(self.ticks + period);
            return;
        }
        if !stream.nominal_ranges && !self.imu_range_warning {
            eprintln!("BMI160 range unsupported. Simulated readings remain at ±2 g and ±2000 deg/s.");
            self.imu_range_warning = true;
        }
        let rising = self.samples % 2 == 0;
        let data = bosch::stats(self.chip.mcu.sys()).data_bytes;
        if opts.trace {
            eprintln!("t={} SPI2 sample phase={} bytes={data}", self.ticks, self.samples);
        }
        if rising {
            let (g, a) = if !opts.live {
                if self.samples == 0 { self.sample_counts.push(data); }
                let (gx, ax) = if self.samples == 0 {
                    (0x1234, 0x5678)
                } else {
                    (0xabcd_u16 as i16, 0xdef0_u16 as i16)
                };
                ([gx, 0, 0], [ax, 0, 0])
            } else if let (Some(m), Some(phy)) = (&mut self.motion, &self.physics) {
                m.sensors(phy)
            } else {
                ([0; 3], [0, 0, 16384])
            };
            if let Some(pair) = bosch::measure(self.chip.mcu.sys(), (self.samples/2) as u64, g, a) {
                if let Some(m) = &mut self.motion { m.imu_sample = Some(pair); }
                if opts.live && stream.irq_high.is_some() {
                    if let Some(r) = &mut self.recording { r.imu(self.ticks, pair.0, pair.1); }
                }
            }
        } else if !opts.live {
            self.sample_counts.push(data);
        }
        self.imu_pin(opts.live, stream.irq_high.is_some_and(|active| active == rising));
        self.samples += 1;
        // An unserviced line must still deassert before the next conversion.
        // Retain the prior half-period fallback in the absence of a DATA read.
        let delta = if rising { period/2 } else { period - period/2 };
        self.next_sample = (opts.live || self.samples < 4).then_some(self.ticks + delta);
    }
}
