// SPDX-License-Identifier: Apache-2.0
//! The BMI160's sample clock and interrupt line. Its registers are on the
//! chip's SPI; the board gives it what it feels when a sample is due.

use super::place::Pin;
use crate::tick;
use s50_stm32::{peripherals::bosch, Mcu};

type Counts = ([i16; 3], [i16; 3]);

/// What the sensor reads lying flat and still.
const FLAT: Counts = ([0; 3], [0, 0, 16384]);

pub(super) struct Imu {
    pub(super) ready: Pin,
    limit: Option<u64>,
    /// Since the board's firmware was up.
    started: bool,
    next: Option<u64>,
    /// The level it holds its interrupt line at.
    level: bool,
    samples: u64,
    latched: Option<Counts>,
    pub(super) edges: u64,
    range_warned: bool,
}

impl Imu {
    pub(super) fn new(ready: Pin, limit: Option<u64>) -> Self {
        Self {
            ready,
            limit,
            started: false,
            next: None,
            level: false,
            samples: 0,
            latched: None,
            edges: 0,
            range_warned: false,
        }
    }

    /// The chip was powered or reset.
    pub(super) fn restart(&mut self) {
        (self.started, self.next, self.level, self.samples, self.latched) = (false, None, false, 0, None);
    }

    pub(super) fn start(&mut self, at: u64) {
        self.started = true;
        self.next = Some(at);
    }

    pub(super) fn next_sample(&self) -> Option<u64> {
        self.next
    }

    pub(super) fn samples(&self) -> u64 {
        self.samples
    }

    pub(super) fn held(&self) -> Option<Counts> {
        self.latched
    }

    pub(super) fn latches(&self, mcu: &Mcu) -> bool {
        let stream = bosch::stream(mcu.sys());
        stream.period.is_some() && !stream.starting && self.samples % 2 == 0
    }

    fn under_limit(&self) -> bool {
        self.limit.map_or(true, |limit| self.samples < limit)
    }

    fn drive(&mut self, mcu: &Mcu, level: bool) {
        if self.level != level {
            self.level = level;
            mcu.gpio_set_input(self.ready.port, self.ready.pin, level);
        }
    }

    /// After the firmware talked to the sensor. Reading DATA clears the pulse;
    /// changing power, output enable, polarity or the interrupt map also
    /// affects the line.
    pub(super) fn transaction(&mut self, mcu: &Mcu, now: u64) {
        if !self.started {
            return;
        }
        let stream = bosch::stream(mcu.sys());
        let Some(period) = stream.period else {
            self.drive(mcu, false);
            (self.next, self.samples, self.latched) = (None, 0, None);
            return;
        };
        if !stream.asserted || stream.irq_high.is_none() {
            self.drive(mcu, stream.irq_high == Some(false));
        }
        if self.next.is_none() && self.under_limit() {
            self.next = Some(now + period);
        }
    }

    /// The due sample, with what the sensor feels. The PMU and ODR registers
    /// control which clock edges produce an actual one.
    pub(super) fn sample(&mut self, mcu: &Mcu, now: u64, motion: Option<Counts>) {
        let stream = bosch::stream(mcu.sys());
        let Some(period) = stream.period else {
            self.next = None;
            self.transaction(mcu, now);
            return;
        };
        if stream.starting {
            self.drive(mcu, false);
            self.next = Some(now + period);
            return;
        }
        if !stream.nominal_ranges && !self.range_warned {
            eprintln!("BMI160 range unsupported. Simulated readings remain at ±2 g and ±2000 deg/s.");
            self.range_warned = true;
        }
        let rising = self.samples % 2 == 0;
        if rising {
            let (gyro, accel) = motion.unwrap_or(FLAT);
            if let Some(pair) = bosch::measure(mcu.sys(), self.samples / 2, gyro, accel) {
                self.latched = Some(pair);
            }
        }
        self.drive(mcu, stream.irq_high.is_some_and(|active| active == rising));
        self.samples += 1;
        // An unserviced line must still deassert before the next conversion.
        // Retain the prior half-period fallback in the absence of a DATA read.
        let delta = if rising { period / 2 } else { period - period / 2 };
        self.next = self.under_limit().then_some(now + delta);
    }

    pub(super) fn rate(mcu: &Mcu) -> Option<u64> {
        let stream = bosch::stream(mcu.sys());
        let period = stream.period.filter(|_| !stream.starting)?;
        Some((1000 * tick::PER_MS).div_ceil(period))
    }

    pub(super) fn interrupting(mcu: &Mcu) -> bool {
        bosch::stream(mcu.sys()).irq_high.is_some()
    }
}
