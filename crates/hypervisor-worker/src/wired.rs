// SPDX-License-Identifier: MIT OR Apache-2.0
//! Parts of `sweepersim-parts` as an RK3308 takes them: on a bus, on a pad or
//! on a converter input. The board names the pads.

use std::sync::{Arc, Mutex, MutexGuard};
use sweepersim_chip_rockchip_rk3308::{Analog, I2cDevice, Pin, Signal};
use sweepersim_parts::{Hym8563, Icm43600, Pulses, Reflective, Sgm48752, Vl6180};

/// One part that the chip and whoever moves it both hold. Clones are the same
/// part.
#[derive(Default)]
pub struct Wired<T>(Arc<Mutex<T>>);

impl<T> Clone for Wired<T> {
    fn clone(&self) -> Self {
        Self(self.0.clone())
    }
}

impl<T> Wired<T> {
    pub fn new(part: T) -> Self {
        Self(Arc::new(Mutex::new(part)))
    }

    pub fn part(&self) -> MutexGuard<'_, T> {
        self.0.lock().unwrap_or_else(|e| e.into_inner())
    }
}

impl I2cDevice for Wired<Icm43600> {
    fn start(&mut self, read: bool) {
        self.part().start(read);
    }

    fn write(&mut self, byte: u8, now: u64) -> bool {
        self.part().write(byte, now)
    }

    fn read(&mut self, now: u64) -> u8 {
        self.part().read(now)
    }

    fn stop(&mut self) {}
}

/// The INT1 pin.
impl Signal for Wired<Icm43600> {
    fn advance(&mut self, now: u64) {
        self.part().advance(now);
    }

    fn due(&self) -> Option<u64> {
        self.part().due()
    }

    fn level(&self) -> Option<bool> {
        Some(self.part().interrupt())
    }
}

impl I2cDevice for Wired<Vl6180> {
    fn start(&mut self, read: bool) {
        self.part().start(read);
    }

    fn write(&mut self, byte: u8, _now: u64) -> bool {
        self.part().write(byte)
    }

    fn read(&mut self, _now: u64) -> u8 {
        self.part().read()
    }

    fn stop(&mut self) {}
}

impl I2cDevice for Wired<Hym8563> {
    fn start(&mut self, read: bool) {
        self.part().start(read);
    }

    fn write(&mut self, byte: u8, now: u64) -> bool {
        self.part().write(byte, now)
    }

    fn read(&mut self, now: u64) -> u8 {
        self.part().read(now)
    }

    fn stop(&mut self) {}
}

/// The INT pin, which the board pulls up.
impl Signal for Wired<Hym8563> {
    fn advance(&mut self, now: u64) {
        self.part().advance(now);
    }

    fn due(&self) -> Option<u64> {
        self.part().due()
    }

    fn level(&self) -> Option<bool> {
        Some(!self.part().interrupt())
    }
}

/// A pulse train in nanoseconds.
impl Signal for Wired<Pulses> {
    fn advance(&mut self, now: u64) {
        let mut part = self.part();
        // One edge a call, each at its own time, however late the call: the
        // chip has to see them all.
        let at = part.due().filter(|&due| due < now).unwrap_or(now);
        part.advance(at);
    }

    fn due(&self) -> Option<u64> {
        self.part().due()
    }

    fn level(&self) -> Option<bool> {
        Some(self.part().level())
    }
}

fn millivolts(volts: f64) -> u32 {
    (volts.max(0.0) * 1000.0).round() as u32
}

/// A reflection sensor on a converter input, its lamp on the pad `emitter`.
pub struct FloorSensor {
    pub part: Wired<Reflective>,
    pub emitter: Pin,
    /// The level of the pad that lights the lamp.
    pub lit: bool,
}

impl Analog for FloorSensor {
    fn millivolts(&self, high: &dyn Fn(Pin) -> bool) -> u32 {
        millivolts(self.part.part().volts(high(self.emitter) == self.lit))
    }
}

/// One output of an analog switch on a converter input.
pub struct SwitchOutput {
    pub part: Wired<Sgm48752>,
    pub output: usize,
    /// Bit 0 of the choice first.
    pub select: [Pin; 2],
}

impl Analog for SwitchOutput {
    fn millivolts(&self, high: &dyn Fn(Pin) -> bool) -> u32 {
        let [low, second] = self.select;
        let part = self.part.part();
        millivolts(
            part.volts(self.output, high(low), high(second))
                .unwrap_or(0.0),
        )
    }
}
