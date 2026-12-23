// SPDX-License-Identifier: Apache-2.0
//! An infrared emitter and a phototransistor side by side, as a cliff sensor
//! uses them: the voltage is higher while the emitter is lit and something
//! reflects it. No part number and no curve: the board gives the two levels.

use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::Arc;
use sweepersim_chip_rockchip_rk3308::{Analog, Pin};

/// One sensor. Clones are the same part.
#[derive(Clone)]
pub struct Reflective {
    /// Lit while this pad is high.
    emitter: Pin,
    /// Millivolts without the emitter.
    dark: u32,
    lit: Arc<AtomicU32>,
}

impl Reflective {
    /// Over nothing until [`Reflective::set_reflection`].
    pub fn new(emitter: Pin, dark: u32) -> Self {
        Self {
            emitter,
            dark,
            lit: Arc::new(AtomicU32::new(dark)),
        }
    }

    /// Millivolts with the emitter lit.
    pub fn set_reflection(&self, millivolts: u32) {
        self.lit.store(millivolts, Ordering::Relaxed);
    }
}

impl Analog for Reflective {
    fn millivolts(&self, high: &dyn Fn(Pin) -> bool) -> u32 {
        if high(self.emitter) {
            self.lit.load(Ordering::Relaxed)
        } else {
            self.dark
        }
    }
}
