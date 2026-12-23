// SPDX-License-Identifier: Apache-2.0
//! The station's infrared emitters as the receiver pins see them.

use super::*;

/// Demodulated envelopes. Each emitter owns one slot in a repeating
/// cycle. Keep the oscillator in absolute MCU time, even while occluded.
pub(crate) struct Infrared {
    pub(super) pins: [[u32; 2]; 3],
    pub(super) codes: [u8; 4],
    pub(super) timing: Option<[u64; 4]>,
    pub masks: [u8; 3],
    /// Falling edges each receiver pin has had.
    pub falls: [u64; 3],
    pub(super) high: [bool; 3],
    pub next: Option<u64>,
}

impl Infrared {
    #[cfg(test)]
    pub(super) fn unlit() -> Self {
        Self::with_pins(robot::active().charging.as_ref().unwrap().receivers.pins)
    }

    pub(super) fn with_pins(pins: [[u32; 2]; 3]) -> Self {
        Self {
            pins,
            codes: [0; 4],
            timing: None,
            masks: [0; 3],
            falls: [0; 3],
            high: [true; 3],
            next: None,
        }
    }

    #[cfg(test)]
    pub(super) fn new(station: &Dock) -> Self {
        let mut ir = Self::unlit();
        ir.configure(station);
        ir
    }

    pub fn active(&self) -> bool {
        self.timing.is_some()
    }

    /// GPIO port and pin of the left, top and right receiver.
    pub(crate) fn pins(&self) -> [[u32; 2]; 3] {
        self.pins
    }

    pub(super) fn configure(&mut self, station: &Dock) {
        self.codes = station.beacon.codes;
        self.timing = Some(station.beacon.timing_ticks());
        self.masks = [0; 3];
        // Finish a pulse already received before changing oscillators.
        if self.high == [true; 3] {
            self.next = None;
        }
    }

    pub(super) fn idle(&mut self, mcu: &Mcu) {
        for [port, pin] in self.pins {
            mcu.gpio_set_input(port, pin, true);
        }
        self.high = [true; 3];
        self.next = None;
    }

    /// The latest geometry governs the next falling edge. A pulse once
    /// accepted by the demodulator keeps its full width until the rising edge.
    pub fn receive(&mut self, masks: [u8; 3]) {
        self.masks = masks;
    }

    pub fn drive(&mut self, mcu: &Mcu, now: u64) {
        let Some(timing @ [cell, zero, one, slot]) = self.timing else {
            return;
        };
        if self.next.is_some_and(|t| t > now) {
            return;
        }
        let emitter = ((now / slot) % 4) as usize;
        let phase = now % slot;
        let bit = phase / cell;
        let start = bit < 8 && phase % cell == 0;
        let levels = self.masks.map(|mask| !start || mask & (1 << emitter) == 0);
        self.next = Some(if levels == [true; 3] {
            crate::dock::ir_paths::next_pulse(now, timing)
        } else {
            let long = self.codes[emitter] & (0x80 >> bit) != 0;
            now + if long { one } else { zero }
        });
        for (i, [port, pin]) in self.pins.into_iter().enumerate() {
            if self.high[i] != levels[i] {
                mcu.gpio_set_input(port, pin, levels[i]);
                self.falls[i] += u64::from(!levels[i]);
            }
        }
        self.high = levels;
    }
}
