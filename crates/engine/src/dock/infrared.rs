// SPDX-License-Identifier: Apache-2.0
//! The station's infrared emitters as the left, top and right receiver put them out.

use super::*;

/// Demodulated envelopes. Each emitter owns one slot in a repeating
/// cycle. Keep the oscillator in absolute MCU time, even while occluded.
pub(crate) struct Infrared {
    pub(super) codes: [u8; 4],
    pub(super) timing: Option<[u64; 4]>,
    pub masks: [u8; 3],
    /// Falling edges each receiver pin has had.
    pub falls: [u64; 3],
    pub(super) high: [bool; 3],
    pub next: Option<u64>,
}

impl Infrared {
    pub(crate) fn new() -> Self {
        Self {
            codes: [0; 4],
            timing: None,
            masks: [0; 3],
            falls: [0; 3],
            high: [true; 3],
            next: None,
        }
    }

    #[cfg(test)]
    pub(super) fn lit_by(station: &Dock) -> Self {
        let mut ir = Self::new();
        ir.configure(station);
        ir
    }

    /// The present level of the left, top and right output; high is idle.
    pub fn levels(&self) -> [bool; 3] {
        self.high
    }

    pub fn active(&self) -> bool {
        self.timing.is_some()
    }

    pub(super) fn configure(&mut self, station: &Dock) {
        self.codes = station.beacon.as_ref().map_or([0; 4], |b| b.codes);
        self.timing = station.beacon.as_ref().map(|b| b.timing_ticks());
        self.masks = [0; 3];
        // Finish a pulse already received before changing oscillators.
        if self.high == [true; 3] {
            self.next = None;
        }
    }

    /// The receivers at rest, their outputs high.
    pub(crate) fn idle(&mut self) {
        self.high = [true; 3];
        self.next = None;
    }

    /// The latest geometry governs the next falling edge. A pulse once
    /// accepted by the demodulator keeps its full width until the rising edge.
    pub fn receive(&mut self, masks: [u8; 3]) {
        self.masks = masks;
    }

    /// Run to `now`: the new level of each output that changed.
    pub fn drive(&mut self, now: u64) -> [Option<bool>; 3] {
        let Some(timing @ [cell, zero, one, slot]) = self.timing else {
            return [None; 3];
        };
        if self.next.is_some_and(|t| t > now) {
            return [None; 3];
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
        let changed = std::array::from_fn(|i| (self.high[i] != levels[i]).then_some(levels[i]));
        for (falls, level) in self.falls.iter_mut().zip(changed) {
            *falls += u64::from(level == Some(false));
        }
        self.high = levels;
        changed
    }
}
