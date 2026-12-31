// SPDX-License-Identifier: Apache-2.0
//! The station's infrared emitters as the board's three receivers put them out.

use super::*;

/// Demodulated envelopes. The emitters send frames of eight cells, in turn or
/// all at once, and a receiver puts out low what any emitter it sees sends.
/// Keep the oscillator in absolute engine time, even while occluded.
pub(crate) struct Infrared {
    pub(super) codes: [u8; 4],
    pub(super) timing: Option<[u64; 4]>,
    together: bool,
    pub masks: [u8; 3],
    /// Falling edges each receiver pin has had.
    pub falls: [u64; 3],
    pub(super) high: [bool; 3],
    /// When each low output goes high again.
    rises: [u64; 3],
    pub next: Option<u64>,
}

impl Infrared {
    pub(crate) fn new() -> Self {
        Self {
            codes: [0; 4],
            timing: None,
            together: false,
            masks: [0; 3],
            falls: [0; 3],
            high: [true; 3],
            rises: [0; 3],
            next: None,
        }
    }

    #[cfg(test)]
    pub(super) fn lit_by(station: &Dock) -> Self {
        let mut ir = Self::new();
        ir.configure(station);
        ir
    }

    /// The present level of each receiver's output, in the board's order; high
    /// is idle.
    pub fn levels(&self) -> [bool; 3] {
        self.high
    }

    #[cfg(test)]
    pub fn active(&self) -> bool {
        self.timing.is_some()
    }

    pub(super) fn configure(&mut self, station: &Dock) {
        self.codes = station.beacon.as_ref().map_or([0; 4], |b| b.codes);
        self.timing = station.beacon.as_ref().map(|b| b.timing_ticks());
        self.together = station.beacon.as_ref().is_some_and(|b| b.together);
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
        let Some(timing @ [cell, zero, one, frame]) = self.timing else {
            return [None; 3];
        };
        if self.next.is_some_and(|t| t > now) {
            return [None; 3];
        }
        let phase = now % frame;
        let bit = phase / cell;
        let start = bit < 8 && phase % cell == 0;
        let sending = if self.together {
            0b1111
        } else {
            1 << ((now / frame) % 4)
        };
        let levels = std::array::from_fn(|i| {
            let seen = self.masks[i] & sending;
            if start && seen != 0 {
                let long =
                    (0..4).any(|e| seen & (1 << e) != 0 && self.codes[e] & (0x80 >> bit) != 0);
                self.rises[i] = now + if long { one } else { zero };
                false
            } else {
                self.high[i] || self.rises[i] <= now
            }
        });
        let rise = levels
            .iter()
            .zip(self.rises)
            .filter(|(high, _)| !**high)
            .map(|(_, at)| at)
            .min();
        self.next = Some(rise.unwrap_or_else(|| crate::dock::ir_paths::next_pulse(now, timing)));
        let changed = std::array::from_fn(|i| (self.high[i] != levels[i]).then_some(levels[i]));
        for (falls, level) in self.falls.iter_mut().zip(changed) {
            *falls += u64::from(level == Some(false));
        }
        self.high = levels;
        changed
    }
}
