// SPDX-License-Identifier: Apache-2.0
//! A square wave whose rate the board sets: a motor's tachometer or one channel
//! of an encoder. Each edge falls at its own time, so the chip's edge
//! interrupts come as fast as the rate says.

use std::sync::{Arc, Mutex, MutexGuard};
use sweepersim_chip_rockchip_rk3308::Signal;

#[derive(Default)]
struct State {
    /// Between two edges; 0 while still.
    half: u64,
    /// The next edge.
    next: u64,
    now: u64,
    high: bool,
}

/// One pulse source. Clones are the same source.
#[derive(Clone, Default)]
pub struct Pulses(Arc<Mutex<State>>);

impl Pulses {
    pub fn new() -> Self {
        Self::default()
    }

    fn state(&self) -> MutexGuard<'_, State> {
        self.0.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Periods a second from the last [`Signal::advance`] on. The level stays
    /// where it is at 0.
    pub fn set_rate(&self, hertz: f64) {
        let mut state = self.state();
        let half = if hertz > 0.0 {
            (500_000_000.0 / hertz).round().max(1.0) as u64
        } else {
            0
        };
        if half != state.half {
            state.next = state.now + half;
            state.half = half;
        }
    }
}

impl Signal for Pulses {
    fn advance(&mut self, now: u64) {
        let mut state = self.state();
        state.now = state.now.max(now);
        // One edge a call: the chip has to see each.
        if state.half != 0 && state.next <= state.now {
            state.high = !state.high;
            state.next = state.now.max(state.next + state.half);
        }
    }

    fn due(&self) -> Option<u64> {
        let state = self.state();
        (state.half != 0).then_some(state.next)
    }

    fn level(&self) -> Option<bool> {
        Some(self.state().high)
    }
}
