// SPDX-License-Identifier: Apache-2.0
//! What a robot's threads post beside its events: what an app draws and no
//! event carries. Kept only in a session an app reads; posting takes one short
//! lock and waits for no reader.

use super::{
    history::{History, Taken},
    rows::PinRow,
};
use std::sync::{
    atomic::{AtomicBool, Ordering::Relaxed},
    Mutex, MutexGuard,
};

/// Transfers held for a reader that lags.
const PINS_HELD: usize = 1 << 18;

pub(crate) struct State {
    pins: History<PinRow>,
}

pub(crate) struct Posted {
    kept: AtomicBool,
    state: Mutex<State>,
}

impl Default for Posted {
    fn default() -> Self {
        Self { kept: AtomicBool::new(false), state: Mutex::new(State { pins: History::new(PINS_HELD) }) }
    }
}

impl Posted {
    /// An app reads this session.
    pub(crate) fn keep(&self) {
        self.kept.store(true, Relaxed);
    }

    /// The state to post into, if anything is kept.
    fn kept(&self) -> Option<MutexGuard<'_, State>> {
        self.kept.load(Relaxed).then(|| self.lock())
    }

    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Transfers as `[tick, number, value, reply]`, with `number` as
    /// [`PIN_CHANNELS`](crate::robot_classes::roborock_s50::PIN_CHANNELS)
    /// counts them, and `ns` the time of a tick.
    pub(crate) fn pins(&self, rows: &[[u64; 4]], ns: impl Fn(u64) -> u64) {
        let Some(mut state) = self.kept() else { return };
        for &[tick, number, value, reply] in rows {
            let row = PinRow { ns: ns(tick), tick, channel: number as u32, value: value as u32, reply: reply as u32, reserved: 0 };
            state.pins.push(row);
        }
    }

    /// The rows with their channels still numbered as they were posted.
    pub(super) fn read_pins(&self, after: u64, out: &mut [PinRow]) -> Option<Taken> {
        self.lock().pins.read(after, out)
    }
}
