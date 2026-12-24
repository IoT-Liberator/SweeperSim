// SPDX-License-Identifier: Apache-2.0
//! For the engine's tests: a library that takes host time on the thread that
//! drives its processor, so that a recording which depends on how fast a thread
//! is shows it.

use std::time::Duration;

/// Sleeps every 4 ms of the processor's time, when the variable it was made
/// from says for how long, in microseconds.
#[derive(Default)]
pub struct Slow {
    sleep: Option<Duration>,
    next: u64,
}

impl Slow {
    pub fn from_env(name: &str) -> Self {
        let micros = std::env::var(name)
            .ok()
            .and_then(|value| value.parse().ok());
        Self {
            sleep: micros.map(Duration::from_micros),
            next: 0,
        }
    }

    pub fn at(&mut self, ticks: u64, hz: u32) {
        if let Some(sleep) = self.sleep.filter(|_| ticks >= self.next) {
            self.next = ticks + u64::from(hz) / 250;
            std::thread::sleep(sleep);
        }
    }
}
