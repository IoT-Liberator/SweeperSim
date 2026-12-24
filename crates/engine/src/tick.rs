// SPDX-License-Identifier: Apache-2.0
//! Simulated time. One tick is 1/72,000,000 s, the unit of the published
//! firmware interface. A chip that counts another clock converts at its own
//! border, always from absolute time, so that rounding never accumulates.

pub(crate) const PER_MS: u64 = 72_000;
pub(crate) const PER_SECOND: u64 = 1000 * PER_MS;

/// Nanoseconds from the start to `tick`, rounded down.
pub(crate) const fn ns(tick: u64) -> u64 {
    (tick as u128 * 1_000_000_000 / PER_SECOND as u128) as u64
}

/// The first tick at or after `ns` nanoseconds: a moment asked for never comes
/// early, and [`ns`] of it is `ns` again where `ns` came from a tick.
pub(crate) const fn from_ns(ns: u64) -> u64 {
    (ns as u128 * PER_SECOND as u128).div_ceil(1_000_000_000) as u64
}

/// The last tick at or before `ns` nanoseconds.
pub(crate) const fn at_ns(ns: u64) -> u64 {
    (ns as u128 * PER_SECOND as u128 / 1_000_000_000) as u64
}

/// The clock of a chip that counts `hz` cycles a second.
#[derive(Clone, Copy)]
pub(crate) struct Clock {
    hz: u64,
}

impl Clock {
    pub(crate) const fn new(hz: u64) -> Self {
        Self { hz }
    }

    /// Cycles completed by `tick`.
    pub(crate) const fn cycles(self, tick: u64) -> u64 {
        (tick as u128 * self.hz as u128 / PER_SECOND as u128) as u64
    }

    /// The first tick by which `cycles` have completed.
    pub(crate) const fn tick(self, cycles: u64) -> u64 {
        (cycles as u128 * PER_SECOND as u128).div_ceil(self.hz as u128) as u64
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_40_mhz_clock_keeps_time() {
        let chip = Clock::new(40_000_000);
        let hour = 3600 * PER_SECOND;
        let (mut tick, mut cycles, mut slice) = (0, 0, 1);
        while tick < hour {
            let end = (tick + slice).min(hour);
            cycles += chip.cycles(end) - chip.cycles(tick);
            tick = end;
            slice = (slice + 7919) % 144_001 + 1;
        }
        assert!(cycles.abs_diff(3600 * 40_000_000) <= 1, "{cycles}");
    }
}
