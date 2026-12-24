// SPDX-License-Identifier: MIT OR Apache-2.0
//! A square wave whose rate the board sets: a motor's tachometer or one
//! channel of an encoder. The phase is kept in the caller's time unit, so a
//! change of rate takes effect from the last [`Pulses::advance`] on.

/// One pulse source.
#[derive(Clone, Debug)]
pub struct Pulses {
    /// Time units in a second.
    per_second: u64,
    millihertz: u64,
    /// Time units times millihertz into the present period.
    phase: u64,
    last: u64,
    high: bool,
}

impl Pulses {
    /// Still and low at `now`, in a time of `per_second` units.
    pub const fn new(per_second: u64, now: u64) -> Self {
        Self {
            per_second,
            millihertz: 0,
            phase: 0,
            last: now,
            high: false,
        }
    }

    fn period(&self) -> u64 {
        1000 * self.per_second
    }

    /// Periods a second; at 0 the level stays where it is.
    pub fn set_rate(&mut self, hertz: f64) {
        self.millihertz = (hertz.max(0.0) * 1000.0).round() as u64;
    }

    /// Still, at the start of a period: the new level, when it changed.
    pub fn stop(&mut self) -> Option<bool> {
        (self.millihertz, self.phase) = (0, 0);
        std::mem::take(&mut self.high).then_some(false)
    }

    /// Run to `now`: the new level, when it changed.
    pub fn advance(&mut self, now: u64) -> Option<bool> {
        let elapsed = now.saturating_sub(self.last);
        self.last = self.last.max(now);
        if self.millihertz == 0 {
            return None;
        }
        self.phase = (self.phase + elapsed * self.millihertz) % self.period();
        let high = self.phase >= self.period() / 2;
        (high != std::mem::replace(&mut self.high, high)).then_some(high)
    }

    /// When the level next changes; none while still.
    pub fn due(&self) -> Option<u64> {
        let half = self.period() / 2;
        let edge = if self.phase < half {
            half
        } else {
            self.period()
        };
        (self.millihertz != 0).then(|| self.last + (edge - self.phase).div_ceil(self.millihertz))
    }

    pub fn level(&self) -> bool {
        self.high
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_edge_falls_when_it_is_due() {
        // 2.5 Hz in microseconds: an edge every 200 ms.
        let mut wave = Pulses::new(1_000_000, 0);
        assert_eq!(wave.due(), None);
        wave.set_rate(2.5);
        for (edge, level) in [(200_000, true), (400_000, false), (600_000, true)] {
            assert_eq!(wave.due(), Some(edge));
            assert_eq!(wave.advance(edge - 1), None);
            assert_eq!(wave.advance(edge), Some(level));
        }
        wave.set_rate(0.0);
        assert_eq!(
            (wave.advance(900_000), wave.level(), wave.due()),
            (None, true, None)
        );
        assert_eq!(wave.stop(), Some(false));
    }
}
