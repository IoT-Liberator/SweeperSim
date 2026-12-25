// SPDX-License-Identifier: Apache-2.0
//! The speed a run reaches, and the one its label shows.
use crate::HZ;
use std::time::{Duration, Instant};

/// Wall time one measure of the speed spans.
const OVER: Duration = Duration::from_secs(1);

#[derive(Default)]
pub(crate) struct Speed {
    /// Where the measure that runs began: the time and the MCU ticks.
    since: Option<(Instant, u64)>,
    reached: Option<f64>,
}

impl Speed {
    /// The run has reached `ticks` at `now` and goes on.
    pub fn sample(&mut self, now: Instant, ticks: u64) {
        let Some((then, from)) = self.since else {
            self.since = Some((now, ticks));
            return;
        };
        let wall = now.duration_since(then);
        if wall >= OVER {
            self.reached = Some(ticks.saturating_sub(from) as f64 / HZ / wall.as_secs_f64());
            self.since = Some((now, ticks));
        }
    }

    /// The run stands still or is asked for another speed.
    pub fn rest(&mut self) {
        *self = Self::default();
    }

    /// What the engine says it reaches.
    pub fn told(&mut self, reached: f64) {
        self.reached = Some(reached);
    }

    /// The speed reached when it is below `asked`, else `asked`.
    pub fn shown(&self, asked: f64) -> f64 {
        match self.reached {
            // Less than that is the measure's own error.
            Some(reached) if reached < asked * 0.95 => reached,
            _ => asked,
        }
    }

    pub fn known(&self) -> bool {
        self.reached.is_some()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_label_shows_the_speed_reached_only_when_it_falls_short() {
        let mut speed = Speed::default();
        let start = Instant::now();
        let after = |seconds: f64| start + Duration::from_secs_f64(seconds);
        let ticks = |seconds: f64| (seconds * HZ) as u64;
        speed.sample(start, 0);
        assert!((speed.shown(4.) - 4.).abs() < 1e-9);
        speed.sample(after(2.), ticks(2.4));
        assert!((speed.shown(4.) - 1.2).abs() < 1e-6);
        // Within the measure's own error it is the speed asked for.
        speed.sample(after(4.), ticks(2.4 + 1.98));
        assert!((speed.shown(1.) - 1.).abs() < 1e-9);
        speed.rest();
        assert!((speed.shown(0.5) - 0.5).abs() < 1e-9 && !speed.known());
    }
}
