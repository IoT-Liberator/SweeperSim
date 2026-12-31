// SPDX-License-Identifier: Apache-2.0
//! An IMU that is late. A description may declare how long it takes from the
//! body's motion to the chip's data registers (`sim:latency`); the chip says
//! how much of that its own filters take, and the rest is a pure delay of the
//! motion it is given, in virtual time.

use crate::{description::Model, tick};
use std::collections::VecDeque;
use std::f64::consts::{PI, TAU};

/// The motion of the body at one instant, as far as the IMU feels it.
#[derive(Clone, Copy, Debug)]
pub(super) struct Moment {
    pub(super) tick: u64,
    /// Of the IMU point, in the world.
    pub(super) velocity: [f64; 3],
    /// Roll, pitch and yaw of the body.
    pub(super) attitude: [f64; 3],
    /// Angular velocity, in the world.
    pub(super) spin: [f64; 3],
}

impl Moment {
    /// Between `self` and `next`, `share` of the way.
    fn towards(self, next: Self, share: f64) -> Self {
        let mix = |a: [f64; 3], b: [f64; 3]| std::array::from_fn(|i| a[i] + (b[i] - a[i]) * share);
        Self {
            tick: self.tick,
            velocity: mix(self.velocity, next.velocity),
            // The shorter way round.
            attitude: std::array::from_fn(|i| {
                let turn = (next.attitude[i] - self.attitude[i] + PI).rem_euclid(TAU) - PI;
                self.attitude[i] + turn * share
            }),
            spin: mix(self.spin, next.spin),
        }
    }
}

/// The declared latency and the past it needs.
pub(super) struct Late {
    /// Seconds, gyroscope then accelerometer: declared, and of it the chip's.
    total: [f64; 2],
    own: [f64; 2],
    /// In the order of their ticks.
    past: VecDeque<Moment>,
}

fn ticks(seconds: f64) -> u64 {
    (seconds.max(0.0) * tick::PER_SECOND as f64).round() as u64
}

impl Late {
    /// None where the description declares no latency: nothing is kept then.
    pub(super) fn new(model: &Model) -> Option<Self> {
        let total = model.sensors.iter().find(|s| s.imu.is_some())?.latency;
        (total != [0.0; 2]).then(|| Self {
            total,
            own: [0.0; 2],
            past: VecDeque::new(),
        })
    }

    pub(super) fn chip(&mut self, own: [f64; 2]) {
        self.own = own;
    }

    pub(super) fn push(&mut self, moment: Moment) {
        let reach = ticks(self.total[0].max(self.total[1]));
        let oldest = moment.tick.saturating_sub(reach);
        // One at or before the farthest instant asked for stays.
        while self.past.get(1).is_some_and(|next| next.tick <= oldest) {
            self.past.pop_front();
        }
        self.past.push_back(moment);
    }

    /// What the gyroscope and the accelerometer are given at `live`'s tick.
    pub(super) fn at(&self, live: Moment) -> [Moment; 2] {
        std::array::from_fn(|sensor| {
            let rest = ticks(self.total[sensor] - self.own[sensor]);
            if rest == 0 {
                live
            } else {
                self.past(live.tick.saturating_sub(rest)).unwrap_or(live)
            }
        })
    }

    /// The motion at `tick`, between the two moments kept around it; before
    /// the first one, that one.
    fn past(&self, tick: u64) -> Option<Moment> {
        let after = self.past.partition_point(|m| m.tick <= tick);
        let Some(before) = after.checked_sub(1) else {
            return self.past.front().copied();
        };
        let a = self.past[before];
        Some(match self.past.get(after) {
            Some(&b) => a.towards(b, (tick - a.tick) as f64 / (b.tick - a.tick) as f64),
            None => a,
        })
    }
}

#[cfg(test)]
#[path = "late/tests.rs"]
mod tests;
