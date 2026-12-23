// SPDX-License-Identifier: Apache-2.0
//! Navigation slot: a bump-and-turn cleaner with right-hand wall following.
//!
//! Idle until Start/Clean is pressed; a second press stops it. While active
//! it drives ahead, follows a wall on its right at a fixed lidar range when
//! it sees one, turns left before an obstacle ahead, and on a bumper or cliff
//! contact backs off and turns away from the side that touched.

use crate::{Actuation, Sensors, VELOCITY_VALID};
use std::f64::consts::{PI, TAU};

const TICKS_PER_MS: u64 = 72_000;
/// A bearing not measured for this long is forgotten (two revolutions).
const RAY_LIFETIME: u64 = 400 * TICKS_PER_MS;
const CRUISE: f64 = 0.25;
const FOLLOW: f64 = 0.18;
const BACK: f64 = -0.12;
const BACK_MS: u64 = 450;
const TURN_RATE: f64 = 1.2;
/// Lidar range to the wall on the right that the follower holds, m. The
/// optical centre is near the middle of a 0.172 m radius shell.
const WALL_RANGE: f64 = 0.26;
/// Beyond this range on the right there is no wall to follow.
const WALL_SEEN: f64 = 0.55;
/// Turn away in place when something ahead is closer than this.
const FRONT_STOP: f64 = 0.34;
const FOLLOW_GAIN: f64 = 3.0;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Mode {
    Idle,
    Cruise,
    BackOff { until: u64, turn: f64 },
    Turn { until: u64, rate: f64 },
}

pub struct Navigation {
    mode: Mode,
    keys: u32,
    range: [f64; 360],
    angle: [f64; 360],
    seen: [Option<u64>; 360],
    /// Avoidance manoeuvres so far; varies the turn length deterministically.
    manoeuvres: u64,
}

impl Default for Navigation {
    fn default() -> Self {
        Self {
            mode: Mode::Idle,
            keys: 0,
            range: [0.0; 360],
            angle: [0.0; 360],
            seen: [None; 360],
            manoeuvres: 0,
        }
    }
}

fn wrap(angle: f64) -> f64 {
    angle - TAU * ((angle + PI) / TAU).floor()
}

impl Navigation {
    /// Nearest return between two bearings (radians, robot frame).
    fn nearest(&self, now: u64, from: f64, to: f64) -> f64 {
        let mut nearest = f64::INFINITY;
        for bin in 0..360 {
            let fresh = self.seen[bin].is_some_and(|at| now.saturating_sub(at) <= RAY_LIFETIME);
            if fresh && self.range[bin] > 0.0 && (from..=to).contains(&self.angle[bin]) {
                nearest = nearest.min(self.range[bin]);
            }
        }
        nearest
    }

    fn avoid(&mut self, now: u64, bumper: u32, cliff: u32) -> Mode {
        self.manoeuvres += 1;
        // Bit 0 is the left half of the bumper and the left front floor
        // sensor: turn right, away from it. Otherwise turn left.
        let left = bumper & 1 != 0 || cliff & 1 != 0;
        let right = bumper & 2 != 0 || cliff & 2 != 0;
        let turn = match (left, right) {
            (true, false) => -TURN_RATE,
            (false, true) => TURN_RATE,
            _ if self.manoeuvres % 2 == 0 => -TURN_RATE,
            _ => TURN_RATE,
        };
        Mode::BackOff {
            until: now + BACK_MS * TICKS_PER_MS,
            turn,
        }
    }

    pub fn step(&mut self, sensors: &Sensors, result: &mut Actuation) {
        let now = sensors.tick;
        for ray in sensors.rays() {
            let bin = ray.bin as usize % 360;
            self.range[bin] = ray.metres;
            self.angle[bin] = wrap(ray.angle);
            self.seen[bin] = Some(ray.tick);
        }
        let pressed = sensors.keys & !self.keys & 1 != 0;
        self.keys = sensors.keys;
        if pressed {
            self.mode = if self.mode == Mode::Idle {
                Mode::Cruise
            } else {
                Mode::Idle
            };
        }
        let contact = sensors.bumper != 0 || sensors.cliff != 0;
        if contact && matches!(self.mode, Mode::Cruise | Mode::Turn { .. }) {
            self.mode = self.avoid(now, sensors.bumper, sensors.cliff);
        }
        let (linear, angular) = match self.mode {
            Mode::Idle => (0.0, 0.0),
            Mode::BackOff { until, turn } => {
                if now >= until {
                    let length = 500 + 150 * (self.manoeuvres % 4);
                    self.mode = Mode::Turn {
                        until: now + length * TICKS_PER_MS,
                        rate: turn,
                    };
                    (0.0, turn)
                } else {
                    (BACK, 0.0)
                }
            }
            Mode::Turn { until, rate } => {
                if now >= until {
                    self.mode = Mode::Cruise;
                    (0.0, 0.0)
                } else {
                    (0.0, rate)
                }
            }
            Mode::Cruise => {
                let front = self.nearest(now, -25f64.to_radians(), 25f64.to_radians());
                let right = self.nearest(now, -110f64.to_radians(), -70f64.to_radians());
                if front < FRONT_STOP {
                    (0.0, TURN_RATE)
                } else if right < WALL_SEEN {
                    // Farther than the set range: steer right, toward it.
                    let error = right - WALL_RANGE;
                    (FOLLOW, (-FOLLOW_GAIN * error).clamp(-1.0, 1.0))
                } else {
                    (CRUISE, 0.0)
                }
            }
        };
        result.flags = VELOCITY_VALID;
        result.linear = linear;
        result.angular = angular;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sensors(tick: u64, keys: u32, bumper: u32) -> Sensors {
        Sensors {
            abi: 1,
            size: std::mem::size_of::<Sensors>() as u32,
            tick,
            dt: 0.001,
            keys,
            bumper,
            ..Sensors::default()
        }
    }

    fn output(nav: &mut Navigation, s: &Sensors) -> (f64, f64) {
        let mut out = Actuation {
            abi: 1,
            size: std::mem::size_of::<Actuation>() as u32,
            flags: 0,
            reserved: 0,
            duty: [0.0; 2],
            linear: 0.0,
            angular: 0.0,
        };
        nav.step(s, &mut out);
        assert_eq!(out.flags, VELOCITY_VALID);
        (out.linear, out.angular)
    }

    #[test]
    fn waits_for_start_then_backs_off_and_turns_away_from_a_bump() {
        let mut nav = Navigation::default();
        assert_eq!(output(&mut nav, &sensors(0, 0, 0)), (0.0, 0.0));
        assert_eq!(output(&mut nav, &sensors(72_000, 1, 0)), (CRUISE, 0.0));
        // Holding the key does not toggle again.
        assert_eq!(output(&mut nav, &sensors(144_000, 1, 0)), (CRUISE, 0.0));
        // Left half of the bumper: back off, then turn right.
        assert_eq!(output(&mut nav, &sensors(216_000, 0, 1)), (BACK, 0.0));
        let after = 216_000 + BACK_MS * TICKS_PER_MS;
        assert_eq!(output(&mut nav, &sensors(after, 0, 0)), (0.0, -TURN_RATE));
        // A second press stops it.
        assert_eq!(output(&mut nav, &sensors(after + 72_000, 1, 0)), (0.0, 0.0));
    }

    #[test]
    fn bearings_wrap_into_one_turn() {
        let bin_300 = -98.4f64.to_radians() - TAU * 300.0 / 360.0;
        assert!((wrap(bin_300) - (-38.4f64).to_radians()).abs() < 1e-12);
        assert!(wrap(3.0 * PI) < PI + 1e-12);
    }
}
