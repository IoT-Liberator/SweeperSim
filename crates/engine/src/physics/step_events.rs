// SPDX-License-Identifier: Apache-2.0
//! The input changes one physics step makes: encoder edges, bumper switches,
//! floor sensors and the wall sensor's code.

use super::worker::Worker;
use super::*;

impl Worker {
    /// Each wheel's encoder edges. With `powered` they follow the disc's
    /// slots, else the rim's travel.
    pub(super) fn encoder_events(
        &mut self,
        now: u64,
        before: &Reading,
        after: &Reading,
        powered: bool,
        events: &mut Vec<Event>,
    ) {
        for i in 0..2 {
            let (kept, counted, odometer, halves) = (
                events.len(),
                self.pulses[i],
                self.odometer[i],
                self.halves[i],
            );
            if powered {
                let pitches = self.fit.wheel[i] / self.fit.pitch[i];
                self.pulses[i] += encoder_slots(
                    i,
                    now,
                    before.angle[i] * pitches,
                    after.angle[i] * pitches,
                    events,
                );
                if self.faults.encoder_cut[i] {
                    events.truncate(kept);
                    self.pulses[i] = counted;
                }
                continue;
            }
            // Without a modelled supply the edges follow the rim travel,
            // accumulated in both directions.
            let travel = (after.angle[i] - before.angle[i]).abs() * self.fit.wheel[i];
            // A solver that blew up must not count edges for ever.
            let travel = if travel.is_finite() && travel < 1.0 {
                travel
            } else {
                0.0
            };
            let (start, half) = (self.odometer[i], self.fit.pitch[i] / 2.0);
            let end = start + travel;
            loop {
                let at = (self.halves[i] + 1) as f64 * half;
                if at >= end {
                    break;
                }
                self.halves[i] += 1;
                let high = self.halves[i] % 2 == 0;
                let f = (at - start) / travel;
                let tick = now + ((f * SPAN as f64) as u64).min(SPAN - 1);
                events.push(Event {
                    tick,
                    signal: Signal::Encoder { wheel: i, high },
                });
                self.pulses[i] += u64::from(high);
            }
            self.odometer[i] = end;
            // A disconnected encoder: the disc turns, nothing arrives.
            if self.faults.encoder_cut[i] {
                events.truncate(kept);
                (self.pulses[i], self.odometer[i], self.halves[i]) = (counted, odometer, halves);
            }
        }
    }

    /// The bumper switches, from the levels before and after the step.
    pub(super) fn bumper_events(
        &mut self,
        now: u64,
        before: &Reading,
        after: &Reading,
        [s0, s1]: [u8; 2],
        events: &mut Vec<Event>,
    ) {
        let level_passed = if after.clicked {
            self.fit.bumper_trigger
        } else {
            self.fit.bumper_release
        };
        let mid = crossing(now, before.bumper, after.bumper, level_passed);
        for side in 0..2 {
            let bit = 1 << side;
            let mut level = self.switches & bit;
            for (tick, want) in [(now, s0 & bit), (mid, s1 & bit)] {
                if want != level {
                    level = want;
                    events.push(Event {
                        tick,
                        signal: Signal::Bumper {
                            side,
                            closed: want != 0,
                        },
                    });
                }
            }
            self.switches = (self.switches & !bit) | level;
        }
    }

    /// The floor sensors, from the levels before and after the step.
    pub(super) fn floor_events(
        &mut self,
        now: u64,
        before: &Reading,
        after: &Reading,
        [m0, m1]: [u8; 2],
        events: &mut Vec<Event>,
    ) {
        for (sensor, ray) in self.fit.floor.iter().enumerate() {
            let bit = 1 << sensor;
            let mut level = self.missing & bit;
            let mid = crossing(
                now,
                before.floor[sensor],
                after.floor[sensor],
                ray.threshold,
            );
            for (tick, want) in [(now, m0 & bit), (mid, m1 & bit)] {
                if want != level {
                    level = want;
                    events.push(Event {
                        tick,
                        signal: Signal::Floor {
                            sensor,
                            missing: want != 0,
                        },
                    });
                }
            }
            self.missing = (self.missing & !bit) | level;
        }
    }

    /// The wall-follow code is sampled once per step, at its start: the robot
    /// as the MCU thread knows it at `now`, nothing from the span that is
    /// still to be integrated. A code the MCU does not have yet is reported at
    /// the start.
    pub(super) fn wall_event(&mut self, now: u64, before: &Reading, events: &mut Vec<Event>) {
        if let Some(w) = &self.fit.wall {
            let level = wall_level(&w.response, before.wall);
            if self.wall != Some(level) {
                self.wall = Some(level);
                events.push(Event {
                    tick: now,
                    signal: Signal::Wall { level },
                });
            }
        }
    }
}
