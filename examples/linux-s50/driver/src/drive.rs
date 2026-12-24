// SPDX-License-Identifier: Apache-2.0
//! How the demo drives: ahead until something is met or near, then back and
//! around. The speeds and times are arbitrary.
use crate::lds::Ray;
use core::f64::consts::{PI, TAU};

/// From the robot's middle to its front, in metres.
const RADIUS_M: f64 = 0.1765;

#[derive(Default)]
enum Mode {
    #[default]
    Parked,
    Cruise,
    Retreat(u64),
    Turn(u64),
}

/// What the panel and the bumper last said.
#[derive(Clone, Copy, Default)]
pub(crate) struct Contacts {
    /// Bit 0 Start, bit 1 Dock, bit 2 Spot.
    pub keys: u8,
    pub bumped: bool,
}

#[derive(Default)]
pub(crate) struct Policy {
    keys: u8,
    mode: Mode,
    turn_left: bool,
}

/// Whether `angle` is within 26 degrees of straight ahead.
pub(crate) fn ahead(angle: f64) -> bool {
    let bearing = angle.rem_euclid(TAU);
    bearing.min(TAU - bearing) < 0.45
}

impl Policy {
    /// The wanted speed at `now_ms`: forward in m/s and turn rate in rad/s.
    pub(crate) fn speed(&mut self, now_ms: u64, contacts: Contacts, rays: &[Ray]) -> (f64, f64) {
        let press = contacts.keys & !self.keys;
        self.keys = contacts.keys;
        // Dock stops travel: there is no way home in this demo.
        if contacts.keys & 2 != 0 {
            self.mode = Mode::Parked;
            return (0., 0.);
        }
        if press & 5 != 0 {
            self.mode = match self.mode {
                Mode::Parked => Mode::Cruise,
                _ => Mode::Parked,
            };
        }
        if matches!(self.mode, Mode::Turn(until) if now_ms >= until) {
            self.mode = Mode::Cruise;
        }
        if matches!(self.mode, Mode::Retreat(until) if now_ms >= until) {
            self.mode = Mode::Turn(now_ms + 1100);
        }
        if matches!(self.mode, Mode::Cruise | Mode::Turn(_)) && contacts.bumped {
            self.mode = Mode::Retreat(now_ms + 350);
            self.turn_left = !self.turn_left;
        }
        if matches!(self.mode, Mode::Cruise) {
            let near = rays
                .iter()
                .find(|ray| ahead(ray.angle) && ray.metres > 0.0 && ray.metres < RADIUS_M + 0.12);
            if let Some(ray) = near {
                let bearing = ray.angle % TAU;
                self.turn_left = (0.0..PI).contains(&(-bearing)) || bearing > PI;
                self.mode = Mode::Turn(now_ms + 900);
            }
        }
        match self.mode {
            Mode::Parked => (0., 0.),
            Mode::Cruise => (0.18, 0.),
            Mode::Retreat(_) => (-0.09, 0.),
            Mode::Turn(_) => (0., if self.turn_left { 1.25 } else { -1.25 }),
        }
    }
}
