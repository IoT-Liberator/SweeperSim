// SPDX-License-Identifier: Apache-2.0
use crate::{
    abi::{Actuation, TICKS_PER_MS, VELOCITY},
    Feedback, Observation, Profile,
};

// Policy constants for the synthetic controller, not calibrated hardware data.
#[derive(Default)]
enum Mode {
    #[default]
    Parked,
    Cruise,
    Retreat(u64),
    Turn(u64),
}
#[derive(Default)]
pub(super) struct Navigator {
    keys: u32,
    mode: Mode,
    turn_left: bool,
}
impl Navigator {
    pub(super) fn command(
        &mut self,
        s: Observation<'_>,
        request: &Actuation,
        p: Profile,
    ) -> (f64, f64) {
        let press = s.keys & !self.keys;
        self.keys = s.keys;
        // Dock stops travel. No beacon, charging channel or return planner exists in SIL v1.
        if s.keys & 2 != 0 {
            self.mode = Mode::Parked;
            return (0., 0.);
        }
        if press & 5 != 0 {
            self.mode = if matches!(self.mode, Mode::Parked) {
                Mode::Cruise
            } else {
                Mode::Parked
            };
        }
        if request.flags & VELOCITY != 0 {
            return (request.linear, request.angular);
        }
        let now = s.captured;
        let deadline = |ms| now.saturating_add(ms * TICKS_PER_MS);
        if matches!(self.mode,Mode::Turn(until) if now>=until) {
            self.mode = Mode::Cruise;
        }
        if matches!(self.mode,Mode::Retreat(until) if now>=until) {
            self.mode = Mode::Turn(deadline(1100));
        }
        if matches!(self.mode, Mode::Cruise | Mode::Turn(_)) && (s.contact || s.cliff) {
            self.mode = Mode::Retreat(deadline(350));
            self.turn_left = !self.turn_left;
        }
        if matches!(self.mode, Mode::Cruise) {
            for ray in s.rays {
                let bearing = ray.angle % core::f64::consts::TAU;
                let ahead = bearing.abs().min(core::f64::consts::TAU - bearing.abs()) < 0.45;
                if ahead && ray.metres > 0.0 && ray.metres < p.radius_m + 0.12 {
                    self.turn_left = (0.0..core::f64::consts::PI).contains(&(-bearing))
                        || bearing > core::f64::consts::PI;
                    self.mode = Mode::Turn(deadline(900));
                    break;
                }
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
#[derive(Default)]
pub(super) struct Drive {
    error_integral: [f64; 2],
}
impl Drive {
    pub(super) fn output(&mut self, s: Feedback, request: &Actuation, p: Profile) -> [f64; 2] {
        let mut duty = [0.0; 2];
        if request.flags & VELOCITY == 0 || (request.linear == 0. && request.angular == 0.) {
            self.error_integral = [0.; 2];
            return duty;
        }
        for (i, sign) in [-1., 1.].into_iter().enumerate() {
            let speed = request.linear + sign * request.angular * p.track_m * 0.5;
            if (s.cliff || s.contact) && speed >= 0.0 {
                self.error_integral[i] = 0.;
                continue;
            }
            let target = speed.clamp(-p.unloaded_mps, p.unloaded_mps);
            let e = target - s.rim[i];
            let u = target / p.unloaded_mps + 0.8 * e + 6. * self.error_integral[i];
            if u.abs() < 1. || u.signum() != e.signum() {
                self.error_integral[i] = (self.error_integral[i] + s.dt * e).clamp(-0.08, 0.08);
            }
            duty[i] = u.clamp(-1., 1.);
        }
        duty
    }
}
