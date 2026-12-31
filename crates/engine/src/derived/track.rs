// SPDX-License-Identifier: Apache-2.0
//! What the true motion adds up to: distance, speed, standing still, and the
//! seconds in which a drive wheel slipped.

use crate::observe::physics_history::{PhysicsV1, SLIP_LEFT, SLIP_RIGHT};
use crate::physics::dynamics::RATE;

/// Motion slower than this is standing still, m/s.
const STILL_M_S: f64 = 0.005;
/// The bits of a physics row in which a wheel slips.
const SLIPPING: u32 = SLIP_LEFT | SLIP_RIGHT;

/// The sums over a path, taken sample by sample from its start at time 0.
#[derive(Clone, Copy, Debug)]
pub struct Travel {
    last: (f64, f64, f64),
    pub distance_m: f64,
    /// Over the latest step.
    pub speed_m_s: f64,
    pub top_speed_m_s: f64,
    pub stationary_s: f64,
    /// The sum of the two drives' |duty| over time.
    pub duty_seconds: f64,
}

impl Travel {
    pub fn from(start: [f64; 3]) -> Self {
        Self {
            last: (0.0, start[0], start[1]),
            distance_m: 0.0,
            speed_m_s: 0.0,
            top_speed_m_s: 0.0,
            stationary_s: 0.0,
            duty_seconds: 0.0,
        }
    }

    /// The robot is put at `(x, y)`, which it did not drive to.
    pub fn place(&mut self, x: f64, y: f64) {
        (self.last.1, self.last.2) = (x, y);
    }

    /// The robot is at `(x, y)` at `t_ms`, its drives at `duty`.
    pub fn to(&mut self, t_ms: f64, x: f64, y: f64, duty: Option<[f64; 2]>) {
        let step = (x - self.last.1).hypot(y - self.last.2);
        let dt = (t_ms - self.last.0) / 1e3;
        self.distance_m += step;
        if dt > 0.0 {
            self.speed_m_s = step / dt;
            self.top_speed_m_s = self.top_speed_m_s.max(step / dt);
            if step / dt < STILL_M_S {
                self.stationary_s += dt;
            }
            if let Some([left, right]) = duty {
                self.duty_seconds += (left.abs() + right.abs()) * dt;
            }
        }
        self.last = (t_ms, x, y);
    }
}

/// Seconds of wheel slip, from the physics rows a session's readouts give.
#[derive(Clone, Copy, Debug, Default)]
pub struct Slip {
    rows: u64,
}

impl Slip {
    /// Of `rows` rows in which a wheel slipped.
    pub(crate) fn of(rows: u64) -> Self {
        Self { rows }
    }

    pub(crate) fn slips(row: &PhysicsV1) -> bool {
        row.flags & SLIPPING != 0
    }

    pub fn row(&mut self, row: &PhysicsV1) {
        self.rows += u64::from(Self::slips(row));
    }

    pub fn seconds(&self) -> f64 {
        self.rows as f64 / RATE
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distance_speed_and_standing_add_up() {
        let mut travel = Travel::from([1.0, 1.0, 0.0]);
        travel.to(1000.0, 1.3, 1.4, Some([0.5, -0.5]));
        travel.to(3000.0, 1.3, 1.4, Some([0.0, 0.0]));
        assert!(
            (travel.distance_m - 0.5).abs() < 1e-12 && (travel.top_speed_m_s - 0.5).abs() < 1e-12
        );
        assert!(
            (travel.stationary_s - 2.0).abs() < 1e-12 && (travel.duty_seconds - 1.0).abs() < 1e-12
        );
    }

    #[test]
    fn slip_counts_the_rows_in_which_a_wheel_slips() {
        let mut slip = Slip::default();
        for flags in [0, 1 << 2, 1 << 3, 1 << 4] {
            slip.row(&PhysicsV1 {
                flags,
                ..PhysicsV1::default()
            });
        }
        assert!((slip.seconds() - 0.005).abs() < 1e-12);
    }
}
