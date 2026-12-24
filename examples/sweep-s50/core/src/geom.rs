// SPDX-License-Identifier: Apache-2.0
use core::f32::consts::{PI, TAU};
pub use libm::{atan2f, cosf, expf, fabsf, floorf, hypotf, sinf, sqrtf};

/// What the firmware is told of its battery pack; the simulator lists none of it.
#[derive(Clone, Copy)]
pub struct Pack {
    /// Charging current, ampere; 0 leaves the charger alone.
    pub charge_a: f32,
    /// Voltage under load at which to head home.
    pub low_v: f32,
    /// Voltage while charging at which an interrupted job goes on.
    pub charged_v: f32,
}

#[cfg(test)]
impl Pack {
    pub fn example() -> Self {
        Pack { charge_a: 1.0, low_v: 13.5, charged_v: 16.0 }
    }
}

/// The robot's dimensions, filled from the simulator's configuration. Metres;
/// poses relative to the middle of the wheel axle, +x forward, +y left.
#[derive(Clone, Copy, Default)]
pub struct Body {
    pub radius: f32,
    /// Between the wheels.
    pub track: f32,
    /// Travel of a wheel per encoder pulse.
    pub pulse_m: f32,
    /// Floor sensors, in the order of the cliff bits.
    pub cliff: [(f32, f32); 8],
    pub cliff_count: usize,
}

#[cfg(test)]
impl Body {
    /// A body for tests without a simulator.
    pub fn example() -> Self {
        let mut cliff = [(0.0, 0.0); 8];
        cliff[..4].copy_from_slice(&[(0.165, 0.05), (0.165, -0.05), (0.065, 0.16), (0.065, -0.16)]);
        Body { radius: 0.176, track: 0.239, pulse_m: 0.22 / 262.0, cliff, cliff_count: 4 }
    }
}

#[derive(Clone, Copy, Default)]
pub struct Pose {
    pub x: f32,
    pub y: f32,
    pub th: f32,
}

pub fn wrap(mut a: f32) -> f32 {
    while a > PI {
        a -= TAU;
    }
    while a < -PI {
        a += TAU;
    }
    a
}

impl Pose {
    /// Robot-frame point to world frame.
    pub fn apply(&self, x: f32, y: f32) -> (f32, f32) {
        let (s, c) = (sinf(self.th), cosf(self.th));
        (self.x + c * x - s * y, self.y + s * x + c * y)
    }
    /// World point to robot frame.
    pub fn inverse(&self, x: f32, y: f32) -> (f32, f32) {
        let (s, c) = (sinf(self.th), cosf(self.th));
        let (dx, dy) = (x - self.x, y - self.y);
        (c * dx + s * dy, -s * dx + c * dy)
    }
    pub fn dist(&self, x: f32, y: f32) -> f32 {
        hypotf(x - self.x, y - self.y)
    }
}
