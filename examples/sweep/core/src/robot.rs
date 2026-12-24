// SPDX-License-Identifier: Apache-2.0
//! What the core is told of the robot it runs on: the dimensions, which the
//! simulator lists, and the figures of battery and wheels, which it does not.
use crate::geom::fabsf;

/// The battery pack.
#[derive(Clone, Copy)]
pub struct Pack {
    /// Charging current, ampere; 0 leaves the charger alone.
    pub charge_a: f32,
    /// Voltage under load at which to head home.
    pub low_v: f32,
    /// Voltage while charging at which an interrupted job goes on.
    pub charged_v: f32,
}

/// A wheel with its motor.
#[derive(Clone, Copy)]
pub struct Wheel {
    /// Speed at full duty, m/s.
    pub full_duty_m_s: f32,
    /// A driven motor without pulses that draws less than this is an open
    /// winding; one that draws more is blocked or has lost its encoder. Ampere.
    pub open_a: f32,
}

/// The robot's dimensions. Metres; poses relative to the middle of the wheel
/// axle, +x forward, +y left.
#[derive(Clone, Copy, Default)]
pub struct Body {
    pub radius: f32,
    /// The outline's centre ahead of the axle.
    pub x: f32,
    /// Between the wheels.
    pub track: f32,
    /// Travel of a wheel per encoder pulse.
    pub pulse_m: f32,
    /// Floor sensors, in the order of the cliff bits.
    pub cliff: [(f32, f32); 8],
    pub cliff_count: usize,
}

impl Body {
    /// How far ahead of the axle the outline ends.
    pub fn front(&self) -> f32 {
        self.radius + self.x
    }
    /// How far from the axle the outline gets when the robot turns on the spot.
    pub fn reach(&self) -> f32 {
        self.radius + fabsf(self.x)
    }
}

#[cfg(test)]
impl Pack {
    pub fn example() -> Self {
        Pack { charge_a: 1.0, low_v: 13.5, charged_v: 16.0 }
    }
}

#[cfg(test)]
impl Wheel {
    pub fn example() -> Self {
        Wheel { full_duty_m_s: 0.4, open_a: 0.03 }
    }
}

#[cfg(test)]
impl Body {
    /// A body for tests without a simulator.
    pub fn example() -> Self {
        let mut cliff = [(0.0, 0.0); 8];
        cliff[..4].copy_from_slice(&[(0.165, 0.05), (0.165, -0.05), (0.065, 0.16), (0.065, -0.16)]);
        Body { radius: 0.176, x: 0.0, track: 0.239, pulse_m: 0.22 / 262.0, cliff, cliff_count: 4 }
    }
}
