// SPDX-License-Identifier: Apache-2.0
//! MCU slot: wheel speed control.
//!
//! Splits navigation's body velocity into left and right rim speeds and
//! holds each with a feed-forward plus proportional-integral controller on
//! the measured wheel speed. Refuses to drive forward while a floor sensor
//! sees no floor, whatever navigation asks for.

use crate::{Actuation, Sensors, DUTY_VALID, VELOCITY_VALID};

/// Distance between the drive wheels of the S50 model, m.
const TRACK: f64 = 0.239;
/// Rim speed at full duty without load, m/s.
const FREE_SPEED: f64 = 0.5;
const KP: f64 = 0.8;
const KI: f64 = 6.0;
/// Integral clamp, m (anti-windup).
const WINDUP: f64 = 0.08;

#[derive(Default)]
pub struct Mcu {
    integral: [f64; 2],
}

impl Mcu {
    pub fn step(&mut self, sensors: &Sensors, request: &Actuation, result: &mut Actuation) {
        result.flags = DUTY_VALID;
        if request.flags & VELOCITY_VALID == 0 {
            self.integral = [0.0; 2];
            result.duty = [0.0; 2];
            return;
        }
        let half = TRACK / 2.0;
        let mut target = [
            request.linear - request.angular * half,
            request.linear + request.angular * half,
        ];
        if sensors.cliff != 0 {
            for speed in &mut target {
                *speed = speed.min(0.0);
            }
        }
        for i in 0..2 {
            let error = target[i] - sensors.wheels[i];
            self.integral[i] = (self.integral[i] + error * sensors.dt).clamp(-WINDUP, WINDUP);
            let duty = target[i] / FREE_SPEED + KP * error + KI * self.integral[i];
            result.duty[i] = if duty.is_finite() {
                duty.clamp(-1.0, 1.0)
            } else {
                0.0
            };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn turning_left_speeds_up_the_right_wheel_and_a_cliff_blocks_forward() {
        let mut mcu = Mcu::default();
        let sensors = Sensors {
            abi: 1,
            dt: 0.001,
            ..Sensors::default()
        };
        let request = Actuation {
            abi: 1,
            size: 0,
            flags: VELOCITY_VALID,
            reserved: 0,
            duty: [0.0; 2],
            linear: 0.1,
            angular: 1.0,
        };
        let mut out = request;
        mcu.step(&sensors, &request, &mut out);
        assert_eq!(out.flags, DUTY_VALID);
        assert!(out.duty[1] > out.duty[0] && out.duty[1] > 0.0);
        let mut mcu = Mcu::default();
        let edge = Sensors {
            cliff: 1,
            ..sensors
        };
        mcu.step(
            &edge,
            &Actuation {
                angular: 0.0,
                ..request
            },
            &mut out,
        );
        assert_eq!(out.duty, [0.0; 2]);
    }
}
