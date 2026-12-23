// SPDX-License-Identifier: Apache-2.0
//! What the board senses and drives at its pins: scanner, IMU, encoders,
//! buttons, floor and dock receivers, motor and LED read-back, battery.

pub(crate) mod battery;
pub(crate) mod board_pins;
pub(crate) mod button;
pub(crate) mod encoder;
pub(crate) mod imu;
pub(crate) mod lidar;
pub(crate) mod motor_readback;
pub(crate) mod panel_leds;
