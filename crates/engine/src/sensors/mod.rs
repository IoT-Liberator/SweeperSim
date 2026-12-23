// SPDX-License-Identifier: Apache-2.0
//! What the board senses and drives: scanner, IMU, buttons, floor receivers,
//! motors and their sense circuits, lamps, battery.

pub(crate) mod battery;
pub(crate) mod board_pins;
pub(crate) mod button;
pub(crate) mod floor;
pub(crate) mod imu;
pub(crate) mod lidar;
pub(crate) mod motors;
pub(crate) mod panel_leds;
