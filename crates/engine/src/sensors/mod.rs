// SPDX-License-Identifier: Apache-2.0
//! What the board senses and drives: scanner, IMU, buttons, floor receivers,
//! motors and their sense circuits, battery. Physical values only: no pins.

pub(crate) mod battery;
pub(crate) mod board_view;
pub(crate) mod button;
pub(crate) mod floor;
pub(crate) mod imu;
pub(crate) mod lidar;
pub(crate) mod motors;
