// SPDX-License-Identifier: Apache-2.0
//! Xiaomi Mijia G1 (AM308S and ESP32): neither chip is emulated and its wiring
//! is not confirmed, so it runs firmware libraries.

use super::{library::LibraryRobot, Robot, Setup};

pub(super) const BOARD: &str = "g1_mainboard";

pub(super) fn open(setup: Setup) -> Result<Box<dyn Robot>, String> {
    Ok(Box::new(LibraryRobot::open(setup)?))
}
