// SPDX-License-Identifier: Apache-2.0
//! Xiaomi Mijia G1 (AM308S and ESP32): neither chip is emulated and its wiring
//! is not confirmed, so it runs firmware libraries.

use super::{library::LibraryRobot, Class, Robot, Setup};

pub(super) const CLASS: Class = Class { board: "g1_mainboard", emulated: false, register_libraries: false, takes: |_, _| &[], open };

fn open(setup: Setup) -> Result<Box<dyn Robot>, String> {
    Ok(Box::new(LibraryRobot::open(setup)?))
}
