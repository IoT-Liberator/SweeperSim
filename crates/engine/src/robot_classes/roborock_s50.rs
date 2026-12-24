// SPDX-License-Identifier: Apache-2.0
//! Roborock S50: an STM32F103 that drives the body and an Allwinner R16 that
//! navigates. Firmware libraries take their places here; its emulated chips
//! run on the board (`crate::allwinner_r16`).

use super::{library::LibraryRobot, Robot, Setup};

pub(super) const BOARD: &str = "s50_mainboard";

pub(super) fn open(setup: Setup) -> Result<Box<dyn Robot>, String> {
    Ok(Box::new(LibraryRobot::open(setup)?))
}
