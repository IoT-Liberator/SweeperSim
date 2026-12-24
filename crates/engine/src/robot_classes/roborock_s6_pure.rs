// SPDX-License-Identifier: Apache-2.0
//! Roborock S6 Pure: its board's wiring is not known, so it runs firmware
//! libraries, which see what its description has.

use super::{library::LibraryRobot, Robot, Setup};

pub(super) const BOARD: &str = "s6_pure_mainboard";

pub(super) fn open(setup: Setup) -> Result<Box<dyn Robot>, String> {
    Ok(Box::new(LibraryRobot::open(setup)?))
}
