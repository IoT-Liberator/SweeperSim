// SPDX-License-Identifier: Apache-2.0
//! A robot whose board no class knows: its description and firmware libraries.

use super::{library::LibraryRobot, Robot, Setup};

pub(super) fn open(setup: Setup) -> Result<Box<dyn Robot>, String> {
    Ok(Box::new(LibraryRobot::open(setup)?))
}
