// SPDX-License-Identifier: Apache-2.0
//! A robot whose board no class knows: its description and firmware libraries.

use super::{library::LibraryRobot, Class, Robot, Setup};

pub(super) const CLASS: Class = Class { board: "", emulated: false, register_libraries: false, takes: |_, _| &[], open };

fn open(setup: Setup) -> Result<Box<dyn Robot>, String> {
    Ok(Box::new(LibraryRobot::open(setup)?))
}
