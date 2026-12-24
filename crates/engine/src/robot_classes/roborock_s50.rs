// SPDX-License-Identifier: Apache-2.0
//! Roborock S50: an STM32F103 that drives the body and an Allwinner R16 that
//! navigates. Firmware libraries take their places here; its emulated chips,
//! and register libraries on their buses, run on the board (`crate::s50_board`).

mod events;
pub(crate) mod mcu;
mod options;
mod session;

pub(crate) use options::{MapRequest, Options};

use super::{library::LibraryRobot, Class, Processors, Robot, Setup};

pub(super) const CLASS: Class = Class { board: "s50_mainboard", emulated: true, register_libraries: true, open };

fn open(setup: Setup) -> Result<Box<dyn Robot>, String> {
    Ok(match &setup.processors {
        Processors::Libraries(_) => Box::new(LibraryRobot::open(setup)?),
        Processors::Images { .. } => Box::new(session::Running::open(setup)?),
    })
}
