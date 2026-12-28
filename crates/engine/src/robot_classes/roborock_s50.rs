// SPDX-License-Identifier: Apache-2.0
//! Roborock S50: an STM32F103 that drives the body and an Allwinner R16 that
//! navigates. Firmware libraries take their places here; its emulated chips,
//! and register libraries on their buses, run beside each
//! other: [`linux`] around the R16, [`mcu`] around the STM32F103.

mod alone;
mod events;
mod halves;
pub(crate) mod linux;
pub(crate) mod link;
pub(crate) mod mcu;
mod options;
mod session;
pub(crate) mod wiring;
mod peripheral_words;

pub(crate) use options::Options;

use super::{library::LibraryRobot, no_link, Class, Processors, Robot, SessionOption, Setup};
use crate::{
    description::Robot as Description,
    session::{SlotId, SlotImage},
};
use std::collections::BTreeMap;

/// The Linux processor brings its options with it; the MCU alone publishes
/// samples at an interval a session may choose.
fn takes(robot: &Description, images: &BTreeMap<SlotId, SlotImage>) -> &'static [SessionOption] {
    use SessionOption::*;
    let [linux, _] = crate::host::board_slots(robot);
    match images.get(&SlotId(linux)) {
        None => &[SampleInterval, BoardAccess, StandIn],
        Some(SlotImage::RegisterLibrary { .. }) => &[SerialCoupling, BoardAccess],
        Some(_) => &[SerialCoupling, BoardAccess, Speed, MapSaving, MagneticField, TimedPress, SlamRecording],
    }
}

/// The robot's buttons and the panel keys they are.
const BUTTONS: [(&str, char); 3] = [("start", 'A'), ("dock", 'B'), ("spot", 'C')];

/// What the board's transfers and edges are on, in the order the two halves
/// number them from 1; `ap.` and `mcu.` stand for the processors' slots.
pub(crate) const PIN_CHANNELS: [&str; 14] = [
    "mcu.usart1.tx", "mcu.usart2.tx", "mcu.usart2.rx", "mcu.spi2", "mcu.imu.drdy", "mcu.encoder.left",
    "mcu.encoder.right", "panel.keys", "bumpers", "ap.uart0.tx", "ap.uart0.rx", "ap.scanner", "ap.two_wire",
    "ap.supply",
];

pub(crate) const CLASS: Class = Class { board: "s50_mainboard", emulated: true, register_libraries: true, takes, open, link: no_link };

fn open(setup: Setup) -> Result<Box<dyn Robot>, String> {
    Ok(match &setup.processors {
        Processors::Libraries(_) => Box::new(LibraryRobot::open(setup)?),
        Processors::Images { robot, images, .. } if !images.contains_key(&crate::host::board_slots(robot)[0]) => {
            Box::new(alone::Alone::open(setup)?)
        }
        Processors::Images { .. } => Box::new(session::Running::open(setup)?),
    })
}
