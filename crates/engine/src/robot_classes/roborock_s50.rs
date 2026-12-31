// SPDX-License-Identifier: Apache-2.0
//! Roborock S50: an STM32F103 that drives the body and an Allwinner R16 that
//! navigates. Its places take firmware libraries, or its emulated chips run
//! beside each other, with register libraries on their buses: [`linux`] around the R16, [`mcu`] around the STM32F103.

use sweepersim_error::Error;
mod alone;
pub(crate) mod capabilities;
pub(crate) mod events;
mod halves;
pub(crate) mod link;
pub(crate) mod linux;
pub(crate) mod mcu;
mod peripheral_words;
mod session;
pub(crate) mod wiring;

use super::{
    library::{self, LibraryRobot},
    no_link, Class, EmulatedPair, Processors, RunningRobot, SessionOption, Setup,
};
use crate::{
    description::Robot,
    session::{SlotId, SlotImage},
};
use capabilities::{alone_for, board_slots, emulated_for, on_slots};
use std::collections::BTreeMap;

/// The Linux processor brings its options with it; the MCU alone publishes
/// samples at an interval a session may choose.
fn takes(robot: &Robot, images: &BTreeMap<SlotId, SlotImage>) -> &'static [SessionOption] {
    use SessionOption::*;
    let [linux, _] = board_slots(robot);
    match images.get(&SlotId(linux)) {
        None => &[SampleInterval, BoardAccess, StandIn],
        Some(SlotImage::RegisterLibrary { .. }) => &[SerialCoupling, BoardAccess],
        Some(_) => &[
            SerialCoupling,
            BoardAccess,
            Speed,
            MapSaving,
            MagneticField,
            TimedPress,
            SlamRecording,
            ChipId,
        ],
    }
}

/// The robot's buttons and the panel keys they are.
const BUTTONS: [(&str, char); 3] = [("start", 'A'), ("dock", 'B'), ("spot", 'C')];

/// What the board's transfers and edges are on, in the order the two halves
/// number them from 1; `ap.` and `mcu.` stand for the processors' slots.
const PIN_CHANNELS: [&str; 14] = [
    "mcu.usart1.tx",
    "mcu.usart2.tx",
    "mcu.usart2.rx",
    "mcu.spi2",
    "mcu.imu.drdy",
    "mcu.encoder.left",
    "mcu.encoder.right",
    library::KEYS,
    library::BUMPERS,
    "ap.uart0.tx",
    "ap.uart0.rx",
    "ap.scanner",
    "ap.two_wire",
    "ap.supply",
];

pub(crate) const CLASS: Class = Class {
    board: "s50_mainboard",
    emulated: true,
    register_libraries: true,
    chip_id: true,
    takes,
    open,
    link: no_link,
    pin_channels,
    pair: Some(&PAIR),
};

pub(super) const PAIR: EmulatedPair = EmulatedPair {
    capabilities: |robot, start_press_at| emulated_for(&board_slots(robot), start_press_at),
    motion_alone: |robot, image, stand_in| alone_for(&board_slots(robot), image, stand_in),
};

fn pin_channels(robot: &Robot) -> Vec<String> {
    let slots = board_slots(robot);
    PIN_CHANNELS.iter().map(|id| on_slots(id, &slots)).collect()
}

fn open(setup: Setup) -> Result<Box<dyn RunningRobot>, Error> {
    Ok(match &setup.processors {
        Processors::Libraries(_) => Box::new(LibraryRobot::open(setup)?),
        Processors::Images { robot, images, .. }
            if !images.contains_key(&board_slots(robot)[0]) =>
        {
            Box::new(alone::Alone::open(setup)?)
        }
        Processors::Images { .. } => Box::new(session::Running::open(setup)?),
    })
}
