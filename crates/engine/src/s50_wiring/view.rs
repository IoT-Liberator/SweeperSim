// SPDX-License-Identifier: Apache-2.0
//! The board view as an emulated run has it: read from the peripheral block
//! that the firmware drives.
use crate::{
    s50_wiring::{floor, pinout::Pinout, power::Power},
    sensors::board_view::{self, Readings, Station, Switched},
};
use crate::robot::Robot;
use s50_stm32::Mcu;
use sweepersim_sil::io::Board;

pub(crate) fn view(
    mcu: &Mcu,
    pinout: &Pinout,
    robot: &Robot,
    tick: u64,
    power: Option<&Power>,
    wall: Option<u16>,
    switched: Switched,
    wheel_current_a: [f64; 2],
    fan_tach_hz: u32,
) -> Board {
    board_view::view(Readings {
        tick,
        cliff_adc: floor::readings(mcu, pinout, robot).map(|code| code.unwrap_or(0)),
        wall_adc: wall.unwrap_or(0),
        wheel_current_a,
        fan_tach_hz,
        switched,
        station: power.map(|board| Station {
            charging: &board.charging,
            contact: board.contact(mcu),
            supply_on: board.supply_on(mcu),
            ir_levels: board.receivers(mcu),
            pack: board.pack_levels(mcu),
        }),
    })
}
