// SPDX-License-Identifier: Apache-2.0
//! The board view as an emulated run has it: read from the peripheral block
//! that the firmware drives.
use crate::pins::Board;
use crate::session::Removable;
use crate::{
    robot_classes::roborock_s50::wiring::floor,
    sensors::board_view::{self, ChargingSide, Readings, Switched},
    McuHalf,
};

/// `wall` is the wall receiver's code, `wheel_current_a` and `fan_tach_hz`
/// what the motors' sense shows.
pub(crate) fn view(
    bench: &McuHalf,
    wall: Option<u16>,
    wheel_current_a: [f64; 2],
    fan_tach_hz: u32,
) -> Board {
    let chip = &bench.chip;
    let keys = &bench.world.switches;
    board_view::view(Readings {
        cliff_adc: floor::readings(chip, &bench.pinout, &bench.robot).map(|code| code.unwrap_or(0)),
        wall_adc: wall.unwrap_or(0),
        wheel_current_a,
        fan_tach_hz,
        switched: Switched {
            bin_removed: !keys.fitted(Removable::DustBin),
            cap: keys.cap(),
            wheel_drop: keys.lifted,
        },
        charging_side: bench.power.as_ref().zip(bench.world.charging.as_ref()).map(
            |(board, charging)| ChargingSide {
                charging,
                contact: board.contact(chip),
                supply_on: board.supply_on(chip),
                ir_levels: board.receivers(chip),
                pack: board.pack_levels(chip),
            },
        ),
    })
}
