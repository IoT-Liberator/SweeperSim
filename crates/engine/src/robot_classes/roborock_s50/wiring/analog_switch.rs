// SPDX-License-Identifier: Apache-2.0
//! The one analog switch beside the chip, which the wall receiver and the
//! battery board share: what stands at each of its inputs. The chip's own
//! writes to the select lines choose among them, also between two slices.

use crate::{
    dock::Charging,
    processor::{stm32f103::VDDA, Processor, Value},
    robot_classes::roborock_s50::wiring::{circuits::Points, power::PowerSection},
};

/// Put `wall` on the inputs of its select phase and the battery board's sources
/// on the others, as 12-bit codes of the converter.
pub(crate) fn show(
    chip: &mut dyn Processor,
    points: &Points,
    wall_phase: [bool; 2],
    wall: Option<u16>,
    board: Option<(&PowerSection, &Charging)>,
) {
    let Some(switch) = points.switch else { return };
    for (i, &source) in switch.inputs.iter().enumerate() {
        let pair = [i & 2 != 0, i & 1 != 0];
        let level = if pair == wall_phase {
            wall
        } else {
            board.and_then(|(b, charging)| b.switched(&charging.battery, pair, i & 4 != 0))
        };
        let volts = level.map(|code| f64::from(code) / 4096. * VDDA);
        chip.set(
            source,
            volts.map_or(Value::Open, |v| Value::Numbers(vec![v])),
        );
    }
}
