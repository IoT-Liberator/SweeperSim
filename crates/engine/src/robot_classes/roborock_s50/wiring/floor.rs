// SPDX-License-Identifier: Apache-2.0
//! The floor emitters' strobe and the receivers on their ADC pins.
use crate::{
    description::Robot,
    processor::{Processor, Value},
    robot_classes::roborock_s50::wiring::{code, pinout::Pinout},
};
use sweepersim_parts::Reflective;

/// The converter's reference, and the synthetic levels of the receivers in the
/// dark and over floor, V.
const REFERENCE_V: f64 = 3.3;
const DARK_V: f64 = 300. / 4096. * REFERENCE_V;
const FLOOR_V: f64 = 2300. / 4096. * REFERENCE_V;

/// What one receiver reads: `present` says whether there is floor below it,
/// `lit` whether the emitters shine.
pub(crate) fn reading(present: bool, lit: bool) -> u16 {
    let mut sensor = Reflective::new(DARK_V);
    if present {
        sensor.set_reflection(FLOOR_V);
    }
    code(sensor.volts(lit) / REFERENCE_V)
}

/// Which receivers saw light when the pins were last written.
#[derive(Default)]
pub(crate) struct Floor {
    last: Option<[bool; 8]>,
}

/// The order in which the board's view and the firmware interface give the
/// floor receivers.
const RECEIVERS: [&str; 4] = [
    "cliff_front_left",
    "cliff_front_right",
    "cliff_side_left",
    "cliff_side_right",
];

/// The sensor, counted in the description's order, of each of those four.
pub(crate) fn receivers(robot: &Robot) -> [Option<usize>; 4] {
    RECEIVERS.map(|name| robot.floor_sensors().position(|s| s.name == name))
}

/// What stands at the four receivers' pins, where anything has been put there.
pub(crate) fn readings(chip: &dyn Processor, pinout: &Pinout, robot: &Robot) -> [Option<u16>; 4] {
    receivers(robot).map(|sensor| match chip.get(pinout.floor[sensor?]) {
        Value::Share(share) => Some(code(share)),
        _ => None,
    })
}

/// Put what the receivers read at their pins, when that changed. Once per
/// batch of the bench.
pub(crate) fn update(
    chip: &mut dyn Processor,
    pinout: &Pinout,
    floor: &mut Floor,
    ground: [bool; 8],
) {
    let lit = chip.get(pinout.floor_emitter) == Value::Level(true);
    let returns = ground.map(|present| present && lit);
    if floor.last == Some(returns) {
        return;
    }
    floor.last = Some(returns);
    for (&at, returned) in pinout.floor.iter().zip(returns) {
        // A lit emitter over floor is what returns light.
        chip.set(at, Value::Share(f64::from(reading(returned, true)) / 4096.));
    }
}

#[cfg(test)]
mod tests;
