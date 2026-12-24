// SPDX-License-Identifier: Apache-2.0
//! The floor emitters' strobe and the receivers on their ADC pins.
use crate::{robot::Robot, s50_wiring::{code, pinout::Pinout}};
use s50_stm32::Mcu;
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

/// The strobe is a GPIO output normally. The wheel service sequence selects
/// its remapped timer channel, active during the PWM1 high half of each period.
fn lit(mcu: &Mcu, pinout: &Pinout) -> bool {
    let (at, out) = pinout.floor_emitter;
    let cr = at.register(4 * (at.pin / 8));
    let config = (mcu.periph_peek(cr).unwrap_or_default() >> (4 * (at.pin % 8))) & 15;
    if !(9..=11).contains(&config) {
        return at.output(mcu);
    }
    let pwm1 = out.mode(mcu) & 0x73 == 0x60;
    if !out.reaches(mcu, at) || !out.enabled(mcu) || !pwm1 {
        return false;
    }
    (out.register(mcu, 0x24) < out.compare(mcu)) ^ out.inverted(mcu)
}

/// The order in which the board's view and the firmware interface give the
/// floor receivers.
const SLOTS: [&str; 4] = ["cliff_front_left", "cliff_front_right", "cliff_side_left", "cliff_side_right"];

/// The sensor, counted in the description's order, of each of those four.
pub(crate) fn slots(robot: &Robot) -> [Option<usize>; 4] {
    SLOTS.map(|name| robot.floor_sensors().position(|s| s.name == name))
}

/// What stands at the four receivers' pins, where anything has been put there.
pub(crate) fn readings(mcu: &Mcu, pinout: &Pinout, robot: &Robot) -> [Option<u16>; 4] {
    slots(robot).map(|sensor| {
        let at = pinout.floor[sensor?];
        mcu.sys().p.gpio.borrow().analog_pin_value(at.port as _, at.pin as _)
    })
}

/// Put what the receivers read at their pins, when that changed. Once per
/// batch of the bench.
pub(crate) fn update(mcu: &Mcu, pinout: &Pinout, floor: &mut Floor, ground: [bool; 8]) {
    let lit = lit(mcu, pinout);
    let returns = ground.map(|present| present && lit);
    if floor.last == Some(returns) {
        return;
    }
    floor.last = Some(returns);
    for (at, returned) in pinout.floor.iter().zip(returns) {
        // A lit emitter over floor is what returns light.
        mcu.gpio_set_analog(at.port, at.pin, reading(returned, true).into());
    }
}

#[cfg(test)]
mod tests;
