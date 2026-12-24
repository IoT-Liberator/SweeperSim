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

/// The readings last put at the pins.
#[derive(Default)]
pub(crate) struct Floor {
    last: Option<Vec<u16>>,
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
    let timer = |offset| mcu.periph_peek(out.base + offset).unwrap_or_default();
    let channel = out.channel - 1;
    let enable = timer(0x20) >> (4 * channel);
    let mode = (timer(0x18 + channel / 2 * 4) >> (channel % 2 * 8)) & 0x73;
    let routed = mcu.tim_chan_pin(out.timer, channel as u8) == (at.port << 4 | at.pin) as i32;
    if !routed || timer(0x00) & 1 == 0 || enable & 1 == 0 || mode != 0x60 {
        return false;
    }
    (timer(0x24) < timer(0x34 + 4 * channel)) ^ (enable & 2 != 0)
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
    let readings: Vec<u16> = ground[..pinout.floor.len()].iter().map(|&present| reading(present, lit)).collect();
    if floor.last.as_ref() == Some(&readings) {
        return;
    }
    for (at, &level) in pinout.floor.iter().zip(&readings) {
        mcu.gpio_set_analog(at.port, at.pin, level.into());
    }
    floor.last = Some(readings);
}

#[cfg(test)]
mod tests;
