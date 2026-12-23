// SPDX-License-Identifier: Apache-2.0
//! The floor emitters' strobe and the receivers on their ADC pins.
use crate::{s50_wiring::pinout::Pinout, sensors::floor::Floor};
use s50_stm32::Mcu;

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

/// What stands at the receivers' pins, where anything has been put there.
pub(crate) fn readings(mcu: &Mcu, pinout: &Pinout) -> [Option<u16>; 4] {
    pinout.cliff.map(|at| mcu.sys().p.gpio.borrow().analog_pin_value(at.port as _, at.pin as _))
}

/// Put what the receivers read at their pins. Once per batch of the bench.
pub(crate) fn update(mcu: &Mcu, pinout: &Pinout, floor: &mut Floor, ground: [bool; 4]) {
    let Some(codes) = floor.sample(ground, lit(mcu, pinout)) else { return };
    for (at, code) in pinout.cliff.into_iter().zip(codes) {
        mcu.gpio_set_analog(at.port, at.pin, code);
    }
}

#[cfg(test)]
mod tests;
