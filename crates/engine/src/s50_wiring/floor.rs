// SPDX-License-Identifier: Apache-2.0
//! The floor emitters' strobe on PD15 and the receivers on their ADC pins.
use crate::sensors::floor::Floor;
use s50_stm32::Mcu;

/// ADC port and pin of the left front, right front, left side and right side
/// receiver.
const RECEIVERS: [(u32, u32); 4] = [(2, 5), (0, 4), (2, 4), (0, 7)];

/// PD15 is a GPIO strobe normally. The wheel service sequence selects
/// remapped TIM4_CH4, active during the PWM1 high half of each period.
fn lit(mcu: &Mcu) -> bool {
    let config = mcu.periph_peek(0x4001_1404).unwrap_or_default() >> 28;
    if !(9..=11).contains(&config) {
        return mcu.periph_peek(0x4001_140c).unwrap_or_default() & (1 << 15) != 0;
    }
    let tim4 = |offset| mcu.periph_peek(0x4000_0800u32 + offset).unwrap_or_default();
    let enable = tim4(0x20) >> 12;
    let mode = (tim4(0x1c) >> 8) & 0x73;
    if mcu.tim_chan_pin(4, 3) != 0x3f || tim4(0x00) & 1 == 0 || enable & 1 == 0 || mode != 0x60 {
        return false;
    }
    (tim4(0x24) < tim4(0x40)) ^ (enable & 2 != 0)
}

/// What stands at the receivers' pins, where anything has been put there.
pub(crate) fn readings(mcu: &Mcu) -> [Option<u16>; 4] {
    RECEIVERS.map(|(port, pin)| mcu.sys().p.gpio.borrow().analog_pin_value(port as _, pin as _))
}

/// Put what the receivers read at their pins. Once per batch of the bench.
pub(crate) fn update(mcu: &Mcu, floor: &mut Floor, ground: [bool; 4]) {
    let Some(codes) = floor.sample(ground, lit(mcu)) else { return };
    for ((port, pin), code) in RECEIVERS.into_iter().zip(codes) {
        mcu.gpio_set_analog(port, pin, code);
    }
}

#[cfg(test)]
mod tests;
