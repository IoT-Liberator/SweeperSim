// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::processor::stm32f103::F103;

const TIM4: u32 = 0x4000_0800;
const TIM5: u32 = 0x4000_0c00;
const PE_ODR: u32 = 0x4001_180c;

/// The fan and both brushes at 60 %, powered.
fn cleaning_chip() -> F103 {
    let mut chip = F103::default();
    let m = &mut chip.mcu;
    m.init();
    m.periph_write(0x4002_1018, 4, (1 << 2) | (1 << 4) | (1 << 6));
    m.periph_write(0x4002_101c, 4, 0b1100);
    m.periph_write(0x4001_080c, 4, 1 << 11);
    m.periph_write(PE_ODR, 4, 4);
    for timer in [TIM4, TIM5] {
        m.periph_write(timer + 0x2c, 4, 99);
        m.periph_write(timer + 0x20, 4, 0x110);
        m.periph_write(timer + 0x38, 4, 60);
        m.periph_write(timer + 0x3c, 4, 60);
        m.periph_write(timer, 4, 1);
    }
    chip
}

#[test]
fn the_pins_gate_and_sign_the_cleaning_motors() {
    let chip = cleaning_chip();
    let m = &chip.mcu;
    let pinout = Pinout::resolve(crate::robot::s50()).unwrap();
    let read = || drive(&chip, &pinout, [0.; 2]);
    assert_eq!((read().cleaning, read().fan_powered), ([0.6; 3], true));
    m.periph_write(0x4001_080c, 4, (1 << 11) | (1 << 8));
    m.periph_write(0x4001_100c, 4, 1 << 12);
    assert_eq!(read().cleaning, [0.6, -0.6, -0.6]);
    m.periph_write(PE_ODR, 4, 0);
    m.periph_write(0x4001_080c, 4, 0);
    assert_eq!((read().cleaning, read().fan_powered), ([0.6, 0.0, 0.0], false));
}
