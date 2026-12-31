// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::processor::stm32f103::F103;

#[test]
fn pd15_service_pwm_follows_remap_and_yields_to_gpio() {
    let mut chip = F103::default();
    chip.mcu.init();
    let mut floor = Floor::default();
    let pinout = Pinout::resolve(crate::description::s50()).unwrap();
    let mut levels = |chip: &mut F103| {
        update(
            chip,
            &pinout,
            &mut floor,
            [true, false, true, true, true, true, true, true],
        );
        [(2, 5), (0, 4)].map(|(port, pin)| {
            chip.mcu
                .sys()
                .p
                .gpio
                .borrow()
                .analog_pin_value(port, pin)
                .unwrap()
        })
    };
    // TIM4_CH4, 400 Hz in board ticks. ODR remains low during PWM.
    const TIM4: u32 = 0x4000_0800;
    chip.mcu.periph_write(0x4001_1404, 4, 0xb444_4444);
    for (off, value) in [
        (0x28, 99),
        (0x2c, 1799),
        (0x40, 900),
        (0x1c, 6 << 12),
        (0x20, 1 << 12),
        (0, 1),
    ] {
        chip.mcu.periph_write(TIM4 + off, 4, value);
    }
    assert_eq!(levels(&mut chip), [300, 300]); // still on PB9
    chip.mcu.periph_write(0x4001_0004, 4, 1 << 12);
    assert_eq!(levels(&mut chip), [2300, 300]);
    chip.mcu.step_batch(89_999);
    assert_eq!(levels(&mut chip), [2300, 300]);
    chip.mcu.step_batch(1);
    assert_eq!(levels(&mut chip), [300, 300]);
    chip.mcu.step_batch(90_000);
    assert_eq!(levels(&mut chip), [2300, 300]);
    chip.mcu.periph_write(TIM4 + 0x20, 4, 0);
    assert_eq!(levels(&mut chip), [300, 300]);
    chip.mcu.periph_write(0x4001_1404, 4, 0x3444_4444);
    chip.mcu.periph_write(0x4001_140c, 4, 1 << 15);
    assert_eq!(levels(&mut chip), [2300, 300]);
}
