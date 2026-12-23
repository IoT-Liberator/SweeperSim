// SPDX-License-Identifier: Apache-2.0
//! The wheel encoders in TLV 7 wire order, left then right. Each rising edge
//! is one count. The MCU determines its sign from the motor direction outputs
//! at the ISR. Do not synthesize quadrature or write the MCU's counters or IRQ
//! masks.
use s50_stm32::Mcu;

const GPIO_E: u32 = 4;
const PINS: [u32; 2] = [9, 11];

/// Drive both inputs low before any pulses are scheduled.
pub(crate) fn init(mcu: &Mcu) {
    set_level(mcu, 0, false);
    set_level(mcu, 1, false);
}

/// Set one physical level at the current virtual time. The GPIO/AFIO/EXTI
/// models apply edge selection and masks programmed by the guest.
pub(crate) fn set_level(mcu: &Mcu, channel: usize, high: bool) {
    mcu.gpio_set_input(GPIO_E, PINS[channel], high);
}
