// SPDX-License-Identifier: Apache-2.0
//! The wheel encoders in TLV 7 wire order, left then right. Each rising edge
//! is one count. The MCU determines its sign from the motor direction outputs
//! at the ISR. Do not synthesize quadrature or write the MCU's counters or IRQ
//! masks.
use crate::{
    processor::{Processor, Value},
    robot_classes::roborock_s50::wiring::pinout::Pinout,
};

/// Drive both inputs low before any pulses are scheduled.
pub(crate) fn init(chip: &mut dyn Processor, pinout: &Pinout) {
    set_level(chip, pinout, 0, false);
    set_level(chip, pinout, 1, false);
}

/// Set one physical level at the current virtual time. The GPIO/AFIO/EXTI
/// models apply edge selection and masks programmed by the guest.
pub(crate) fn set_level(chip: &mut dyn Processor, pinout: &Pinout, channel: usize, high: bool) {
    chip.set(pinout.encoders[channel], Value::Level(high));
}
