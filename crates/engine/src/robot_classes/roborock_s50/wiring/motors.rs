// SPDX-License-Identifier: Apache-2.0
//! The motor bridges and switches read from the timers and pins. Readback uses
//! peripheral state only.
use crate::{
    processor::Level,
    processor::{Processor, Reading, Value},
    robot_classes::roborock_s50::wiring::pinout::Pinout,
};

fn forward(chip: &dyn Processor, direction: Level) -> bool {
    chip.get(direction.point).high() == direction.active_high
}

/// An unpowered bridge is open.
pub(crate) fn bridge_enabled(chip: &dyn Processor, pinout: &Pinout) -> bool {
    chip.get(pinout.motor_power).high()
}

/// The PWM fraction of a timer output; none while it supplies no power.
fn pwm(chip: &dyn Processor, out: crate::processor::Point) -> Option<f64> {
    match chip.get(out) {
        Value::Share(share) => Some(share),
        _ => None,
    }
}

/// Signed PWM fractions at the two wheel outputs. This is an electrical
/// command, not actual wheel speed. Interoperability analysis of M4.0.0: the
/// direction bits match the encoder interrupts.
pub(crate) fn read_drive(chip: &dyn Processor, pinout: &Pinout) -> [f64; 2] {
    // Shared power on the motor rail is inferred from OEM enable/disable order.
    if !bridge_enabled(chip, pinout) {
        return [0.0; 2];
    }
    std::array::from_fn(|i| match pwm(chip, pinout.wheel_pwm[i]) {
        Some(fraction) if forward(chip, pinout.wheel_direction[i]) => fraction,
        Some(fraction) => -fraction,
        None => 0.0,
    })
}

/// Signed PWM fractions of the fan, the main brush and the side brush. The
/// outputs use PWM magnitude, also when a brush reverses.
pub(crate) fn cleaning(chip: &dyn Processor, pinout: &Pinout) -> [f64; 3] {
    let brushes = bridge_enabled(chip, pinout);
    let brush = |i: usize| {
        let duty = if brushes {
            pwm(chip, pinout.brush_pwm[i]).unwrap_or(0.0)
        } else {
            0.0
        };
        if forward(chip, pinout.brush_direction[i]) {
            duty
        } else {
            -duty
        }
    };
    [pwm(chip, pinout.fan_pwm).unwrap_or(0.0), brush(0), brush(1)]
}

#[cfg(test)]
mod tests;
