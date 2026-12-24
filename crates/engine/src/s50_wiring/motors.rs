// SPDX-License-Identifier: Apache-2.0
//! The motor bridges and switches read from the timers and pins, and the
//! shunts and tachometer put at their pins. Readback uses peripheral state
//! only.
use crate::{
    processor::{Processor, Value},
    robot::Robot,
    s50_wiring::pinout::{Level, Pinout},
    sensors::motors::{Drive, Feedback, Load},
};
use std::sync::Arc;

fn high(chip: &dyn Processor, pin: crate::processor::Point) -> bool {
    chip.get(pin) == Value::Level(true)
}

fn forward(chip: &dyn Processor, direction: Level) -> bool {
    high(chip, direction.point) == direction.active_high
}

/// An unpowered bridge is open.
pub(crate) fn bridge_enabled(chip: &dyn Processor, pinout: &Pinout) -> bool {
    high(chip, pinout.motor_power)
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

/// What the board drives, the wheels with `wheels`. The other three outputs
/// use PWM magnitude, including when a brush reverses.
fn drive(chip: &dyn Processor, pinout: &Pinout, wheels: [f64; 2]) -> Drive {
    let brushes = bridge_enabled(chip, pinout);
    let brush = |i: usize| {
        let duty = if brushes { pwm(chip, pinout.brush_pwm[i]).unwrap_or(0.0) } else { 0.0 };
        if forward(chip, pinout.brush_direction[i]) { duty } else { -duty }
    };
    let cleaning = [pwm(chip, pinout.fan_pwm).unwrap_or(0.0), brush(0), brush(1)];
    Drive { wheels, cleaning, fan_powered: high(chip, pinout.fan_power) }
}

/// Sample the motors at a physics boundary and put the readings at the pins.
pub(crate) fn sample(chip: &mut dyn Processor, pinout: &Pinout, feedback: &mut Feedback, wheels: [f64; 2], load: Load) {
    let Some(sampled) = feedback.sample(&drive(chip, pinout, wheels), &load) else { return };
    for (at, share) in pinout.currents.into_iter().zip(sampled.sense) {
        chip.set(at, Value::Share(share));
    }
    set_tach(chip, pinout, sampled.tach);
}

pub(crate) fn tach(chip: &mut dyn Processor, pinout: &Pinout, feedback: &mut Feedback, now: u64) {
    let level = feedback.tach(now);
    set_tach(chip, pinout, level);
}

fn set_tach(chip: &mut dyn Processor, pinout: &Pinout, level: Option<bool>) {
    if let Some(high) = level {
        chip.set(pinout.fan_tach, Value::Level(high));
    }
}

/// The motors' sense circuits at power-up or after a reset, which can fall
/// between physics boundaries: the drive levels of `now` are at the pins before
/// the first conversion, even if the span grid survives.
pub(crate) fn connect(chip: &mut dyn Processor, pinout: &Pinout, now: u64, robot: Arc<Robot>) -> Feedback {
    let mut feedback = Feedback::new(robot, now);
    if feedback.robot.motor_feedback.is_some() {
        set_tach(chip, pinout, Some(false));
        let wheels = read_drive(chip, pinout);
        sample(chip, pinout, &mut feedback, wheels, Load::default());
    }
    feedback
}

#[cfg(test)]
mod tests;
