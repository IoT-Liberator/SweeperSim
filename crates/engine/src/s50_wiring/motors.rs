// SPDX-License-Identifier: Apache-2.0
//! The motor bridges and switches read from the timers and pins, and the
//! shunts and tachometer put at their pins. Readback uses peripheral state
//! only.
use crate::{
    robot::Robot,
    s50_wiring::{code, pinout::{Level, Pinout, TimerOut}},
    sensors::motors::{Drive, Feedback, Load},
};
use s50_stm32::Mcu;
use std::sync::Arc;

fn forward(mcu: &Mcu, direction: Level) -> bool {
    direction.pin.output(mcu) == direction.active_high
}

/// An unpowered bridge is open.
pub(crate) fn bridge_enabled(mcu: &Mcu, pinout: &Pinout) -> bool {
    pinout.motor_power.output(mcu)
}

/// The PWM fraction of a timer output; none while its timer is stopped or the
/// channel disconnected, which supplies no power.
fn pwm(mcu: &Mcu, out: TimerOut) -> Option<f64> {
    let peek = |offset| mcu.periph_peek(out.base + offset).unwrap_or_default();
    if peek(0) & 1 == 0 || peek(0x20) & (1 << (4 * (out.channel - 1))) == 0 {
        return None;
    }
    let period = f64::from(peek(0x2c)) + 1.0;
    Some((f64::from(peek(0x30 + 4 * out.channel)) / period).min(1.0))
}

/// Signed PWM fractions at the two wheel outputs. This is an electrical
/// command, not actual wheel speed. Interoperability analysis of M4.0.0: the
/// direction bits match the encoder interrupts.
pub(crate) fn read_drive(mcu: &Mcu, pinout: &Pinout) -> [f64; 2] {
    // Shared power on the motor rail is inferred from OEM enable/disable order.
    if !bridge_enabled(mcu, pinout) {
        return [0.0; 2];
    }
    std::array::from_fn(|i| match pwm(mcu, pinout.wheel_pwm[i]) {
        Some(fraction) if forward(mcu, pinout.wheel_direction[i]) => fraction,
        Some(fraction) => -fraction,
        None => 0.0,
    })
}

/// What the board drives, the wheels with `wheels`. The other three outputs
/// use PWM magnitude, including when a brush reverses.
fn drive(mcu: &Mcu, pinout: &Pinout, wheels: [f64; 2]) -> Drive {
    let brushes = bridge_enabled(mcu, pinout);
    let brush = |i: usize| {
        let duty = if brushes { pwm(mcu, pinout.brush_pwm[i]).unwrap_or(0.0) } else { 0.0 };
        if forward(mcu, pinout.brush_direction[i]) { duty } else { -duty }
    };
    let cleaning = [pwm(mcu, pinout.fan_pwm).unwrap_or(0.0), brush(0), brush(1)];
    Drive { wheels, cleaning, fan_powered: pinout.fan_power.output(mcu) }
}

/// Sample the motors at a physics boundary and put the readings at the pins.
pub(crate) fn sample(mcu: &Mcu, pinout: &Pinout, feedback: &mut Feedback, wheels: [f64; 2], load: Load) {
    let Some(sampled) = feedback.sample(&drive(mcu, pinout, wheels), &load) else { return };
    for (at, share) in pinout.currents.into_iter().zip(sampled.sense) {
        mcu.gpio_set_analog(at.port, at.pin, code(share).into());
    }
    set_tach(mcu, pinout, sampled.tach);
}

pub(crate) fn tach(mcu: &Mcu, pinout: &Pinout, feedback: &mut Feedback, now: u64) {
    set_tach(mcu, pinout, feedback.tach(now));
}

fn set_tach(mcu: &Mcu, pinout: &Pinout, level: Option<bool>) {
    if let Some(high) = level {
        mcu.gpio_set_input(pinout.fan_tach.port, pinout.fan_tach.pin, high);
    }
}

/// The motors' sense circuits at power-up or after a reset, which can fall
/// between physics boundaries: the drive levels of `now` are at the pins before
/// the first conversion, even if the span grid survives.
pub(crate) fn connect(mcu: &Mcu, pinout: &Pinout, now: u64, robot: Arc<Robot>) -> Feedback {
    let mut feedback = Feedback::new(robot, now);
    if feedback.robot.motor_feedback.is_some() {
        set_tach(mcu, pinout, Some(false));
        sample(mcu, pinout, &mut feedback, read_drive(mcu, pinout), Load::default());
    }
    feedback
}

#[cfg(test)]
mod tests;
