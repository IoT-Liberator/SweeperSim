// SPDX-License-Identifier: Apache-2.0
//! The motor bridges and switches read from the timers and pins, and the
//! shunts and tachometer put at their pins. Readback uses peripheral state
//! only.
use crate::{robot::Robot, sensors::motors::{Drive, Feedback, Load}};
use s50_stm32::Mcu;
use std::sync::Arc;

const TIM3: u32 = 0x4000_0400;
const TIM4: u32 = 0x4000_0800;
const TIM5: u32 = 0x4000_0c00;
const PE_ODR: u32 = 0x4001_180c;
/// ADC port and pin of the current sense of the left wheel, right wheel, fan,
/// main brush and side brush.
const SHUNTS: [(u32, u32); 5] = [(2, 1), (2, 2), (2, 0), (2, 3), (0, 3)];
/// PC9, TIM8 CH4.
const TACH: (u32, u32) = (2, 9);

/// PA11 enables the common motor rail. An unpowered bridge is open.
pub(crate) fn bridge_enabled(mcu: &Mcu) -> bool {
    mcu.periph_peek(0x4001_080c).unwrap_or_default() & (1 << 11) != 0
}

/// Signed TIM3 PWM fractions at the two OEM wheel outputs. This is an
/// electrical command, not actual wheel speed. Interoperability analysis of
/// M4.0.0: the drive outputs are CCR4/PB1 and CCR3/PB0, and the direction
/// bits match the encoder interrupts.
pub(crate) fn read_drive(mcu: &Mcu) -> [f64; 2] {
    let periph_peek = |addr| mcu.periph_peek(addr);
    let peek = |offset| periph_peek(TIM3 + offset).unwrap_or_default();
    // Shared power on PA11 is inferred from OEM enable/disable order.
    if !bridge_enabled(mcu) || peek(0) & 1 == 0 {
        return [0.0; 2];
    }
    let period = f64::from(peek(0x2c)) + 1.0;
    let enabled = peek(0x20);
    let direction = periph_peek(PE_ODR).unwrap_or_default();
    let duty = |offset: u32, shift: u32, forward: bool| {
        if enabled & (1u32 << shift) == 0u32 {
            return 0.0;
        }
        let fraction = (f64::from(peek(offset)) / period).min(1.0);
        if forward {
            fraction
        } else {
            -fraction
        }
    };
    [
        duty(0x40, 12, direction & 0x80 != 0),
        duty(0x3c, 8, direction & 0x10 == 0),
    ]
}

/// The other three outputs use PWM magnitude, including when a brush
/// reverses. A disabled timer or disconnected channel supplies no power.
fn pwm(mcu: &Mcu, timer: u32, channel: u32) -> f64 {
    let peek = |offset| mcu.periph_peek(timer + offset).unwrap_or_default();
    if peek(0) & 1 == 0 || peek(0x20) & (1 << (4 * (channel - 1))) == 0 {
        return 0.0;
    }
    let period = f64::from(peek(0x2c)) + 1.0;
    (f64::from(peek(0x30 + 4 * channel)) / period).min(1.0)
}

/// What the board drives, the wheels with `wheels`. PE2 powers the fan.
fn drive(mcu: &Mcu, wheels: [f64; 2]) -> Drive {
    let brushes = bridge_enabled(mcu);
    let fan_powered = mcu.periph_peek(PE_ODR).unwrap_or_default() & (1 << 2) != 0;
    let brush = |channel| if brushes { pwm(mcu, TIM4, channel) } else { 0.0 };
    // A low direction output is forward: PA8 main brush, PC12 side brush.
    let signed = |duty: f64, port: u32, pin: u32| {
        if mcu.periph_peek(port + 12).unwrap_or_default() & (1 << pin) != 0 { -duty } else { duty }
    };
    let cleaning = [pwm(mcu, TIM5, 2), signed(brush(2), 0x4001_0800, 8), signed(brush(3), 0x4001_1000, 12)];
    Drive { wheels, cleaning, fan_powered }
}

/// Sample the motors at a physics boundary and put the readings at the pins.
pub(crate) fn sample(mcu: &Mcu, feedback: &mut Feedback, wheels: [f64; 2], load: Load) {
    let Some(sampled) = feedback.sample(&drive(mcu, wheels), &load) else { return };
    for ((port, pin), level) in SHUNTS.into_iter().zip(sampled.shunts) {
        mcu.gpio_set_analog(port, pin, level);
    }
    set_tach(mcu, sampled.tach);
}

pub(crate) fn tach(mcu: &Mcu, feedback: &mut Feedback, now: u64) {
    set_tach(mcu, feedback.tach(now));
}

fn set_tach(mcu: &Mcu, level: Option<bool>) {
    if let Some(high) = level {
        mcu.gpio_set_input(TACH.0, TACH.1, high);
    }
}

/// The motors' sense circuits at power-up or after a reset, which can fall
/// between physics boundaries: the drive levels of `now` are at the pins before
/// the first conversion, even if the span grid survives.
pub(crate) fn connect(mcu: &Mcu, now: u64, robot: Arc<Robot>) -> Feedback {
    let mut feedback = Feedback::new(robot, now);
    if feedback.robot.motor_feedback.is_some() {
        set_tach(mcu, Some(false));
        sample(mcu, &mut feedback, read_drive(mcu), Load::default());
    }
    feedback
}

#[cfg(test)]
mod tests;
