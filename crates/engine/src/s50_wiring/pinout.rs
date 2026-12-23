// SPDX-License-Identifier: Apache-2.0
//! Where each signal of the S50's board meets its microcontroller: the
//! `sim:wires` of the description, resolved to pins, timer outputs and serial
//! ports of the STM32F103.

use crate::robot::{Robot, Role, Wire};
use s50_stm32::{peripherals::gpio::parse_pin_name, Mcu};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Pin {
    /// 0 is port A.
    pub port: u32,
    pub pin: u32,
}

impl Pin {
    /// The register at `offset` in this pin's GPIO port.
    pub(crate) fn register(self, offset: u32) -> u32 {
        0x4001_0800 + 0x400 * self.port + offset
    }

    /// The level the port's output register holds for this pin.
    pub(crate) fn output(self, mcu: &Mcu) -> bool {
        mcu.periph_peek(self.register(0x0c)).unwrap_or_default() & (1 << self.pin) != 0
    }
}

/// One compare channel of a timer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct TimerOut {
    pub base: u32,
    pub timer: u8,
    /// 1 to 4.
    pub channel: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Serial {
    pub base: u32,
    pub number: u8,
}

impl Serial {
    /// Whether the port's bus clock is on. USART1 is on APB2; the others are
    /// on APB1.
    pub(crate) fn clocked(self, mcu: &Mcu) -> bool {
        let (register, bit) = match self.number {
            1 => (0x4002_1018, 14),
            n => (0x4002_101c, 15 + n),
        };
        mcu.periph_peek(register).unwrap_or_default() & (1 << bit) != 0
    }
}

/// A direction output and the level at which the motor runs forward.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Direction {
    pub pin: Pin,
    pub forward_high: bool,
}

/// Pairs are left then right; the currents and power outputs say their order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Pinout {
    pub encoders: [Pin; 2],
    pub wheel_pwm: [TimerOut; 2],
    pub wheel_direction: [Direction; 2],
    pub motor_power: Pin,
    pub fan_power: Pin,
    pub fan_pwm: TimerOut,
    /// Main brush, side brush.
    pub brush_pwm: [TimerOut; 2],
    pub brush_direction: [Direction; 2],
    pub fan_tach: Pin,
    /// Left wheel, right wheel, fan, main brush, side brush.
    pub currents: [Pin; 5],
    /// Voltage, current and temperature of the pack.
    pub pack: [Pin; 3],
    /// Left front, right front, left side, right side.
    pub cliff: [Pin; 4],
    pub floor_emitter: (Pin, TimerOut),
    /// Start, Home, Spot.
    pub keys: [Pin; 3],
    pub bumpers: [Pin; 2],
    /// The cap's contact on a board whose description has no switches.
    pub cap_contact: Option<Pin>,
    pub revision: [Pin; 2],
    pub lamps: [(Pin, TimerOut); 4],
    pub imu_ready: Pin,
    /// Driven by the application processor while it idles.
    pub application_idle: Pin,
    pub application_link: Serial,
    pub service_console: Serial,
}

fn pin(name: &str) -> Option<Pin> {
    parse_pin_name(name).map(|(port, pin)| Pin { port: port.into(), pin: pin.into() })
}

fn timer_out(name: &str) -> Option<TimerOut> {
    let (timer, channel) = name.strip_prefix("TIM")?.split_once("_CH")?;
    let (timer, channel): (u8, u32) = (timer.parse().ok()?, channel.parse().ok()?);
    let base = match timer {
        2 => 0x4000_0000,
        3 => 0x4000_0400,
        4 => 0x4000_0800,
        5 => 0x4000_0c00,
        8 => 0x4001_3400,
        _ => return None,
    };
    (1..=4).contains(&channel).then_some(TimerOut { base, timer, channel })
}

fn pin_and_timer(name: &str) -> Option<(Pin, TimerOut)> {
    let (at, timer) = name.split_once('/')?;
    Some((pin(at)?, timer_out(timer)?))
}

fn serial(name: &str) -> Option<Serial> {
    let (number, base) = match name {
        "USART1" => (1, 0x4001_3800),
        "USART2" => (2, 0x4000_4400),
        "USART3" => (3, 0x4000_4800),
        _ => return None,
    };
    Some(Serial { base, number })
}

impl Pinout {
    pub(crate) fn resolve(robot: &Robot) -> Result<Self, String> {
        if robot.wires.is_empty() {
            return Err("no <sim:wires>: copy the element from robots/s50/robot.sdf and change what differs".into());
        }
        let processor = robot.slot(Role::Motion).ok_or("sim:wires: the robot has no motion processor")?;
        let wire = |signal: &str| -> Result<(&Wire, &str), String> {
            let wire = robot.wires.get(signal).ok_or_else(|| format!("sim:wires: no wire for {signal}"))?;
            let at = wire.at.strip_prefix(processor).and_then(|at| at.strip_prefix(':'))
                .ok_or_else(|| format!("sim:wires: {signal}: expected {processor}:PLACE, not {:?}", wire.at))?;
            Ok((wire, at))
        };
        fn read<T>(signal: &str, at: &str, parse: fn(&str) -> Option<T>) -> Result<T, String> {
            parse(at).ok_or_else(|| format!("sim:wires: {signal}: {at:?} is not a place for it"))
        }
        let at = |signal| read(signal, wire(signal)?.1, pin);
        let out = |signal| read(signal, wire(signal)?.1, timer_out);
        let both = |signal| read(signal, wire(signal)?.1, pin_and_timer);
        let port = |signal| read(signal, wire(signal)?.1, serial);
        let direction = |signal| -> Result<Direction, String> {
            let forward_high = wire(signal)?.0.active_high
                .ok_or_else(|| format!("sim:wires: {signal}: expected active high or low"))?;
            Ok(Direction { pin: at(signal)?, forward_high })
        };
        Ok(Self {
            encoders: [at("encoder_left")?, at("encoder_right")?],
            wheel_pwm: [out("wheel_left_pwm")?, out("wheel_right_pwm")?],
            wheel_direction: [direction("wheel_left_direction")?, direction("wheel_right_direction")?],
            motor_power: at("motor_power")?,
            fan_power: at("fan_power")?,
            fan_pwm: out("fan_pwm")?,
            brush_pwm: [out("main_brush_pwm")?, out("side_brush_pwm")?],
            brush_direction: [direction("main_brush_direction")?, direction("side_brush_direction")?],
            fan_tach: at("fan_tach")?,
            currents: [
                at("wheel_left_current")?,
                at("wheel_right_current")?,
                at("fan_current")?,
                at("main_brush_current")?,
                at("side_brush_current")?,
            ],
            pack: [at("pack_voltage")?, at("pack_current")?, at("pack_temperature")?],
            cliff: [
                at("cliff_left_front")?,
                at("cliff_right_front")?,
                at("cliff_left_side")?,
                at("cliff_right_side")?,
            ],
            floor_emitter: both("floor_emitter")?,
            keys: [at("key_start")?, at("key_home")?, at("key_spot")?],
            bumpers: [at("bumper_left")?, at("bumper_right")?],
            cap_contact: robot.wires.contains_key("cap_contact").then(|| at("cap_contact")).transpose()?,
            revision: [at("board_revision_0")?, at("board_revision_1")?],
            lamps: [both("lamp_0")?, both("lamp_1")?, both("lamp_2")?, both("lamp_3")?],
            imu_ready: at("imu_ready")?,
            application_idle: at("application_idle")?,
            application_link: port("application_link")?,
            service_console: port("service_console")?,
        })
    }
}

#[cfg(test)]
mod tests;
