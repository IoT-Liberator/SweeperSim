// SPDX-License-Identifier: Apache-2.0
//! Where each signal of the S50's board meets its microcontroller: the
//! `sim:wires` of the description, resolved to pins, timer outputs and serial
//! ports of the STM32F103.

use crate::robot::{Robot, Role, Wire};
use s50_stm32::{peripherals::gpio::parse_pin_name, Mcu};
use std::collections::BTreeMap;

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

impl TimerOut {
    /// The timer's register at `offset`.
    pub(crate) fn register(self, mcu: &Mcu, offset: u32) -> u32 {
        mcu.periph_peek(self.base + offset).unwrap_or_default()
    }

    /// The bits this channel has in the capture/compare enable register.
    fn enable_bits(self, mcu: &Mcu) -> u32 {
        self.register(mcu, 0x20) >> (4 * (self.channel - 1))
    }

    /// The counter runs and the channel's output is connected.
    pub(crate) fn enabled(self, mcu: &Mcu) -> bool {
        self.register(mcu, 0) & 1 != 0 && self.enable_bits(mcu) & 1 != 0
    }

    pub(crate) fn inverted(self, mcu: &Mcu) -> bool {
        self.enable_bits(mcu) & 2 != 0
    }

    /// The channel's byte of its capture/compare mode register.
    pub(crate) fn mode(self, mcu: &Mcu) -> u32 {
        let channel = self.channel - 1;
        (self.register(mcu, 0x18 + channel / 2 * 4) >> (channel % 2 * 8)) & 0xff
    }

    pub(crate) fn compare(self, mcu: &Mcu) -> u32 {
        self.register(mcu, 0x30 + 4 * self.channel)
    }

    /// The compare value as a share of the period.
    pub(crate) fn compare_share(self, mcu: &Mcu) -> f64 {
        (f64::from(self.compare(mcu)) / (f64::from(self.register(mcu, 0x2c)) + 1.0)).min(1.0)
    }

    /// Whether the chip routes this output to `at` as it is configured now.
    pub(crate) fn reaches(self, mcu: &Mcu, at: Pin) -> bool {
        mcu.tim_chan_pin(self.timer, (self.channel - 1) as u8) == (at.port << 4 | at.pin) as i32
    }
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

/// An output or input and the level that means the signal's sense.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Level {
    pub pin: Pin,
    pub active_high: bool,
}

/// Pairs are left then right; the currents and power outputs say their order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Pinout {
    pub encoders: [Pin; 2],
    pub wheel_pwm: [TimerOut; 2],
    /// Active runs the motor forward.
    pub wheel_direction: [Level; 2],
    pub motor_power: Pin,
    pub fan_power: Pin,
    pub fan_pwm: TimerOut,
    /// Main brush, side brush.
    pub brush_pwm: [TimerOut; 2],
    pub brush_direction: [Level; 2],
    pub fan_tach: Pin,
    /// Left wheel, right wheel, fan, main brush, side brush.
    pub currents: [Pin; 5],
    /// Voltage, current and temperature of the pack.
    pub pack: [Pin; 3],
    /// One for each floor sensor of the description, in its order.
    pub floor: Vec<Pin>,
    pub floor_emitter: (Pin, TimerOut),
    /// Start, Home, Spot.
    pub keys: [Pin; 3],
    pub bumpers: [Pin; 2],
    pub wheel_drop: [Level; 2],
    pub cap: Level,
    pub bin_out: Level,
    pub revision: [Pin; 2],
    pub lamps: [(Pin, TimerOut); 4],
    pub charger_contact: Pin,
    pub supply_switch: Pin,
    /// The input that the wall receiver and the charging side share.
    pub analog_switch: Pin,
    pub analog_select: [Pin; 2],
    /// Levels of the two select lines while the wall is sampled.
    pub wall_phase: [bool; 2],
    /// Left, top and right.
    pub dock_receivers: [Pin; 3],
    pub imu_ready: Pin,
    /// Driven by the application processor while it idles.
    pub application_idle: Pin,
    pub application_link: Serial,
    pub service_console: Serial,
}

/// What a signal needs of its place.
#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Pin,
    /// A pin with `active`.
    Level,
    /// A pin with an ADC input.
    Analog,
    Timer,
    /// A pin that a timer output also drives.
    PinTimer,
    Serial,
}

/// Every signal of the board but the floor sensors, which are named after
/// their sensors.
const SIGNALS: &[(Kind, &[&str])] = &[
    (Kind::Pin, &[
        "encoder_left", "encoder_right", "motor_power", "fan_power", "fan_tach", "key_start", "key_home",
        "key_spot", "bumper_left", "bumper_right", "board_revision_0", "board_revision_1", "charger_contact",
        "supply_switch", "dock_receiver_left", "dock_receiver_top", "dock_receiver_right", "imu_ready",
        "application_idle",
    ]),
    (Kind::Level, &[
        "wheel_left_direction", "wheel_right_direction", "main_brush_direction", "side_brush_direction",
        "wheel_drop_left", "wheel_drop_right", "cap", "bin_out", "analog_select_0", "analog_select_1",
    ]),
    (Kind::Analog, &[
        "wheel_left_current", "wheel_right_current", "fan_current", "main_brush_current", "side_brush_current",
        "pack_voltage", "pack_current", "pack_temperature", "analog_switch",
    ]),
    (Kind::Timer, &["wheel_left_pwm", "wheel_right_pwm", "fan_pwm", "main_brush_pwm", "side_brush_pwm"]),
    (Kind::PinTimer, &["floor_emitter", "lamp_0", "lamp_1", "lamp_2", "lamp_3"]),
    (Kind::Serial, &["application_link", "service_console"]),
];

#[derive(Clone, Copy)]
enum Place {
    Pin(Pin),
    Timer(TimerOut),
    PinTimer(Pin, TimerOut),
    Serial(Serial),
}

impl std::fmt::Display for Pin {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "P{}{}", char::from(b'A' + self.port as u8), self.pin)
    }
}

impl std::fmt::Display for TimerOut {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "TIM{}_CH{}", self.timer, self.channel)
    }
}

impl Place {
    /// What no second signal may use.
    fn taken(self) -> Vec<String> {
        match self {
            Self::Pin(pin) => vec![pin.to_string()],
            Self::Timer(out) => vec![out.to_string()],
            Self::PinTimer(pin, out) => vec![pin.to_string(), out.to_string()],
            Self::Serial(port) => vec![format!("USART{}", port.number)],
        }
    }
}

/// ADC inputs of the STM32F103: PA0 to PA7, PB0, PB1 and PC0 to PC5.
fn has_adc(at: Pin) -> bool {
    at.pin < [8, 2, 6, 0, 0, 0, 0][at.port as usize]
}

/// Whether the STM32F103 can route the timer output to the pin, by default or
/// remapped.
fn reaches(out: TimerOut, at: Pin) -> bool {
    let pins: &[&str] = match (out.timer, out.channel) {
        (2, 1) => &["PA0", "PA15"],
        (2, 2) => &["PA1", "PB3"],
        (2, 3) => &["PA2", "PB10"],
        (2, 4) => &["PA3", "PB11"],
        (3, 1) => &["PA6", "PB4", "PC6"],
        (3, 2) => &["PA7", "PB5", "PC7"],
        (3, 3) => &["PB0", "PC8"],
        (3, 4) => &["PB1", "PC9"],
        (4, 1) => &["PB6", "PD12"],
        (4, 2) => &["PB7", "PD13"],
        (4, 3) => &["PB8", "PD14"],
        (4, 4) => &["PB9", "PD15"],
        (5, 1) => &["PA0"],
        (5, 2) => &["PA1"],
        (5, 3) => &["PA2"],
        (5, 4) => &["PA3"],
        (8, 1) => &["PC6"],
        (8, 2) => &["PC7"],
        (8, 3) => &["PC8"],
        (8, 4) => &["PC9"],
        _ => &[],
    };
    pins.contains(&at.to_string().as_str())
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
        let placed = places(robot)?;
        let get = |signal: &str| placed.get(signal).copied().ok_or_else(|| format!("sim:wires: no wire for {signal}"));
        let at = |signal: &str| match get(signal)?.0 {
            Place::Pin(pin) => Ok::<_, String>(pin),
            _ => unreachable!("{signal} is a pin"),
        };
        let level = |signal: &str| {
            Ok::<_, String>(Level { pin: at(signal)?, active_high: get(signal)?.1.expect("a level has active") })
        };
        let out = |signal: &str| match get(signal)?.0 {
            Place::Timer(out) => Ok::<_, String>(out),
            _ => unreachable!("{signal} is a timer output"),
        };
        let both = |signal: &str| match get(signal)?.0 {
            Place::PinTimer(pin, out) => Ok::<_, String>((pin, out)),
            _ => unreachable!("{signal} is a pin with a timer output"),
        };
        let port = |signal: &str| match get(signal)?.0 {
            Place::Serial(port) => Ok::<_, String>(port),
            _ => unreachable!("{signal} is a serial port"),
        };
        let select = [level("analog_select_0")?, level("analog_select_1")?];
        Ok(Self {
            encoders: [at("encoder_left")?, at("encoder_right")?],
            wheel_pwm: [out("wheel_left_pwm")?, out("wheel_right_pwm")?],
            wheel_direction: [level("wheel_left_direction")?, level("wheel_right_direction")?],
            motor_power: at("motor_power")?,
            fan_power: at("fan_power")?,
            fan_pwm: out("fan_pwm")?,
            brush_pwm: [out("main_brush_pwm")?, out("side_brush_pwm")?],
            brush_direction: [level("main_brush_direction")?, level("side_brush_direction")?],
            fan_tach: at("fan_tach")?,
            currents: [
                at("wheel_left_current")?,
                at("wheel_right_current")?,
                at("fan_current")?,
                at("main_brush_current")?,
                at("side_brush_current")?,
            ],
            pack: [at("pack_voltage")?, at("pack_current")?, at("pack_temperature")?],
            floor: robot.floor_sensors().map(|s| at(&s.name)).collect::<Result<_, _>>()?,
            floor_emitter: both("floor_emitter")?,
            keys: [at("key_start")?, at("key_home")?, at("key_spot")?],
            bumpers: [at("bumper_left")?, at("bumper_right")?],
            wheel_drop: [level("wheel_drop_left")?, level("wheel_drop_right")?],
            cap: level("cap")?,
            bin_out: level("bin_out")?,
            revision: [at("board_revision_0")?, at("board_revision_1")?],
            lamps: [both("lamp_0")?, both("lamp_1")?, both("lamp_2")?, both("lamp_3")?],
            charger_contact: at("charger_contact")?,
            supply_switch: at("supply_switch")?,
            analog_switch: at("analog_switch")?,
            analog_select: select.map(|line| line.pin),
            wall_phase: select.map(|line| line.active_high),
            dock_receivers: [at("dock_receiver_left")?, at("dock_receiver_top")?, at("dock_receiver_right")?],
            imu_ready: at("imu_ready")?,
            application_idle: at("application_idle")?,
            application_link: port("application_link")?,
            service_console: port("service_console")?,
        })
    }
}

/// Every wire's place and `active`, each checked against what its signal
/// needs, and no place used twice.
fn places(robot: &Robot) -> Result<BTreeMap<&str, (Place, Option<bool>)>, String> {
    let processor = robot.slot(Role::Motion).ok_or("sim:wires: the robot has no motion processor")?;
    let mut placed = BTreeMap::new();
    let mut taken = BTreeMap::new();
    for (signal, Wire { at, active_high }) in &robot.wires {
        let refuse = |why: String| format!("sim:wires: {signal}: {why}");
        let kind = SIGNALS.iter()
            .find_map(|(kind, names)| names.contains(&signal.as_str()).then_some(*kind))
            .or_else(|| robot.floor_sensors().any(|s| s.name == *signal).then_some(Kind::Analog))
            .ok_or_else(|| refuse("the board has no such signal".into()))?;
        let name = at.strip_prefix(processor).and_then(|at| at.strip_prefix(':'))
            .ok_or_else(|| refuse(format!("expected {processor}:PLACE, not {at:?}")))?;
        let place = match kind {
            Kind::Pin | Kind::Level | Kind::Analog => pin(name).map(Place::Pin),
            Kind::Timer => timer_out(name).map(Place::Timer),
            Kind::PinTimer => pin_and_timer(name).map(|(pin, out)| Place::PinTimer(pin, out)),
            Kind::Serial => serial(name).map(Place::Serial),
        }
        .ok_or_else(|| refuse(format!("{name:?} is not a place for it")))?;
        match place {
            Place::Pin(at) if kind == Kind::Analog && !has_adc(at) => {
                return Err(refuse(format!("{at} has no ADC input")));
            }
            Place::PinTimer(at, out) if !reaches(out, at) => {
                return Err(refuse(format!("{out} does not reach {at}")));
            }
            _ => {}
        }
        match (kind == Kind::Level, active_high) {
            (true, None) => return Err(refuse("expected active high or low".into())),
            (false, Some(_)) => return Err(refuse("active means nothing here".into())),
            _ => {}
        }
        for resource in place.taken() {
            if let Some(other) = taken.insert(resource.clone(), signal) {
                return Err(format!("sim:wires: {other} and {signal} are both on {resource}"));
            }
        }
        placed.insert(signal.as_str(), (place, *active_high));
    }
    Ok(placed)
}

#[cfg(test)]
mod tests;
