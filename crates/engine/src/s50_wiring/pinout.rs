// SPDX-License-Identifier: Apache-2.0
//! Where each signal of the S50's board meets its microcontroller: the
//! `sim:wires` of the description, resolved to pins, timer outputs and serial
//! ports of the STM32F103.

use crate::{
    processor::{stm32f103::Place, Point},
    robot::{Robot, Role, Wire},
};
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Serial {
    pub point: Point,
    /// The number the S50's recordings give the port.
    pub number: u8,
}

/// An output or input and the level that means the signal's sense.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Level {
    pub point: Point,
    pub active_high: bool,
}

/// Pairs are left then right; the currents and power outputs say their order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Pinout {
    pub encoders: [Point; 2],
    pub wheel_pwm: [Point; 2],
    /// Active runs the motor forward.
    pub wheel_direction: [Level; 2],
    pub motor_power: Point,
    pub fan_power: Point,
    pub fan_pwm: Point,
    /// Main brush, side brush.
    pub brush_pwm: [Point; 2],
    pub brush_direction: [Level; 2],
    pub fan_tach: Point,
    /// Left wheel, right wheel, fan, main brush, side brush.
    pub currents: [Point; 5],
    /// Voltage, current and temperature of the pack.
    pub pack: [Point; 3],
    /// One for each floor sensor of the description, in its order.
    pub floor: Vec<Point>,
    /// The strobe's pin.
    pub floor_emitter: Point,
    /// Start, Home, Spot.
    pub keys: [Point; 3],
    pub bumpers: [Point; 2],
    pub wheel_drop: [Level; 2],
    pub cap: Level,
    pub bin_out: Level,
    pub revision: [Point; 2],
    pub lamps: [Point; 4],
    /// Register base and channel of the first lamp's timer output.
    pub first_lamp_timer: (u32, u32),
    pub charger_contact: Point,
    pub supply_switch: Point,
    /// The input that the wall receiver and the charging side share.
    pub analog_switch: Point,
    pub analog_select: [Point; 2],
    /// Levels of the two select lines while the wall is sampled.
    pub wall_phase: [bool; 2],
    /// Left, top and right.
    pub dock_receivers: [Point; 3],
    pub imu_ready: Point,
    /// Driven by the application processor while it idles.
    pub application_idle: Point,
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

/// What no second signal may use.
fn resources(place: Place) -> Vec<String> {
    match place {
        Place::Pin(pin) => vec![pin.to_string()],
        Place::Timer(out) => vec![out.to_string()],
        Place::PinTimer(pin, out) => vec![pin.to_string(), out.to_string()],
        Place::Serial(number) => vec![format!("USART{number}")],
        Place::Circuit(_) => unreachable!("no wire ends at a circuit's value"),
    }
}

impl Pinout {
    pub(crate) fn resolve(robot: &Robot) -> Result<Self, String> {
        if robot.wires.is_empty() {
            return Err("no <sim:wires>: copy the element from robots/s50/robot.sdf and change what differs".into());
        }
        let placed = places(robot)?;
        let get = |signal: &str| placed.get(signal).copied().ok_or_else(|| format!("sim:wires: no wire for {signal}"));
        let point = |signal: &str| Ok::<_, String>(get(signal)?.0.point());
        let level = |signal: &str| {
            Ok::<_, String>(Level { point: point(signal)?, active_high: get(signal)?.1.expect("a level has active") })
        };
        let port = |signal: &str| match get(signal)?.0 {
            Place::Serial(number) => Ok::<_, String>(Serial { point: Place::Serial(number).point(), number }),
            _ => unreachable!("{signal} is a serial port"),
        };
        let both = |signal: &str| match get(signal)?.0 {
            Place::PinTimer(pin, out) => Ok::<_, String>((pin, out)),
            _ => unreachable!("{signal} is a pin with a timer output"),
        };
        let (_, first_lamp) = both("lamp_0")?;
        let select = [level("analog_select_0")?, level("analog_select_1")?];
        Ok(Self {
            encoders: [point("encoder_left")?, point("encoder_right")?],
            wheel_pwm: [point("wheel_left_pwm")?, point("wheel_right_pwm")?],
            wheel_direction: [level("wheel_left_direction")?, level("wheel_right_direction")?],
            motor_power: point("motor_power")?,
            fan_power: point("fan_power")?,
            fan_pwm: point("fan_pwm")?,
            brush_pwm: [point("main_brush_pwm")?, point("side_brush_pwm")?],
            brush_direction: [level("main_brush_direction")?, level("side_brush_direction")?],
            fan_tach: point("fan_tach")?,
            currents: [
                point("wheel_left_current")?,
                point("wheel_right_current")?,
                point("fan_current")?,
                point("main_brush_current")?,
                point("side_brush_current")?,
            ],
            pack: [point("pack_voltage")?, point("pack_current")?, point("pack_temperature")?],
            floor: robot.floor_sensors().map(|s| point(&s.name)).collect::<Result<_, _>>()?,
            floor_emitter: Place::Pin(both("floor_emitter")?.0).point(),
            keys: [point("key_start")?, point("key_home")?, point("key_spot")?],
            bumpers: [point("bumper_left")?, point("bumper_right")?],
            wheel_drop: [level("wheel_drop_left")?, level("wheel_drop_right")?],
            cap: level("cap")?,
            bin_out: level("bin_out")?,
            revision: [point("board_revision_0")?, point("board_revision_1")?],
            lamps: [point("lamp_0")?, point("lamp_1")?, point("lamp_2")?, point("lamp_3")?],
            first_lamp_timer: (first_lamp.base(), first_lamp.channel),
            charger_contact: point("charger_contact")?,
            supply_switch: point("supply_switch")?,
            analog_switch: point("analog_switch")?,
            analog_select: select.map(|line| line.point),
            wall_phase: select.map(|line| line.active_high),
            dock_receivers: [point("dock_receiver_left")?, point("dock_receiver_top")?, point("dock_receiver_right")?],
            imu_ready: point("imu_ready")?,
            application_idle: point("application_idle")?,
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
        let place = Place::parse(name)
            .filter(|place| match kind {
                Kind::Pin | Kind::Level | Kind::Analog => matches!(place, Place::Pin(_)),
                Kind::Timer => matches!(place, Place::Timer(_)),
                Kind::PinTimer => matches!(place, Place::PinTimer(..)),
                Kind::Serial => matches!(place, Place::Serial(_)),
            })
            .ok_or_else(|| refuse(format!("{name:?} is not a place for it")))?;
        match place {
            Place::Pin(at) if kind == Kind::Analog && !at.has_adc() => {
                return Err(refuse(format!("{at} has no ADC input")));
            }
            Place::PinTimer(at, out) if !out.reaches(at) => {
                return Err(refuse(format!("{out} does not reach {at}")));
            }
            _ => {}
        }
        match (kind == Kind::Level, active_high) {
            (true, None) => return Err(refuse("expected active high or low".into())),
            (false, Some(_)) => return Err(refuse("active means nothing here".into())),
            _ => {}
        }
        for resource in resources(place) {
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
