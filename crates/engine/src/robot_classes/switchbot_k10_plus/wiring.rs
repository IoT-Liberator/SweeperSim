// SPDX-License-Identifier: Apache-2.0
//! Where each signal of the K10+'s board meets its Linux processor: the
//! `sim:wires` and `sim:circuits` of the description, resolved to the chip's
//! points, and the figures the description gives for what stands there.

use crate::{
    description::{Robot, Wire},
    processor::{Level, Point, PointKind, Processor},
    sensors::battery::ChargeLimits,
    session::Removable,
};
use std::collections::BTreeMap;
use sweepersim_error::{Context, Error};

/// Pairs are left then right.
pub(crate) struct Wiring {
    pub encoders: [Point; 2],
    pub wheel_pwm: [Point; 2],
    /// Asserted runs the wheel forward.
    pub wheel_direction: [Level; 2],
    pub wheel_power: [Level; 2],
    /// Main brush, side brush.
    pub brush_pwm: [Point; 2],
    pub brush_direction: [Level; 2],
    pub fan_pwm: Point,
    pub fan_power: Level,
    pub fan_tach: Point,
    /// Left wheel, right wheel, fan, main brush, side brush.
    pub currents: [Point; 5],
    pub pack_voltage: Point,
    /// Volts of the pack for each volt at its input.
    pub pack_divider: f64,
    /// The station's supply as the robot's software reads it, and volts of the
    /// station for each volt there.
    pub dock_voltage: Point,
    pub dock_divider: f64,
    /// Volts at the converter's input away from a station.
    pub dock_idle: f64,
    /// Asserted while the charger sees a station.
    pub dock_supply: Level,
    /// Asserted while the software lets the charger charge.
    pub charge_enable: Level,
    /// What the charger then gives.
    pub charge: ChargeLimits,
    /// One for each floor sensor of the description, in its order, with the
    /// volts it reads over floor and over nothing.
    pub floor: Vec<(Point, f64, f64)>,
    pub bumpers: [Level; 2],
    /// Power, Home.
    pub keys: [Level; 2],
    pub wheel_drop: [Level; 2],
    /// The switches of the removable parts the robot has.
    pub parts: Vec<(Removable, Level)>,
    /// Front left, right side and front right, in the order of the
    /// description's receiver channels.
    pub dock_receivers: [Level; 3],
    /// Switches that nothing in the body works: they rest.
    pub resting: Vec<Level>,
    pub imu_accel: Point,
    pub imu_gyro: Point,
    pub imu_latency: Point,
    pub scanner_power: Level,
    pub scanner_ranges: Point,
    /// The bearing of the scanner's angle zero, degrees clockwise from
    /// forward.
    pub scanner_zero: f64,
    pub console: Point,
    /// The port to the radio processor, if the description wires it.
    pub radio_link: Option<Point>,
}

impl Wiring {
    pub(crate) fn resolve(
        robot: &Robot,
        chip: &dyn Processor,
        processor: &str,
    ) -> Result<Self, Error> {
        let mut wires = Wires {
            robot,
            chip,
            processor,
            used: Vec::new(),
        };
        let pin = |w: &mut Wires, name| w.point(name, PointKind::Pin);
        let level = |w: &mut Wires, name| w.level(name);
        let pwm = |w: &mut Wires, name| w.point(name, PointKind::Pwm);
        let circuit = |w: &mut Wires, name| w.point(name, PointKind::Circuit);
        let circuits: BTreeMap<&str, _> = robot
            .circuits
            .iter()
            .filter(|(slot, _)| slot == processor)
            .map(|(_, c)| (c.name.as_str(), c))
            .collect();
        let part = |name: &str| {
            circuits
                .get(name)
                .copied()
                .ok_or_else(|| Error::fault(format!("sim:circuits: no part called {name}")))
        };
        let number = |name: &str, key: &str| part(name)?.number::<f64>(key).context("sim:circuits");
        let mut floor = Vec::new();
        for sensor in robot.floor_sensors() {
            let name = sensor.name.as_str();
            floor.push((
                circuit(&mut wires, name)?,
                number(name, "floor")?,
                number(name, "dark")?,
            ));
        }
        let point_of = |name: &str| chip.point(name, PointKind::Circuit).context("sim:circuits");
        let charge = robot
            .charging
            .as_ref()
            .and_then(|side| side.power.charger)
            .ok_or_else(|| Error::fault("sim:charger: missing"))?;
        let resting = ["unidentified_input"];
        Ok(Self {
            encoders: [
                pin(&mut wires, "encoder_left")?,
                pin(&mut wires, "encoder_right")?,
            ],
            wheel_pwm: [
                pwm(&mut wires, "wheel_left_pwm")?,
                pwm(&mut wires, "wheel_right_pwm")?,
            ],
            wheel_direction: [
                level(&mut wires, "wheel_left_direction")?,
                level(&mut wires, "wheel_right_direction")?,
            ],
            wheel_power: [
                level(&mut wires, "wheel_left_power")?,
                level(&mut wires, "wheel_right_power")?,
            ],
            brush_pwm: [
                pwm(&mut wires, "main_brush_pwm")?,
                pwm(&mut wires, "side_brush_pwm")?,
            ],
            brush_direction: [
                level(&mut wires, "main_brush_direction")?,
                level(&mut wires, "side_brush_direction")?,
            ],
            fan_pwm: pwm(&mut wires, "fan_pwm")?,
            fan_power: level(&mut wires, "fan_power")?,
            fan_tach: pin(&mut wires, "fan_tach")?,
            currents: [
                circuit(&mut wires, "wheel_left_current")?,
                circuit(&mut wires, "wheel_right_current")?,
                circuit(&mut wires, "fan_current")?,
                circuit(&mut wires, "main_brush_current")?,
                circuit(&mut wires, "side_brush_current")?,
            ],
            pack_voltage: circuit(&mut wires, "pack_voltage")?,
            pack_divider: number("switch", "pack_divider")?,
            dock_voltage: circuit(&mut wires, "dock_voltage")?,
            dock_divider: number("switch", "dock_divider")?,
            dock_idle: number("switch", "dock_idle")?,
            dock_supply: level(&mut wires, "dock_supply")?,
            charge_enable: level(&mut wires, "charge_enable")?,
            charge,
            floor,
            bumpers: [
                level(&mut wires, "bumper_left")?,
                level(&mut wires, "bumper_right")?,
            ],
            keys: [
                level(&mut wires, "key_start")?,
                level(&mut wires, "key_home")?,
            ],
            wheel_drop: [
                level(&mut wires, "wheel_drop_left")?,
                level(&mut wires, "wheel_drop_right")?,
            ],
            parts: robot
                .removable_parts()
                .map(|part| Ok((part, level(&mut wires, part.signal())?)))
                .collect::<Result<_, Error>>()?,
            dock_receivers: [
                level(&mut wires, "dock_receiver_left")?,
                level(&mut wires, "dock_receiver_right_side")?,
                level(&mut wires, "dock_receiver_right")?,
            ],
            resting: resting
                .into_iter()
                .map(|name| level(&mut wires, name))
                .collect::<Result<_, _>>()?,
            imu_accel: point_of("imu.accel")?,
            imu_gyro: point_of("imu.gyro")?,
            imu_latency: point_of("imu.latency")?,
            scanner_power: level(&mut wires, "scanner_power")?,
            scanner_ranges: point_of("scanner.ranges")?,
            scanner_zero: number("scanner", "zero")?,
            console: wires.point("service_console", PointKind::Serial)?,
            radio_link: robot
                .wires
                .contains_key(super::radio::WIRE)
                .then(|| wires.point(super::radio::WIRE, PointKind::Serial))
                .transpose()?,
        })
        .and_then(|wiring| wires.all_used().map(|()| wiring))
    }
}

impl Wiring {
    /// Where the switch of `part` is, on a robot that has it.
    pub(crate) fn part(&self, part: Removable) -> Option<Level> {
        self.parts
            .iter()
            .find_map(|&(wired, at)| (wired == part).then_some(at))
    }
}

struct Wires<'a> {
    robot: &'a Robot,
    chip: &'a dyn Processor,
    processor: &'a str,
    used: Vec<&'a str>,
}

impl<'a> Wires<'a> {
    fn wire(&mut self, signal: &str) -> Result<(&'a str, &'a Wire), Error> {
        let (name, wire) = self
            .robot
            .wires
            .get_key_value(signal)
            .ok_or_else(|| Error::fault(format!("sim:wires: no wire for {signal}")))?;
        self.used.push(name);
        let place = wire
            .at
            .strip_prefix(self.processor)
            .and_then(|at| at.strip_prefix(':'))
            .ok_or_else(|| {
                Error::fault(format!(
                    "sim:wires: {signal}: expected {}:PLACE, not {:?}",
                    self.processor, wire.at
                ))
            })?;
        Ok((place, wire))
    }

    fn resolve(&self, signal: &str, place: &str, kind: PointKind) -> Result<Point, Error> {
        self.chip
            .point(place, kind)
            .context(format!("sim:wires: {signal}"))
    }

    fn point(&mut self, signal: &str, kind: PointKind) -> Result<Point, Error> {
        let (place, wire) = self.wire(signal)?;
        if wire.active_high.is_some() {
            return Err(Error::fault(format!(
                "sim:wires: {signal}: active means nothing here"
            )));
        }
        self.resolve(signal, place, kind)
    }

    fn level(&mut self, signal: &str) -> Result<Level, Error> {
        let (place, wire) = self.wire(signal)?;
        let active_high = wire.active_high.ok_or_else(|| {
            Error::fault(format!("sim:wires: {signal}: expected active high or low"))
        })?;
        Ok(Level {
            point: self.resolve(signal, place, PointKind::Pin)?,
            active_high,
        })
    }

    fn all_used(&self) -> Result<(), Error> {
        match self
            .robot
            .wires
            .keys()
            .find(|signal| !self.used.contains(&signal.as_str()))
        {
            Some(signal) => Err(Error::fault(format!(
                "sim:wires: {signal}: the board has no such signal"
            ))),
            None => Ok(()),
        }
    }
}
