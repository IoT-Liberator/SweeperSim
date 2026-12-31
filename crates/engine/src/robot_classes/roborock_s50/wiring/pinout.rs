// SPDX-License-Identifier: Apache-2.0
//! Where each signal of the S50's board meets its microcontroller: the
//! `sim:wires` of the description, resolved to pins, timer outputs and serial
//! ports of the STM32F103.

use crate::{
    description::{Robot, Role, Wire},
    processor::{stm32f103, Circuit, Level, Point, PointKind},
};
use std::collections::BTreeMap;
use sweepersim_error::Error;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Serial {
    pub point: Point,
    /// The number the S50's recordings give the port.
    pub number: u8,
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
    pub keys: [Level; 3],
    pub bumpers: [Level; 2],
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
    /// The parts beside the microcontroller, as the description states them.
    pub circuits: Vec<Circuit>,
    pub service_console: Serial,
}

/// What a signal needs of its place.
#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Pin,
    /// A pin with `active`.
    Level,
    /// A bumper's or a panel key's pin, whose `active` may be left out: a
    /// description made from an earlier s50/robot.sdf says none.
    Switch,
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
    (
        Kind::Pin,
        &[
            "encoder_left",
            "encoder_right",
            "motor_power",
            "fan_power",
            "fan_tach",
            "board_revision_0",
            "board_revision_1",
            "charger_contact",
            "dock_receiver_left",
            "dock_receiver_top",
            "dock_receiver_right",
            "application_idle",
        ],
    ),
    (
        Kind::Level,
        &[
            "wheel_left_direction",
            "wheel_right_direction",
            "main_brush_direction",
            "side_brush_direction",
            "wheel_drop_left",
            "wheel_drop_right",
            "cap",
            "bin_out",
        ],
    ),
    (
        Kind::Switch,
        &[
            "key_start",
            "key_home",
            "key_spot",
            "bumper_left",
            "bumper_right",
        ],
    ),
    (
        Kind::Analog,
        &[
            "wheel_left_current",
            "wheel_right_current",
            "fan_current",
            "main_brush_current",
            "side_brush_current",
            "pack_voltage",
            "pack_current",
            "pack_temperature",
        ],
    ),
    (
        Kind::Timer,
        &[
            "wheel_left_pwm",
            "wheel_right_pwm",
            "fan_pwm",
            "main_brush_pwm",
            "side_brush_pwm",
        ],
    ),
    (
        Kind::PinTimer,
        &["floor_emitter", "lamp_0", "lamp_1", "lamp_2", "lamp_3"],
    ),
    (Kind::Serial, &["application_link", "service_console"]),
];

impl Pinout {
    pub(crate) fn resolve(robot: &Robot) -> Result<Self, Error> {
        if robot.wires.is_empty() {
            return Err(Error::damaged("no <sim:wires>: copy the element from robots/s50/robot.sdf and change what differs"));
        }
        let placed = places(robot)?;
        let get = |signal: &str| {
            placed
                .get(signal)
                .copied()
                .ok_or_else(|| Error::damaged(format!("sim:wires: no wire for {signal}")))
        };
        let point = |signal: &str| Ok::<_, Error>(get(signal)?.0);
        let level = |signal: &str| {
            Ok::<_, Error>(Level {
                point: point(signal)?,
                active_high: get(signal)?.1.expect("a level has active"),
            })
        };
        // What a switch gives when operated, where the wire does not say: the
        // S50's bumper switches close high, its panel keys low.
        let switch = |signal: &str, unsaid: bool| {
            Ok::<_, Error>(Level {
                point: point(signal)?,
                active_high: get(signal)?.1.unwrap_or(unsaid),
            })
        };
        // The recordings number the S50's ports as the chip does.
        let port = |signal: &str| {
            let port = point(signal)?;
            let number = stm32f103::serial_number(port).expect("a serial port");
            Ok::<_, Error>(Serial {
                point: port,
                number,
            })
        };
        let first_lamp = stm32f103::timer_channel(point("lamp_0")?).expect("a timer output");
        let processor = robot
            .slot(Role::Motion)
            .ok_or_else(|| Error::damaged("sim:circuits: the robot has no motion processor"))?;
        let circuits: Vec<Circuit> = robot
            .circuits
            .iter()
            .filter(|(slot, _)| slot == processor)
            .map(|(_, c)| c.clone())
            .collect();
        let board = board_places(&circuits, &placed)?;
        Ok(Self {
            encoders: [point("encoder_left")?, point("encoder_right")?],
            wheel_pwm: [point("wheel_left_pwm")?, point("wheel_right_pwm")?],
            wheel_direction: [
                level("wheel_left_direction")?,
                level("wheel_right_direction")?,
            ],
            motor_power: point("motor_power")?,
            fan_power: point("fan_power")?,
            fan_pwm: point("fan_pwm")?,
            brush_pwm: [point("main_brush_pwm")?, point("side_brush_pwm")?],
            brush_direction: [
                level("main_brush_direction")?,
                level("side_brush_direction")?,
            ],
            fan_tach: point("fan_tach")?,
            currents: [
                point("wheel_left_current")?,
                point("wheel_right_current")?,
                point("fan_current")?,
                point("main_brush_current")?,
                point("side_brush_current")?,
            ],
            pack: [
                point("pack_voltage")?,
                point("pack_current")?,
                point("pack_temperature")?,
            ],
            floor: robot
                .floor_sensors()
                .map(|s| point(&s.name))
                .collect::<Result<_, _>>()?,
            floor_emitter: stm32f103::pin_of(point("floor_emitter")?),
            keys: [
                switch("key_start", false)?,
                switch("key_home", false)?,
                switch("key_spot", false)?,
            ],
            bumpers: [switch("bumper_left", true)?, switch("bumper_right", true)?],
            wheel_drop: [level("wheel_drop_left")?, level("wheel_drop_right")?],
            cap: level("cap")?,
            bin_out: level("bin_out")?,
            revision: [point("board_revision_0")?, point("board_revision_1")?],
            lamps: [
                point("lamp_0")?,
                point("lamp_1")?,
                point("lamp_2")?,
                point("lamp_3")?,
            ],
            first_lamp_timer: first_lamp,
            charger_contact: point("charger_contact")?,
            supply_switch: board.supply_switch,
            analog_switch: board.switch,
            analog_select: board.select,
            wall_phase: board.wall_phase,
            dock_receivers: [
                point("dock_receiver_left")?,
                point("dock_receiver_top")?,
                point("dock_receiver_right")?,
            ],
            imu_ready: board.imu_ready,
            application_idle: point("application_idle")?,
            application_link: port("application_link")?,
            service_console: port("service_console")?,
            circuits,
        })
    }
}

/// The pins the board's own code needs of its circuits.
struct BoardPlaces {
    imu_ready: Point,
    switch: Point,
    /// The higher select line first, as the description's `select` names it
    /// last.
    select: [Point; 2],
    wall_phase: [bool; 2],
    supply_switch: Point,
}

/// Checks the circuits' places against the wires and each other: no pin twice.
fn board_places(
    circuits: &[Circuit],
    wires: &BTreeMap<&str, (Point, Option<bool>)>,
) -> Result<BoardPlaces, Error> {
    let mut taken: BTreeMap<String, &str> = wires
        .iter()
        .flat_map(|(signal, &(point, _))| {
            stm32f103::resources(point)
                .into_iter()
                .map(move |r| (r, *signal))
        })
        .collect();
    let mut claim = |circuit: &Circuit, at: &str, kind: PointKind| {
        let refuse = |why: String| Error::damaged(format!("sim:circuits: {}: {why}", circuit.name));
        let point = stm32f103::point(at, kind).map_err(|e| refuse(e.to_string()))?;
        for resource in stm32f103::resources(point) {
            if let Some(other) = taken.insert(resource.clone(), "a circuit") {
                return Err(refuse(format!("{other} is already on {resource}")));
            }
        }
        Ok::<_, Error>(point)
    };
    let of = |parts: &[&str], what: &str| {
        circuits
            .iter()
            .find(|c| parts.contains(&c.part.as_str()))
            .ok_or_else(|| Error::damaged(format!("sim:circuits: no {what}")))
    };
    let imu = of(&["bmi160"], "bmi160")?;
    let switch = of(&["4052", "sgm48752"], "analog switch")?;
    let listed = |why| Error::damaged(format!("sim:circuits: {why}"));
    claim(imu, imu.place(1).map_err(listed)?, PointKind::Pin)?;
    let imu_ready = claim(imu, imu.option("int").map_err(listed)?, PointKind::Pin)?;
    let output = claim(switch, switch.place(0).map_err(listed)?, PointKind::Analog)?;
    let (low, high) = switch
        .option("select")
        .map_err(listed)?
        .split_once(',')
        .ok_or_else(|| {
            Error::damaged(format!(
                "sim:circuits: {}: select= takes two pins",
                switch.name
            ))
        })?;
    let select = [
        claim(switch, high, PointKind::Pin)?,
        claim(switch, low, PointKind::Pin)?,
    ];
    let supply_switch = claim(
        switch,
        switch.option("supply_switch").map_err(listed)?,
        PointKind::Pin,
    )?;
    let input = switch.option("wall_input").map_err(listed)?;
    let input = input.parse::<u8>().ok().filter(|&i| i < 4).ok_or_else(|| {
        Error::damaged(format!(
            "sim:circuits: {}: wall_input={input} is not 0 to 3",
            switch.name
        ))
    })?;
    let wall_phase = [input & 2 != 0, input & 1 != 0];
    Ok(BoardPlaces {
        imu_ready,
        switch: output,
        select,
        wall_phase,
        supply_switch,
    })
}

/// Every wire's place and `active`, each checked against what its signal
/// needs, and no place used twice.
fn places(robot: &Robot) -> Result<BTreeMap<&str, (Point, Option<bool>)>, Error> {
    let processor = robot
        .slot(Role::Motion)
        .ok_or_else(|| Error::damaged("sim:wires: the robot has no motion processor"))?;
    let mut placed = BTreeMap::new();
    let mut taken = BTreeMap::new();
    for (signal, Wire { at, active_high }) in &robot.wires {
        let refuse = |why: String| Error::damaged(format!("sim:wires: {signal}: {why}"));
        let kind = SIGNALS
            .iter()
            .find_map(|(kind, names)| names.contains(&signal.as_str()).then_some(*kind))
            .or_else(|| {
                robot
                    .floor_sensors()
                    .any(|s| s.name == *signal)
                    .then_some(Kind::Analog)
            })
            .ok_or_else(|| refuse("the board has no such signal".into()))?;
        let name = at
            .strip_prefix(processor)
            .and_then(|at| at.strip_prefix(':'))
            .ok_or_else(|| refuse(format!("expected {processor}:PLACE, not {at:?}")))?;
        let wanted = match kind {
            Kind::Pin | Kind::Level | Kind::Switch => PointKind::Pin,
            Kind::Analog => PointKind::Analog,
            Kind::Timer => PointKind::Pwm,
            Kind::PinTimer => PointKind::PwmPin,
            Kind::Serial => PointKind::Serial,
        };
        let place = stm32f103::point(name, wanted).map_err(|e| refuse(e.to_string()))?;
        match (kind == Kind::Level, active_high) {
            (true, None) => return Err(refuse("expected active high or low".into())),
            (false, Some(_)) if kind != Kind::Switch => {
                return Err(refuse("active means nothing here".into()))
            }
            _ => {}
        }
        for resource in stm32f103::resources(place) {
            if let Some(other) = taken.insert(resource.clone(), signal) {
                return Err(Error::damaged(format!(
                    "sim:wires: {other} and {signal} are both on {resource}"
                )));
            }
        }
        placed.insert(signal.as_str(), (place, *active_high));
    }
    Ok(placed)
}

#[cfg(test)]
mod tests;
