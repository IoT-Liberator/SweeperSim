// SPDX-License-Identifier: Apache-2.0
//! The names of the firmware interface: every figure, input and output with
//! its unit, sign and meaning, and which of them a robot's description gives
//! to a processor. `docs/firmware-names.md` is this table, and the signals a
//! session publishes have these names. A published name never changes meaning.

use crate::description::{Robot, Role};
use crate::pins::{self as io, Board, Sensors};
use crate::robot_classes::roborock_s50::wiring::floor;
use crate::session::Removable;
use std::collections::BTreeMap;

/// Name, unit and value of one published signal.
pub(crate) type Published = (std::sync::Arc<str>, &'static str, f64);

/// The values of `now` that differ from the ones `seen` last, which it keeps.
pub(crate) fn changed(
    seen: &mut BTreeMap<std::sync::Arc<str>, f64>,
    now: &[Published],
) -> Vec<(std::sync::Arc<str>, f64)> {
    now.iter()
        .filter(|(name, _, value)| seen.insert(name.clone(), *value) != Some(*value))
        .map(|(name, _, value)| (name.clone(), *value))
        .collect()
}

/// Where the value of an input comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Source {
    Pulses(usize),
    Current(usize),
    Hanging(usize),
    Gyro(usize),
    Accel(usize),
    Bumper(usize),
    /// A floor sensor, in the description's order.
    FloorDrop(usize),
    FloorCode(usize),
    WallCode,
    Cap,
    Bin,
    /// Start, dock, spot.
    Key(usize),
    /// Left, top, right.
    IrLevel(usize),
    Pilot,
    Present,
    AdapterVoltage,
    AdapterCurrent,
    BatteryVoltage,
    BatteryCurrent,
    BatteryTemperature,
    Charging,
    FanTach,
}

/// What an output drives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Sink {
    WheelDuty(usize),
    MainBrush,
    SideBrush,
    Fan,
    Lidar,
    ChargerGate,
    ChargerCurrent,
    Led(usize),
}

#[derive(Clone, Copy)]
enum Figure {
    Track,
    WheelRadius,
    PulsesPerTurn,
    BodyRadius,
    BodyX,
    /// Where a floor sensor sits: x or y.
    FloorPlace(usize),
    LidarPosition(usize),
    LensOffset,
    LensAngle,
    RangeMin,
    RangeMax,
    RaysPerTurn,
    TurnsPerSecond,
    Baud,
    ChargeAmpsPerCode,
    DischargeAmpsPerCode,
    Beta,
}

/// One line of the table. `pattern` stands for several names when it holds
/// `{a,b}`, in the order of the indices of `kinds`.
struct Row<K: 'static> {
    pattern: &'static str,
    unit: &'static str,
    /// For the page, which a test writes.
    #[cfg_attr(not(test), allow(dead_code))]
    meaning: &'static str,
    kinds: &'static [K],
}

const fn row<K>(
    pattern: &'static str,
    unit: &'static str,
    kinds: &'static [K],
    meaning: &'static str,
) -> Row<K> {
    Row {
        pattern,
        unit,
        meaning,
        kinds,
    }
}

use Source::*;
const INPUTS: &[Row<Source>] = &[
    row("wheel.{left,right}.pulses", "count", &[Pulses(0), Pulses(1)], "encoder pulses since the start; only grows, also backwards"),
    row("wheel.{left,right}.current", "A", &[Current(0), Current(1)], "motor winding; positive pushes forward"),
    row("wheel.{left,right}.hanging", "bool", &[Hanging(0), Hanging(1)], "1: the wheel hangs, the robot is lifted or over an edge"),
    row("imu.gyro.{x,y,z}", "rad/s", &[Gyro(0), Gyro(1), Gyro(2)], "turn rate about the body's axes; z positive turns left. The value is the sensor's word"),
    row("imu.accel.{x,y,z}", "m/s^2", &[Accel(0), Accel(1), Accel(2)], "specific force along the body's axes; z is +9.81 at rest. The value is the sensor's word"),
    row("bumper.{left,right}", "bool", &[Bumper(0), Bumper(1)], "1: that half is pressed"),
    row("cliff_*.drop", "bool", &[FloorDrop(0)], "1: no floor below. A robot has at most four floor sensors"),
    row("cliff_*.code", "count", &[FloorCode(0)], "reflected light: about 2300 over floor, 300 over none (S50)"),
    row("wall_follow.code", "count", &[WallCode], "reflected light, higher is closer; 1023: nothing within 55 mm (S50)"),
    row("cap.pressed", "bool", &[Cap], "1: the lidar's cap is pressed"),
    row("bin.removed", "bool", &[Bin], "1: the dust bin is out"),
    row("key.{start,dock,spot}", "bool", &[Key(0), Key(1), Key(2)], "1 while held"),
    row("dock_ir.{left,top,right}.level", "bool", &[IrLevel(0), IrLevel(1), IrLevel(2)], "receiver pin, timed: **0 while the station's light arrives**, 1 otherwise. On a K10+ `top` is the receiver on the right side"),
    row("dock.pilot", "bool", &[Pilot], "1: on the contacts, the station still sends only its test voltage"),
    row("dock.present", "bool", &[Present], "1: the station gives its full supply"),
    row("adapter.voltage", "V", &[AdapterVoltage], "from the station; 0 away from it"),
    row("adapter.current", "A", &[AdapterCurrent], "from the station; 0 away from it"),
    row("battery.voltage", "V", &[BatteryVoltage], "0 when the pack has cut itself off"),
    row("battery.current", "count", &[BatteryCurrent], "size only, no sign. Amperes: code times `battery.current.charge` while the station supplies, else times `battery.current.discharge`"),
    row("battery.temperature", "count", &[BatteryTemperature], "divider with an NTC, equal resistors at 25 °C. r = code / 4096; °C = 1 / (1/298.15 + ln(r / (1 − r)) / `battery.temperature.beta`) − 273.15"),
    row("charger.charging", "bool", &[Charging], "1: current flows into the cells"),
    row("fan.tach", "Hz", &[FanTach], "tachometer pulses per second"),
];

/// Outputs, with their ranges.
const OUTPUTS: &[(Row<Sink>, [f64; 2])] = &[
    (
        row(
            "wheel.{left,right}.duty",
            "1",
            &[Sink::WheelDuty(0), Sink::WheelDuty(1)],
            "positive drives forward; **0 brakes**",
        ),
        [-1.0, 1.0],
    ),
    (
        row(
            "main_brush.duty",
            "1",
            &[Sink::MainBrush],
            "positive is the cleaning direction; 0 lets it run out",
        ),
        [-1.0, 1.0],
    ),
    (
        row(
            "side_brush.duty",
            "1",
            &[Sink::SideBrush],
            "positive is the cleaning direction; 0 lets it run out",
        ),
        [-1.0, 1.0],
    ),
    (
        row("fan.duty", "1", &[Sink::Fan], "0 lets it run out"),
        [0.0, 1.0],
    ),
    (
        row(
            "lidar.duty",
            "1",
            &[Sink::Lidar],
            "the turret's motor: turns above 0.25, about 300 rpm at 0.7 (S50)",
        ),
        [0.0, 1.0],
    ),
    (
        row(
            "charger.gate",
            "bool",
            &[Sink::ChargerGate],
            "1 connects the station's supply",
        ),
        [0.0, 1.0],
    ),
    (
        row(
            "charger.current",
            "A",
            &[Sink::ChargerCurrent],
            "charging current; needs the gate",
        ),
        [0.0, 8.0],
    ),
    (
        row(
            "led.{0,1,2,3}",
            "1",
            &[Sink::Led(0), Sink::Led(1), Sink::Led(2), Sink::Led(3)],
            "the panel's four light outputs, recorded only. Which light is which is not known",
        ),
        [0.0, 1.0],
    ),
];

const FIGURES: &[Row<Figure>] = &[
    row(
        "wheel.track",
        "m",
        &[Figure::Track],
        "between the wheels' middles",
    ),
    row(
        "wheel.radius",
        "m",
        &[Figure::WheelRadius],
        "tyre radius under load",
    ),
    row(
        "wheel.pulses_per_turn",
        "1",
        &[Figure::PulsesPerTurn],
        "encoder pulses in one turn of a wheel",
    ),
    row(
        "body.radius",
        "m",
        &[Figure::BodyRadius],
        "outline with the bumper released",
    ),
    row(
        "body.x",
        "m",
        &[Figure::BodyX],
        "the outline's centre ahead of the axle",
    ),
    row(
        "cliff_*.x",
        "m",
        &[Figure::FloorPlace(0)],
        "where that floor sensor sits, ahead of the axle",
    ),
    row(
        "cliff_*.y",
        "m",
        &[Figure::FloorPlace(1)],
        "where that floor sensor sits, left of the middle",
    ),
    row(
        "lidar.{x,y}",
        "m",
        &[Figure::LidarPosition(0), Figure::LidarPosition(1)],
        "turret axis in the body frame",
    ),
    row(
        "lidar.lens_offset",
        "m",
        &[Figure::LensOffset],
        "from the turret axis to the lens; used as in the header's formula",
    ),
    row(
        "lidar.lens_angle",
        "rad",
        &[Figure::LensAngle],
        "used as in the header's formula",
    ),
    row(
        "lidar.range_min",
        "m",
        &[Figure::RangeMin],
        "what lies nearer gives `metres` 0",
    ),
    row(
        "lidar.range_max",
        "m",
        &[Figure::RangeMax],
        "what lies farther gives `metres` 0",
    ),
    row(
        "lidar.rays_per_turn",
        "1",
        &[Figure::RaysPerTurn],
        "measurements in a turn",
    ),
    row(
        "lidar.turns_per_second",
        "1/s",
        &[Figure::TurnsPerSecond],
        "the intended speed",
    ),
    row(
        "port.NAME.baud",
        "1/s",
        &[Figure::Baud],
        "speed of that port, 10 bits for each byte",
    ),
    row(
        "battery.current.charge",
        "A",
        &[Figure::ChargeAmpsPerCode],
        "for one code",
    ),
    row(
        "battery.current.discharge",
        "A",
        &[Figure::DischargeAmpsPerCode],
        "for one code",
    ),
    row(
        "battery.temperature.beta",
        "K",
        &[Figure::Beta],
        "of the NTC",
    ),
];

/// What the simulator knows about the pack and the receivers beyond what any
/// pin carries. Sessions publish these; no firmware is given them.
pub(crate) const TRUE_BATTERY: [(&str, &str); 4] = [
    ("battery.soc", "1"),
    ("battery.cut", "bool"),
    ("battery.cell.current", "A"),
    ("battery.cell.temperature", "degC"),
];
pub(crate) const RECEIVED_PULSES: [&str; 3] = [
    "dock_ir.left.pulses",
    "dock_ir.top.pulses",
    "dock_ir.right.pulses",
];

/// The names a pattern stands for; `*` is left as it is.
fn expand(pattern: &str) -> Vec<String> {
    match pattern
        .split_once('{')
        .and_then(|(head, rest)| Some((head, rest.split_once('}')?)))
    {
        Some((head, (parts, tail))) => parts
            .split(',')
            .map(|part| format!("{head}{part}{tail}"))
            .collect(),
        None => vec![pattern.to_string()],
    }
}

/// Whether a session's signal of this name belongs to the robot's board.
pub fn is_board_signal(name: &str) -> bool {
    let of_table = |pattern: &str| {
        expand(pattern)
            .iter()
            .any(|full| match full.split_once('*') {
                Some((head, tail)) => name.starts_with(head) && name.ends_with(tail),
                None => name == full,
            })
    };
    TRUE_BATTERY.iter().any(|(n, _)| *n == name)
        || RECEIVED_PULSES.contains(&name)
        || INPUTS.iter().any(|r| of_table(r.pattern))
        || OUTPUTS.iter().any(|(r, _)| of_table(r.pattern))
}

/// Whether the robot charges through contacts.
pub(crate) fn has_contacts(robot: &Robot) -> bool {
    robot.charging.is_some()
}

/// Whether the robot has dock infrared receivers of its own.
pub(crate) fn has_receivers(robot: &Robot) -> bool {
    robot.charging.is_some() && !robot.model.dock_receivers.is_empty()
}

pub(crate) fn has_wall_sensor(robot: &Robot) -> bool {
    robot
        .model
        .sensors
        .iter()
        .any(|s| s.name == "wall_follow" && s.wall.is_some())
}

pub(crate) fn has_imu(robot: &Robot) -> bool {
    robot.model.sensors.iter().any(|s| s.kind == "imu")
}

/// Whether the robot has the part behind `source`.
fn has(robot: &Robot, source: Source) -> bool {
    match source {
        Current(_) => robot.model.wheel_motor.is_some(),
        Gyro(_) | Accel(_) => has_imu(robot),
        // The code at a pin is known only for a board that is wired here, and
        // for the receivers it has.
        FloorCode(i) => {
            crate::description::board_wired(robot) && floor::receivers(robot).contains(&Some(i))
        }
        WallCode => has_wall_sensor(robot),
        Cap => robot.model.lds_cap_trigger.is_some(),
        Bin => robot.has_removable(Removable::DustBin),
        BatteryVoltage => robot.charging.is_some(),
        // Only the S50's circuit turns these into codes.
        BatteryCurrent | BatteryTemperature => robot.power_circuit.is_some(),
        IrLevel(_) => has_receivers(robot),
        Pilot | Present | AdapterVoltage | AdapterCurrent | Charging => has_contacts(robot),
        FanTach => robot.motor_feedback.is_some(),
        Pulses(_) | Hanging(_) | Bumper(_) | FloorDrop(_) | Key(_) => true,
    }
}

/// The motion processor has everything but the lidar, the navigating one the
/// lidar and its motor; one processor for both, or `all`, has everything.
fn wired_to(role: Role, sink: Option<Sink>) -> bool {
    match role {
        Role::Both => true,
        Role::Navigation => sink == Some(Sink::Lidar),
        Role::Motion => sink != Some(Sink::Lidar),
        Role::Neither => false,
    }
}

/// One input of a processor.
#[derive(Clone, Debug)]
pub(crate) struct Input {
    pub name: std::sync::Arc<str>,
    pub unit: &'static str,
    pub source: Source,
    pub range: [f64; 2],
    /// What one of the value is in `unit`.
    pub scale: f64,
    /// Where the sensor sits in the body frame; NaN without a place.
    pub pose: [f64; 6],
}

#[derive(Clone, Debug)]
pub(crate) struct Output {
    pub name: std::sync::Arc<str>,
    pub unit: &'static str,
    pub sink: Sink,
    pub range: [f64; 2],
}

/// The inputs a processor of this role has on `robot`, in the table's order.
pub(crate) fn inputs(robot: &Robot, role: Role) -> Vec<Input> {
    let mut all = Vec::new();
    if !wired_to(role, None) {
        return all;
    }
    for row in INPUTS {
        let named: Vec<(String, Source)> = match row.kinds[0] {
            FloorDrop(_) | FloorCode(_) => robot
                .floor_sensors()
                .map(|s| s.name.as_str())
                .enumerate()
                .map(|(i, sensor)| {
                    let source = if matches!(row.kinds[0], FloorDrop(_)) {
                        FloorDrop(i)
                    } else {
                        FloorCode(i)
                    };
                    (row.pattern.replace("cliff_*", sensor), source)
                })
                .collect(),
            _ => expand(row.pattern)
                .into_iter()
                .zip(row.kinds.iter().copied())
                .collect(),
        };
        all.extend(
            named
                .into_iter()
                .filter(|(_, source)| has(robot, *source))
                .map(|(name, source)| Input {
                    name: name.into(),
                    unit: row.unit,
                    source,
                    range: range(source),
                    scale: scale(robot, source),
                    pose: pose(robot, source),
                }),
        );
    }
    all
}

/// The outputs a processor of this role has on `robot`, in the table's order.
pub(crate) fn outputs(robot: &Robot, role: Role) -> Vec<Output> {
    let mut all = Vec::new();
    for (row, range) in OUTPUTS {
        for (name, &sink) in expand(row.pattern).into_iter().zip(row.kinds) {
            let has = match sink {
                Sink::Lidar => robot.lidar.is_some(),
                Sink::ChargerGate | Sink::ChargerCurrent => has_contacts(robot),
                Sink::Led(i) => robot.wires.contains_key(&format!("lamp_{i}")),
                Sink::WheelDuty(_) | Sink::MainBrush | Sink::SideBrush | Sink::Fan => true,
            };
            if has && wired_to(role, Some(sink)) {
                all.push(Output {
                    name: name.into(),
                    unit: row.unit,
                    sink,
                    range: *range,
                });
            }
        }
    }
    all
}

/// The value a pin of the board carries for `source`, and what one of it is in
/// the input's unit; `None` for what the board's view does not hold.
fn at_pin(robot: &Robot, source: Source, view: &Board) -> Option<(f64, f64)> {
    let flag = |bit| f64::from(u8::from(view.flags & bit != 0));
    let value = match source {
        Current(side) => view.wheel_current_a[side],
        Hanging(side) => flag([io::WHEEL_DROP_LEFT, io::WHEEL_DROP_RIGHT][side]),
        // The board view holds the four receivers in its own order.
        FloorCode(i) => {
            f64::from(view.cliff_adc[floor::receivers(robot).iter().position(|&s| s == Some(i))?])
        }
        WallCode => f64::from(view.wall_adc),
        Cap => flag(io::CAP_PRESSED),
        Bin => flag(io::BIN_REMOVED),
        IrLevel(i) => f64::from((view.ir_levels >> i) & 1),
        Pilot => flag(io::DOCK_PILOT),
        Present => flag(io::DOCK_PRESENT),
        AdapterVoltage => view.adapter_v,
        AdapterCurrent => view.adapter_a,
        // The S50's circuit gives a code; any other pack is read in volts.
        BatteryVoltage if robot.power_circuit.is_some() => f64::from(view.battery_adc[0]),
        BatteryVoltage => view.battery_v,
        BatteryCurrent => f64::from(view.battery_adc[1]),
        BatteryTemperature => f64::from(view.battery_adc[2]),
        Charging => flag(io::CHARGING),
        FanTach => f64::from(view.fan_tach_hz),
        Pulses(_) | Gyro(_) | Accel(_) | Bumper(_) | FloorDrop(_) | Key(_) => return None,
    };
    Some((value, scale(robot, source)))
}

fn scale(robot: &Robot, source: Source) -> f64 {
    match source {
        BatteryVoltage => robot
            .power_circuit
            .as_ref()
            .map_or(1.0, |c| c.pack_scale_v / 4096.0),
        Gyro(_) => crate::sensors::imu::GYRO_PER_COUNT,
        Accel(_) => crate::sensors::imu::ACCEL_PER_COUNT,
        _ => 1.0,
    }
}

/// The values an input can take.
fn range(source: Source) -> [f64; 2] {
    match source {
        Hanging(_) | Bumper(_) | FloorDrop(_) | Cap | Bin | Key(_) | IrLevel(_) | Pilot
        | Present | Charging => [0.0, 1.0],
        FloorCode(_) | WallCode | BatteryVoltage | BatteryCurrent | BatteryTemperature => {
            [0.0, 4095.0]
        }
        Gyro(_) | Accel(_) => [i16::MIN.into(), i16::MAX.into()],
        Pulses(_) | FanTach | AdapterVoltage => [0.0, f64::INFINITY],
        Current(_) | AdapterCurrent => [f64::NEG_INFINITY, f64::INFINITY],
    }
}

/// Where the sensor behind `source` sits in the body frame: origin on the floor
/// below the middle of the wheel axle.
fn pose(robot: &Robot, source: Source) -> [f64; 6] {
    let name = match source {
        Gyro(_) | Accel(_) => robot
            .model
            .sensors
            .iter()
            .find(|s| s.kind == "imu")
            .map(|s| s.name.as_str()),
        FloorDrop(i) | FloorCode(i) => robot.floor_sensors().map(|s| s.name.as_str()).nth(i),
        WallCode => Some("wall_follow"),
        _ => None,
    };
    let Some(sensor) = name.and_then(|name| robot.model.sensors.iter().find(|s| s.name == name))
    else {
        return [f64::NAN; 6];
    };
    let link = robot.model.links[sensor.link].pose;
    let turn = crate::description::rotation(link);
    let own = crate::description::rotation(sensor.pose);
    let at: [f64; 3] =
        std::array::from_fn(|i| link[i] + (0..3).map(|k| turn[i][k] * sensor.pose[k]).sum::<f64>());
    let m: [[f64; 3]; 3] = std::array::from_fn(|i| {
        std::array::from_fn(|j| (0..3).map(|k| turn[i][k] * own[k][j]).sum())
    });
    // The description's frame is the shell's centre, `shell_x` ahead of the axle.
    [
        at[0] + robot.shell_x,
        at[1],
        at[2],
        m[2][1].atan2(m[2][2]),
        (-m[2][0]).clamp(-1.0, 1.0).asin(),
        m[1][0].atan2(m[0][0]),
    ]
}

/// What a session publishes of the board: each input that a pin of `view`
/// carries, in its unit; what drives the cleaning motors (fan, main brush, side
/// brush) and the panel's lights; and what only the simulator knows.
pub(crate) fn published(
    robot: &Robot,
    view: &Board,
    drives: [f64; 3],
    led: [f64; 4],
    pulses: [u64; 3],
) -> Vec<Published> {
    let mut all: Vec<Published> = inputs(robot, Role::Both)
        .into_iter()
        .filter_map(|input| {
            let (value, scale) = at_pin(robot, input.source, view)?;
            Some((input.name, input.unit, value * scale))
        })
        .collect();
    for output in outputs(robot, Role::Both) {
        let value = match output.sink {
            Sink::Fan => drives[0],
            Sink::MainBrush => drives[1],
            Sink::SideBrush => drives[2],
            Sink::Led(i) => led[i],
            Sink::ChargerGate => f64::from(u8::from(view.flags & io::CHARGE_GATE != 0)),
            Sink::WheelDuty(_) | Sink::Lidar | Sink::ChargerCurrent => continue,
        };
        all.push((output.name, output.unit, value));
    }
    if view.flags & io::BATTERY != 0 {
        let truth = [
            view.battery_soc,
            f64::from(u8::from(view.flags & io::BATTERY_CUT != 0)),
            view.battery_a,
            view.battery_c,
        ];
        all.extend(
            TRUE_BATTERY
                .iter()
                .zip(truth)
                .map(|(&(name, unit), value)| (name.into(), unit, value)),
        );
        if has_receivers(robot) {
            all.extend(
                RECEIVED_PULSES
                    .iter()
                    .zip(pulses)
                    .map(|(name, n)| ((*name).into(), "count", n as f64)),
            );
        }
    }
    all
}

/// Value of an input at the start of a step: the measurements of the engine and
/// what stands at the board's pins.
pub(crate) fn value(robot: &Robot, source: Source, sensors: &Sensors, view: &Board) -> f64 {
    let bit = |mask: u32, i: usize| f64::from((mask >> i) & 1);
    match source {
        Pulses(side) => sensors.pulses[side] as f64,
        Gyro(axis) => f64::from(sensors.raw_gyro[axis]),
        Accel(axis) => f64::from(sensors.raw_accel[axis]),
        Bumper(side) => bit(sensors.bumper, side),
        FloorDrop(i) => bit(sensors.cliff, i),
        Key(key) => bit(sensors.keys, key),
        Cap => bit(sensors.cap, 0).max(at_pin(robot, source, view).map_or(0.0, |(value, _)| value)),
        _ => at_pin(robot, source, view).map_or(0.0, |(value, _)| value),
    }
}

/// The figures of `robot` with their values: what its body is, the same for
/// every processor. `bauds` are the speeds of one processor's ports by name.
pub(crate) fn figures(robot: &Robot, bauds: &[(&str, u32)]) -> Vec<(String, &'static str, f64)> {
    let lidar = robot.lidar;
    let power = robot.charging.as_ref().map(|side| &side.power);
    let circuit = robot.power_circuit.as_ref();
    let mut all = Vec::new();
    for row in FIGURES {
        if let Figure::FloorPlace(axis) = row.kinds[0] {
            for (i, sensor) in robot.floor_sensors().map(|s| s.name.as_str()).enumerate() {
                let value = pose(robot, FloorDrop(i))[axis];
                if value.is_finite() {
                    all.push((row.pattern.replace("cliff_*", sensor), row.unit, value));
                }
            }
            continue;
        }
        for (name, &kind) in expand(row.pattern).into_iter().zip(row.kinds) {
            let value = match kind {
                Figure::Track => Some(robot.track),
                Figure::WheelRadius => {
                    Some(robot.pitch * robot.model.encoder_ticks[0] / std::f64::consts::TAU)
                }
                Figure::PulsesPerTurn => Some(robot.model.encoder_ticks[0]),
                Figure::BodyRadius => Some(robot.radius),
                Figure::BodyX => Some(robot.shell_x),
                Figure::FloorPlace(_) => None,
                Figure::LidarPosition(axis) => lidar.map(|l| [l.forward, 0.0][axis]),
                Figure::LensOffset => lidar.map(|l| l.lens[0]),
                Figure::LensAngle => lidar.map(|l| l.lens[1]),
                Figure::RangeMin => lidar.map(|l| l.range_min),
                Figure::RangeMax => lidar.map(|l| l.range),
                Figure::RaysPerTurn => lidar.map(|l| l.bins as f64),
                Figure::TurnsPerSecond => lidar.map(|l| l.hz),
                Figure::Baud => None,
                Figure::ChargeAmpsPerCode => circuit.map(|c| c.amps_per_code(true)),
                Figure::DischargeAmpsPerCode => circuit.map(|c| c.amps_per_code(false)),
                Figure::Beta => power.map(|p| p.ntc_beta_k),
            };
            all.extend(value.map(|value| (name, row.unit, value)));
        }
    }
    all.extend(
        bauds
            .iter()
            .map(|(port, baud)| (format!("port.{port}.baud"), "1/s", f64::from(*baud))),
    );
    all
}

/// The page `docs/firmware-names.md`.
#[cfg(test)]
fn page() -> String {
    use std::fmt::Write as _;
    let mut page = String::from(
        "# Names in the firmware interface\n\n\
         This page is written from the engine's table (`crates/engine/src/library_runner/names.rs`); a test compares them.\n\
         A published name never changes meaning. `sweepersim names --robot ID` lists what one robot has.\n\n\
         A processor has only what it has on the real board: the motion processor everything but the lidar,\n\
         the navigating one the lidar and its motor; one processor for both, and `all`, everything. A robot\n\
         lists only what its description gives it. Names starting `cliff_` and `wall_follow` begin with the\n\
         sensor's name in the description: renaming it in a copied description renames the input. A port is\n\
         named after the processor or device at its other end; every processor has the port `console`.\n\n\
         Codes are 12-bit converter codes, 0 to 4095. `sweepersim_read` gives the unit shown. Switches are 0 or 1.\n",
    );
    let mut section = |title: &str, column: &str, rows: Vec<[String; 3]>| {
        let _ = write!(page, "\n| {title} | {column} | Meaning |\n|---|---|---|\n");
        for [name, middle, meaning] in rows {
            let _ = writeln!(page, "| `{name}` | {middle} | {meaning} |");
        }
    };
    let inputs = INPUTS
        .iter()
        .map(|r| [r.pattern.to_string(), r.unit.into(), r.meaning.into()])
        .collect();
    section("Input", "Unit", inputs);
    let outputs = OUTPUTS
        .iter()
        .map(|(r, [low, high])| {
            // A switch has two values; a share has no unit.
            let range = match r.unit {
                "bool" => format!("{low} or {high}"),
                "1" => format!("{low} to {high}"),
                unit => format!("{low} to {high} {unit}"),
            };
            [r.pattern.to_string(), range, r.meaning.into()]
        })
        .collect();
    section("Output", "Range", outputs);
    let figures = FIGURES
        .iter()
        .map(|r| [r.pattern.to_string(), r.unit.into(), r.meaning.into()])
        .collect();
    section("Figure", "Unit", figures);
    built_in(&mut page);
    page
}

/// What the numbers come to on the built-in robots, from their descriptions.
#[cfg(test)]
fn built_in(page: &mut String) {
    use std::fmt::Write as _;
    page.push_str(
        "\n## From duty to speed\n\n\
         A wheel stands still while the motor's torque is below the friction of its gearbox: below the duty\n\
         `friction × resistance / (torque per ampere × supply)`, or for a description without a motor model\n\
         `friction / stall torque`. Rolling, the casters and the floor add to that,\n\
         and a turn on the spot takes more than straight driving, so start above the figure.\n\
         From there to a duty of 1 the speed rises about evenly up to the top speed, which is measured by a\n\
         run of the simulator, both wheels at 1, straight ahead on the default floor, with the battery as a session\n\
         starts it. A real robot may differ.\n\n\
         | Robot | Gearbox friction alone | Top speed at full duty |\n|---|---|---|\n",
    );
    let robots: Vec<_> = sweepersim_robot_catalog::ROBOTS
        .iter()
        .map(|entry| {
            (
                entry.name,
                crate::description::resolve_value(entry.name)
                    .unwrap()
                    .robot
                    .clone(),
            )
        })
        .collect();
    for (name, robot) in &robots {
        let drive = robot.model.joints.iter().find(|j| j.name == "drive_left");
        // Without a motor model, the duty is a share of the joint's stall torque.
        let figure = drive.and_then(|drive| match robot.model.wheel_motor {
            Some(motor) => {
                let duty = drive.friction * motor.resistance_ohm
                    / (motor.torque_nm_per_a * motor.reference_v);
                Some(format!("{duty:.2} (at {} V)", motor.reference_v))
            }
            None => drive
                .effort
                .map(|stall| format!("{:.2}", drive.friction / stall)),
        });
        // The pack a session starts with feeds the motors, where there is one.
        let pack = robot
            .charging
            .as_ref()
            .map(|c| crate::sensors::battery::Battery::new(c.power.clone()).terminal_v);
        let speed = crate::physics::dynamics::top_speed(&robot.model, pack);
        let figure = figure.unwrap_or_else(|| "no drive".into());
        let _ = writeln!(page, "| `{name}` | {figure} | {speed:.2} m/s |");
    }
    page.push_str(
        "\n## The wall sensor\n\n\
         `wall_follow.code` is one beam from the side of the robot. The code rises as the wall comes closer, but\n\
         nothing to see reads lower than a wall at the far end of the range.\n\n\
         | Robot | Looks | Touching the shell | At the end of its range | Nothing there |\n|---|---|---|---|---|\n",
    );
    for (name, robot) in &robots {
        let Some((sensor, wall)) = robot
            .model
            .sensors
            .iter()
            .find_map(|s| s.wall.as_ref().map(|w| (s, w)))
        else {
            let _ = writeln!(page, "| `{name}` | no wall sensor | | | |");
            continue;
        };
        let degrees = sensor.pose[5].to_degrees();
        let side = if degrees < 0.0 { "right" } else { "left" };
        let last = wall.counts.len() - 1;
        let _ = writeln!(
            page,
            "| `{name}` | {:.0} degrees to the {side} of straight ahead | {} | {} at {:.0} mm from the shell | {} |",
            degrees.abs(),
            wall.near,
            wall.counts[last],
            last as f64 * wall.spacing,
            wall.miss,
        );
    }
}

#[cfg(test)]
mod tests;
