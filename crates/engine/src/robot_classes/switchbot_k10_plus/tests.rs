// SPDX-License-Identifier: Apache-2.0
//! The class with a scripted processor in the RK3308's place.

use super::*;
use crate::description::Role;
use crate::processor::{HostCost, Point, PointKind, ResetCause};
use crate::{physics::disturbances::Disturbance, session::Removable};
use std::{borrow::Cow, cell::RefCell, rc::Rc};
use sweepersim_error::Error;

const DESCRIPTION: &str = include_str!("../../../../../robots/k10-plus/robot.sdf");

/// What stands on the stand-in's points, by name, and how often each changed
/// level.
#[derive(Default)]
struct Points {
    names: Vec<String>,
    values: Vec<Value>,
    changes: Vec<u32>,
    /// The bytes given to each serial port.
    given: Vec<(Point, u8)>,
    /// Bytes its radio port sends in the next slice.
    on_the_air: Vec<u8>,
    /// It takes levels ahead of their moments.
    sets_ahead: bool,
    /// Every change of a level: when, which point, and to what.
    levels: Vec<(u64, usize, bool)>,
}

impl Points {
    fn level(&mut self, at: u64, point: usize, high: bool) {
        if self.values[point] != Value::Level(high) {
            self.values[point] = Value::Level(high);
            self.changes[point] += 1;
            self.levels.push((at, point, high));
        }
    }
}

#[derive(Clone, Default)]
struct Script(Rc<RefCell<Points>>);

impl Script {
    fn at(&self, name: &str) -> usize {
        let mut points = self.0.borrow_mut();
        points
            .names
            .iter()
            .position(|n| n == name)
            .unwrap_or_else(|| {
                points.names.push(name.into());
                points.values.push(Value::Open);
                points.changes.push(0);
                points.names.len() - 1
            })
    }
    fn put(&self, name: &str, value: Value) {
        let at = self.at(name);
        self.0.borrow_mut().values[at] = value;
    }
    fn seen(&self, name: &str) -> Value {
        let at = self.at(name);
        self.0.borrow().values[at].clone()
    }
    fn numbers(&self, name: &str) -> Vec<f64> {
        match self.seen(name) {
            Value::Numbers(numbers) => numbers,
            other => panic!("{name} shows {other:?}"),
        }
    }
    fn changes(&self, name: &str) -> u32 {
        let at = self.at(name);
        self.0.borrow().changes[at]
    }
}

struct StandIn {
    script: Script,
    /// Bytes its console sends, each at its tick.
    sends: Vec<(u64, u8)>,
    now: u64,
    until: u64,
    /// Levels for moments to come.
    later: Vec<(u64, usize, bool)>,
}

impl Processor for StandIn {
    fn point(&self, name: &str, _: PointKind) -> Result<Point, Error> {
        Ok(Point(self.script.at(name) as u32))
    }
    fn now(&self) -> u64 {
        self.now
    }
    fn begin(&mut self, until: u64) -> Result<u64, Error> {
        self.until = until;
        Ok(self.now)
    }
    fn finish(&mut self, out: &mut Vec<Happened>) -> Result<u64, Error> {
        self.now = self.now.max(self.until);
        self.later.sort_by_key(|&(at, ..)| at);
        let due = self.later.partition_point(|&(at, ..)| at <= self.now);
        for (at, point, high) in self.later.drain(..due) {
            self.script.0.borrow_mut().level(at, point, high);
        }
        let port = Point(self.script.at("UART2") as u32);
        while self.sends.first().is_some_and(|&(at, _)| at <= self.now) {
            let (at, byte) = self.sends.remove(0);
            out.push(Happened::Byte { at, port, byte });
        }
        let radio = Point(self.script.at("UART0") as u32);
        for byte in std::mem::take(&mut self.script.0.borrow_mut().on_the_air) {
            out.push(Happened::Byte {
                at: self.now,
                port: radio,
                byte,
            });
        }
        Ok(self.now)
    }
    fn reset(&mut self, _: ResetCause) -> Result<(), Error> {
        Ok(())
    }
    fn set(&mut self, point: Point, value: Value) {
        let mut points = self.script.0.borrow_mut();
        let at = point.0 as usize;
        match value {
            Value::Level(high) => points.level(self.now, at, high),
            value => points.values[at] = value,
        }
    }
    fn sets_ahead(&self) -> bool {
        self.script.0.borrow().sets_ahead
    }
    fn set_at(&mut self, at: u64, point: Point, high: bool) {
        assert!(at > self.now && self.sets_ahead());
        self.later.push((at, point.0 as usize, high));
    }
    fn get(&self, point: Point) -> Value {
        self.script.0.borrow().values[point.0 as usize].clone()
    }
    fn send(&mut self, port: Point, byte: u8) -> Result<bool, Error> {
        self.script.0.borrow_mut().given.push((port, byte));
        Ok(true)
    }
    fn waiting(&self, _: Point) -> usize {
        0
    }
    fn frame_ticks(&self, _: Point) -> Option<u64> {
        None
    }
    fn registers(&self) -> Vec<(&'static str, u64)> {
        Vec::new()
    }
    fn read(&self, _: u64, _: usize) -> Result<Cow<'_, [u8]>, Error> {
        Err(Error::fault("no memory"))
    }
    fn report(&self) -> HostCost {
        HostCost {
            describe: "stand-in".into(),
            quanta: 4,
            ..Default::default()
        }
    }
}

#[test]
fn a_run_s_account_says_what_its_processor_cost_the_host() {
    let (class, _) = open();
    let line = class.account();
    assert!(
        line.starts_with("IPC stand-in quanta=4 host_wait=0.000s"),
        "{line}"
    );
}

/// A walled room of 4 by 3 m, the robot in its middle heading along x.
fn open() -> (SwitchbotK10Plus, Script) {
    open_sending(Vec::new())
}

/// The same, its console sending these bytes.
fn open_sending(sends: Vec<(u64, u8)>) -> (SwitchbotK10Plus, Script) {
    open_read(sends, Default::default())
}

/// The same, publishing what a viewer reads to `readouts`.
fn open_read(sends: Vec<(u64, u8)>, readouts: Arc<Readouts>) -> (SwitchbotK10Plus, Script) {
    open_at([2., 1.5, 0.], sends, readouts, Default::default())
}

/// The same room with `ground` in it, the robot starting at `at`.
fn open_at(
    at: [f64; 3],
    sends: Vec<(u64, u8)>,
    readouts: Arc<Readouts>,
    ground: crate::scene::geometry_files::GroundSpec,
) -> (SwitchbotK10Plus, Script) {
    let robot = Robot::parse(DESCRIPTION).unwrap();
    open_robot(robot, at, sends, readouts, ground)
}

/// The one measured robot, `units/first.sdf`.
fn measured_robot() -> Robot {
    let file = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../robots/k10-plus/units/first.sdf"
    );
    crate::description::resolve_value(file).unwrap().robot
}

/// The same room, the robot as `robot` describes it.
fn open_robot(
    robot: Robot,
    at: [f64; 3],
    sends: Vec<(u64, u8)>,
    readouts: Arc<Readouts>,
    ground: crate::scene::geometry_files::GroundSpec,
) -> (SwitchbotK10Plus, Script) {
    let robot = Arc::new(robot);
    let script = Script::default();
    let chip = StandIn {
        script: script.clone(),
        sends,
        now: 0,
        until: 0,
        later: Vec::new(),
    };
    let wall = "#".repeat(80);
    let grid = wall.clone() + &format!("#{}#", ".".repeat(78)).repeat(58) + &wall;
    let room = Room {
        width: 80,
        height: 60,
        cell: 0.05,
        at,
        grid: &grid,
        edge: None,
        ground: &ground,
    };
    let class =
        SwitchbotK10Plus::open(robot, Box::new(chip), "linux", &room, None, readouts).unwrap();
    (class, script)
}

fn run(class: &mut SwitchbotK10Plus, seconds: f64) {
    let until = class.now() + (seconds * tick::PER_SECOND as f64) as u64;
    while class.now() < until {
        class.run(until, &mut Vec::new()).unwrap();
    }
}

fn drive(script: &Script, left: f64, right: f64) {
    // The right motor is mirrored: its direction pin is low going forward.
    for (power, direction, forward_is_high, pwm, duty) in [
        ("GPIO1_A5", "GPIO4_D6", true, "PWM5", left),
        ("GPIO1_A6", "GPIO4_D5", false, "PWM6", right),
    ] {
        script.put(power, Value::Level(true));
        script.put(direction, Value::Level((duty >= 0.0) == forward_is_high));
        script.put(pwm, Value::Share(duty.abs()));
    }
}

#[test]
fn a_switched_off_robot_shows_its_resting_inputs() {
    let (_, script) = open();
    // Active low switches and keys, and the dust bin in place.
    for pad in [
        "GPIO1_A3", "GPIO1_A4", "GPIO0_A6", "GPIO1_C6", "GPIO4_B6", "GPIO4_B7",
    ] {
        assert_eq!(script.seen(pad), Value::Level(true), "{pad}");
    }
    assert_eq!(script.seen("GPIO1_C5"), Value::Level(false));
    assert_eq!(script.numbers("cliff_front.reflection"), [1.4]);
    let pack = script.numbers("switch.in7")[0];
    assert!((1.3..1.6).contains(&pack), "{pack}");
    // The IMU is face down.
    assert!(script.numbers("imu.accel")[2] < -9.0);
}

/// The chip lies face down under the board, turned a quarter: its +y points
/// ahead. The real robot's own messages show speeding up forward on their -y
/// and a turn to the left as positive z, and they turn the chip's y and z
/// round.
#[test]
fn the_imu_is_turned_a_quarter_under_the_board() {
    let (mut class, script) = open();
    let (forward, up, left_turn) = (1.0, 9.81, 0.5);
    class.motion([forward, 0.0, up], [0.0, 0.0, left_turn]);
    let close = |name: &str, want: [f64; 3]| {
        let seen = script.numbers(name);
        assert!(
            seen.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-5),
            "{name}: {seen:?}, not {want:?}"
        );
    };
    close("imu.accel", [0.0, forward, -up]);
    close("imu.gyro", [0.0, 0.0, -left_turn]);
}

/// Left, ahead and right, as the robot's three emitters and converter inputs
/// are named: the fourth input of the kernel's description is left open.
#[test]
fn three_floor_sensors_stand_left_ahead_and_right() {
    let robot = Robot::parse(DESCRIPTION).unwrap();
    let names = robot.floor_names();
    assert_eq!(names, ["cliff_left", "cliff_front", "cliff_right"]);
    // Where the windows are: from the axle as measured, their heights derived.
    let places = [
        [0.030, 0.102, 0.021],
        [0.113, 0.0, 0.020],
        [0.030, -0.102, 0.021],
    ];
    for (sensor, at) in robot.floor_sensors().zip(places) {
        let [x, y, z, ..] = sensor.pose;
        assert_eq!([x, y, z], at, "{}", sensor.name);
    }
    let wired: Vec<(&str, &str, &str)> = robot
        .circuits
        .iter()
        .filter(|(_, c)| c.part == "reflective")
        .inspect(|(_, c)| assert_eq!(c.option("active").unwrap(), "low", "{}", c.name))
        .map(|(_, c)| {
            (
                c.name.as_str(),
                c.place(0).unwrap(),
                c.option("emitter").unwrap(),
            )
        })
        .collect();
    assert_eq!(
        wired,
        [
            ("cliff_right", "SARADC_IN0", "GPIO0_B7"),
            ("cliff_front", "SARADC_IN1", "GPIO2_B4"),
            ("cliff_left", "SARADC_IN3", "GPIO2_C0"),
        ]
    );
}

#[test]
fn duty_on_the_pwm_pins_moves_the_body_and_its_sensors_say_so() {
    let (mut class, script) = open();
    drive(&script, 0.6, 0.6);
    run(&mut class, 1.0);
    let x = class.truth().pose[0];
    assert!(x > 2.1, "{x}");
    for encoder in ["GPIO4_B2", "GPIO4_B3"] {
        // 0.31 mm a pulse, two edges each, over at least 10 cm.
        assert!(
            script.changes(encoder) > 500,
            "{encoder}: {}",
            script.changes(encoder)
        );
    }
    assert!(
        script.numbers("switch.in4")[0] > 0.08,
        "the left wheel's current"
    );
}

#[test]
fn a_supplied_scanner_is_given_the_room() {
    let (mut class, script) = open();
    run(&mut class, 0.5);
    let dark = script.numbers("scanner.ranges");
    assert_eq!(dark.len(), 400);
    assert!(
        dark.iter().all(|&mm| mm == 0.0),
        "an unsupplied scanner measures nothing"
    );
    script.put("GPIO1_A2", Value::Level(true));
    run(&mut class, 0.5);
    let ranges = script.numbers("scanner.ranges");
    let seen: Vec<f64> = ranges.iter().copied().filter(|&mm| mm > 0.0).collect();
    // Every wall is in range, so what is missing is what the cap's posts hide:
    // about 57 points a turn on a real K10+, in six sectors.
    let hidden = ranges.len() - seen.len();
    assert!(
        (54..=64).contains(&hidden),
        "{hidden} of {} points hidden",
        ranges.len()
    );
    // Ahead 2 m to the wall, behind 2 m, to the sides 1.5 m, at the bearings
    // beside the posts that hold the scanner's cap. The scanner's angle zero
    // points 124 degrees clockwise from forward, as measured on a K10+: 137 of
    // its 400 points.
    for (bearing, wall) in [(0, 1950.0), (100, 1450.0), (200, 1950.0), (288, 1465.0)] {
        let first = bearing + 400 - 137;
        let near: Vec<f64> = (first..first + 5)
            .map(|a| ranges[a % 400])
            .filter(|&mm| mm > 0.0)
            .collect();
        let mean = near.iter().sum::<f64>() / near.len() as f64;
        assert!(
            (mean - wall).abs() < 120.0,
            "bearing {bearing}: {mean} mm, wall at {wall}"
        );
    }
}

/// The module's angle `0.9 * i` is the sample cast at that angle from the
/// scanner's zero, which the measured robot has 123.7 degrees clockwise from
/// forward.
#[test]
fn the_module_s_angles_are_the_bearings_cast() {
    let readouts: Arc<Readouts> = Default::default();
    readouts.posted.keep();
    let (mut class, script) = open_robot(
        measured_robot(),
        [2., 1.5, 0.],
        Vec::new(),
        readouts.clone(),
        Default::default(),
    );
    script.put("GPIO1_A2", Value::Level(true));
    run(&mut class, 0.5);
    let ranges = script.numbers("scanner.ranges");
    let mut rows = vec![crate::host::RayRow::default(); 400];
    let taken = readouts.posted.read_scan(0, &mut rows).expect("a scan");
    let mut echoes = 0;
    for row in &rows[..taken.count] {
        let mm = ranges[row.bin as usize];
        if mm == 0.0 {
            continue;
        }
        echoes += 1;
        assert!(
            (mm - row.metres * 1000.0).abs() < 100.0,
            "angle {}",
            row.bin
        );
        let clockwise = (-(row.to[1] - row.from[1]).atan2(row.to[0] - row.from[0])).to_degrees();
        let off = (clockwise - 123.7 - 0.9 * f64::from(row.bin) + 180.0).rem_euclid(360.0) - 180.0;
        // The body's small settling tilts the drawn ray.
        assert!(off.abs() < 0.01, "angle {}: {off} degrees off", row.bin);
    }
    assert!(echoes > 300, "{echoes}");
}

#[test]
fn the_cap_s_posts_hide_the_scan_angles_they_hide_on_the_real_robot() {
    // Their angles were measured on this robot, so it is asked for them.
    let (mut class, script) = open_robot(
        measured_robot(),
        [2., 1.5, 0.],
        Vec::new(),
        Default::default(),
        Default::default(),
    );
    script.put("GPIO1_A2", Value::Level(true));
    run(&mut class, 0.5);
    let ranges = script.numbers("scanner.ranges");
    // The middle of each run of angles without an echo, degrees.
    let start = ranges.iter().position(|&mm| mm > 0.0).unwrap();
    let mut centres = Vec::new();
    let mut since = None;
    for i in start..=start + 400 {
        match (ranges[i % 400] == 0.0, since) {
            (true, None) => since = Some(i),
            (false, Some(first)) => {
                centres.push(((first + i - 1) as f64 / 2.0 * 0.9) % 360.0);
                since = None;
            }
            _ => {}
        }
    }
    // The three sectors the posts hide from the laser, at any distance, in the
    // module's own angles: measured on a K10+ over three cleanings.
    let measured = [143.2, 24.0, 263.2];
    let off: f64 = measured
        .iter()
        .map(|m| {
            centres
                .iter()
                .map(|c| c - m)
                .min_by(|a, b| a.abs().total_cmp(&b.abs()))
                .unwrap()
        })
        .sum::<f64>()
        / 3.0;
    assert!(off.abs() < 0.6, "{off} degrees off on average: {centres:?}");
}

/// The distance in a packet's point is the one the head measured when it was
/// there, as on the real module: the robot's software takes each point for a
/// measurement of the moment it arrives, so on a turning robot an old one puts
/// the walls off by the turn made since.
#[test]
fn a_turning_robot_s_scan_is_as_fresh_as_its_packets() {
    let (mut class, script) = open();
    let mut part = sweepersim_parts::CamsenseX2::new();
    let ms = tick::PER_MS;
    let (mut headings, mut points): (Vec<f64>, Vec<(u64, f64, f64)>) = (Vec::new(), Vec::new());
    for at in 1..=3000 {
        if at == 100 {
            script.put("GPIO1_A2", Value::Level(true));
        }
        if at == 300 {
            drive(&script, -0.5, 0.5);
        }
        while class.now() < at * ms {
            class.run(at * ms, &mut Vec::new()).unwrap();
        }
        headings.push(class.truth().pose[2]);
        part.set_power(script.seen("GPIO1_A2") == Value::Level(true));
        let ranges = match script.seen("scanner.ranges") {
            Value::Numbers(ranges) => ranges,
            _ => Vec::new(),
        };
        let sent = part.advance(at * 1_000_000, |angle| {
            ranges
                .get((angle / 0.9).round() as usize % 400)
                .filter(|&&mm| mm > 0.0)
                .map(|&mm| mm as u16)
        });
        // Packets of 36 bytes: the first angle, then eight points of three.
        for packet in sent.chunks(36) {
            let first = f64::from(u16::from_le_bytes([packet[6], packet[7]]) - 0xa000) / 64.0;
            for (i, point) in packet[8..32].chunks(3).enumerate() {
                if at > 1000 && point[1] & 0x80 == 0 {
                    let mm = u16::from_le_bytes([point[0], point[1] & 0x3f]);
                    points.push((at, first + 0.9 * i as f64, f64::from(mm) / 1000.0));
                }
            }
        }
    }
    for i in 1..headings.len() {
        let turn = (headings[i] - headings[i - 1]).rem_euclid(std::f64::consts::TAU);
        headings[i] = headings[i - 1]
            + if turn > std::f64::consts::PI {
                turn - std::f64::consts::TAU
            } else {
                turn
            };
    }
    assert!(
        (headings[2999] - headings[999]).abs() > 2.0,
        "the robot turns"
    );
    // The distance from the scanner to the room's walls along a bearing
    // clockwise from its zero, the robot heading `yaw`.
    let wall = |yaw: f64, angle: f64| {
        let (sin, cos) = (yaw - (angle + 124.0).to_radians()).sin_cos();
        let (x, y) = (2.0 + 0.01 * yaw.cos(), 1.5 + 0.01 * yaw.sin());
        let along = |from: f64, to: f64, step: f64| {
            if step > 0.0 {
                (to - from) / step
            } else {
                (0.05 - from) / step
            }
        };
        along(x, 3.95, cos).min(along(y, 2.95, sin))
    };
    // How long ago the robot headed as the points say.
    let misfit = |age: u64| {
        points
            .iter()
            .map(|&(at, angle, m)| {
                (m - wall(headings[(at - age) as usize - 1], angle))
                    .abs()
                    .min(0.2)
            })
            .sum::<f64>()
    };
    let age = (0..300)
        .min_by(|&a, &b| misfit(a).total_cmp(&misfit(b)))
        .unwrap();
    assert!(points.len() > 3000, "{}", points.len());
    assert!(age <= 30, "the points are {age} ms old");
}

#[test]
fn a_wall_ahead_closes_the_bumper() {
    let (mut class, script) = open();
    drive(&script, 0.8, 0.8);
    run(&mut class, 9.0);
    for bumper in ["GPIO1_A3", "GPIO1_A4"] {
        assert_eq!(
            script.seen(bumper),
            Value::Level(false),
            "{bumper}, x {}",
            class.truth().pose[0]
        );
    }
}

/// The wheels' currents as measured on a K10+ cleaning a room, in the log unit
/// of its software, 131 of them a volt at the converter: 13 to 15 driving
/// straight, 48 at the highest there and 73 at the highest in its logs. Held
/// against a wall the simulated wheels stay between the two.
#[test]
fn a_wheel_draws_what_was_measured_driving_and_pressed() {
    let (mut class, script) = open();
    let current = || 131.0 * script.numbers("switch.in4")[0];
    let pressed = || script.seen("GPIO1_A3") == Value::Level(false);
    drive(&script, 0.6, 0.6);
    run(&mut class, 1.5);
    let free = current();
    assert!((13.0..=15.0).contains(&free), "{free}");
    run(&mut class, 12.0);
    assert!(pressed(), "x {}", class.truth().pose[0]);
    let mean = (0..100)
        .map(|_| {
            run(&mut class, 0.02);
            current()
        })
        .sum::<f64>()
        / 100.0;
    assert!((57.0..=69.0).contains(&mean), "{mean}");
}

#[test]
fn a_console_line_is_told_at_the_time_its_end_left_the_port() {
    let (mut class, _) = open_sending(vec![(100, b'o'), (200, b'k'), (300, b'\n')]);
    let mut told = Vec::new();
    class.run(tick::PER_MS, &mut told).unwrap();
    assert_eq!(
        told,
        [Told::Console {
            at: 300,
            line: b"ok".to_vec()
        }]
    );
}

#[test]
fn the_kernel_is_told_the_console_the_description_wires() {
    let robot = Robot::parse(DESCRIPTION).unwrap();
    assert_eq!(
        session::bootargs(&robot, "linux").unwrap(),
        "earlycon=uart8250,mmio32,0xff0c0000"
    );
    let moved = Robot::parse(&DESCRIPTION.replace("linux:UART2", "linux:UART4")).unwrap();
    assert_eq!(
        session::bootargs(&moved, "linux").unwrap(),
        "earlycon=uart8250,mmio32,0xff0e0000"
    );
}

#[test]
fn a_key_is_at_its_pin_for_as_long_as_it_is_held() {
    let (mut class, script) = open();
    class.press(0, 300);
    assert_eq!(script.seen("GPIO0_A6"), Value::Level(false));
    run(&mut class, 0.29);
    assert_eq!(script.seen("GPIO0_A6"), Value::Level(false));
    run(&mut class, 0.02);
    assert_eq!(script.seen("GPIO0_A6"), Value::Level(true));
}

/// Firmware written for the K10+ is given its battery, bin, wheel currents,
/// charger and what its receivers see of the station.
#[test]
fn firmware_libraries_are_given_the_pack_and_the_motors() {
    use crate::library_runner::names;
    let robot = Robot::parse(DESCRIPTION).unwrap();
    let inputs: Vec<_> = names::inputs(&robot, Role::Both)
        .into_iter()
        .map(|i| i.name.to_string())
        .collect();
    for name in [
        "battery.voltage",
        "bin.removed",
        "wheel.left.current",
        "wheel.right.current",
        "dock.present",
        "dock_ir.top.level",
    ] {
        assert!(inputs.iter().any(|i| i == name), "{name}");
    }
}

/// The engine offers the processor its flash image, where this computer can
/// virtualise it, and firmware libraries, but no register library.
#[test]
fn the_engine_offers_the_image_or_libraries() {
    use crate::description::{choices, image_forms, ImageKind};
    let robot = Robot::parse(DESCRIPTION).unwrap();
    assert_eq!(
        crate::robot_classes::class_of(robot.board.as_deref()).board,
        "k10_plus_mainboard"
    );
    let sets = choices(&robot);
    let offered = |kind| sets.iter().any(|set| set.get("linux") == Some(&kind));
    assert_eq!(offered(ImageKind::Image), !image_forms("RK3308").is_empty());
    assert!(offered(ImageKind::FirmwareLibrary));
    assert!(!offered(ImageKind::RegisterLibrary));
}

/// An app is given the body's live values and the scanner's samples, and
/// nothing the class has no knowledge of.
#[test]
fn an_app_is_shown_the_body_and_the_scan() {
    use crate::observe::latest_io::*;
    let readouts: Arc<Readouts> = Default::default();
    readouts.posted.keep();
    let (mut class, script) = open_read(Vec::new(), readouts.clone());
    script.put("GPIO1_A2", Value::Level(true));
    drive(&script, 0.6, 0.6);
    run(&mut class, 1.0);
    let row = readouts.live().expect("a live row");
    assert!(
        row.pulses.iter().all(|&pulses| pulses > 100),
        "{:?}",
        row.pulses
    );
    assert!(
        row.duty.iter().all(|duty| (duty - 0.6).abs() < 1e-9),
        "{:?}",
        row.duty
    );
    assert!(
        row.rim.iter().all(|&rim| rim > 0.05) && row.velocity[0] > 0.05,
        "{:?} {:?}",
        row.rim,
        row.velocity
    );
    // Every fitted floor sensor, over floor.
    assert_eq!((row.flags & 0xf00, row.cliff), (0x700, 0));
    assert!(
        row.flags & IMU_VALID != 0 && row.raw_accel[2].unsigned_abs() > 1000,
        "{:?}",
        row.raw_accel
    );
    assert_eq!(
        row.flags & (HAS_WALL | HAS_DOCK_IR | HAS_DOCK_POWER | CLIFF_ADC),
        0
    );
    // It has receivers and no station stands here.
    assert_ne!(row.flags & NO_STATION, 0);
    let mut rays = vec![Default::default(); crate::host::SCAN_RAYS];
    let taken = readouts.posted.read_scan(0, &mut rays).expect("a scan");
    assert!(taken.count > 300, "{}", taken.count);
}

/// The switches that close are in the live row, one bit a side.
#[test]
fn a_closed_bumper_is_in_the_live_row() {
    let readouts: Arc<Readouts> = Default::default();
    let (mut class, script) = open_read(Vec::new(), readouts.clone());
    drive(&script, 0.8, 0.8);
    run(&mut class, 9.0);
    assert_ne!(readouts.live().expect("a live row").bumper, 0);
}

#[test]
fn the_mop_s_parts_start_off_and_a_hand_puts_them_on() {
    let (mut class, script) = open();
    // Active low: high says that there is nothing.
    let pads = |script: &Script| ["GPIO1_B1", "GPIO1_B2"].map(|pad| script.seen(pad));
    let (off, on) = (Value::Level(true), Value::Level(false));
    assert_eq!(pads(&script), [off.clone(), off.clone()]);
    for (kind, target) in [("cloth_fitted", "cloth"), ("tank_fitted", "tank")] {
        class
            .disturb(Disturbance::new(kind, target, true, &[], &[], &[]).unwrap())
            .unwrap();
    }
    run(&mut class, 0.1);
    assert_eq!(pads(&script), [on.clone(), on.clone()]);
    class
        .disturb(Disturbance::Part {
            part: Removable::WaterTank,
            fitted: false,
        })
        .unwrap();
    run(&mut class, 0.1);
    assert_eq!(pads(&script), [on, off]);
    assert_eq!(
        script.seen("GPIO1_C5"),
        Value::Level(false),
        "the bin stays in"
    );
}

#[test]
fn a_robot_has_the_removable_parts_its_description_gives() {
    let k10 = Robot::parse(DESCRIPTION).unwrap();
    assert_eq!(k10.removable_parts().collect::<Vec<_>>(), Removable::ALL);
    assert_eq!(
        Removable::ALL.map(|part| k10.fitted_at_start(part)),
        [true, false, false]
    );
    let s50 = Robot::parse(include_str!("../../../../../robots/s50/robot.sdf")).unwrap();
    assert_eq!(
        s50.removable_parts().collect::<Vec<_>>(),
        [Removable::DustBin]
    );
}

/// Either a `bin_out` wire or `sim:switches` gives a robot its bin.
#[test]
fn a_bin_is_had_by_its_wire_or_by_the_switches() {
    let wired = Robot::parse(&DESCRIPTION.replace("<sim:switches/>", "")).unwrap();
    assert!(wired.switches.is_none() && wired.wires.contains_key("bin_out"));
    assert!(wired.has_removable(Removable::DustBin));
    let unwired = DESCRIPTION.replace(
        r#"<sim:wire signal="bin_out" active="high">linux:GPIO1_C5</sim:wire>"#,
        "",
    );
    let switched = Robot::parse(&unwired).unwrap();
    assert!(switched.switches.is_some() && !switched.wires.contains_key("bin_out"));
    assert!(switched.has_removable(Removable::DustBin));
}

/// A scene's station stands at the left wall of the room, the robot seated on
/// it: its rear to the station.
fn open_seated() -> (SwitchbotK10Plus, Script) {
    let dock = crate::dock::fixture([0.1, 1.5, 0.]).dock;
    open_at(
        [0.3786, 1.5, 0.],
        Vec::new(),
        Default::default(),
        crate::scene::geometry_files::GroundSpec {
            dock,
            ..Default::default()
        },
    )
}

#[test]
fn a_seated_robot_senses_its_station_and_loses_it_driving_off() {
    let (mut class, script) = open_seated();
    run(&mut class, 0.1);
    assert_eq!(
        script.seen("GPIO4_D4"),
        Value::Level(false),
        "charger present"
    );
    assert!(class.power().unwrap().contact);
    // The software reports a fault of the line outside 430 to 550 of 1023.
    let raw = script.numbers("switch.in3")[0] / 1.8 * 1024.0;
    assert!((430.0..=550.0).contains(&raw), "{raw}");
    drive(&script, 0.6, 0.6);
    run(&mut class, 1.0);
    assert_eq!(script.seen("GPIO4_D4"), Value::Level(true));
    // Away from it the line still reads inside the software's range: a K10+
    // reports nothing of the station while it cleans a room.
    let raw = script.numbers("switch.in3")[0] / 1.8 * 1024.0;
    assert!((430.0..=550.0).contains(&raw), "{raw}");
}

#[test]
fn a_seated_robot_charges_while_it_enables_its_charger() {
    let (mut class, script) = open_seated();
    let cells = |class: &SwitchbotK10Plus| class.world.charging.as_ref().unwrap().battery.cell_a;
    // Charge enable is active low.
    script.put("GPIO2_A6", Value::Level(true));
    run(&mut class, 0.1);
    assert_eq!(cells(&class), 0.0);
    script.put("GPIO2_A6", Value::Level(false));
    let before = script.numbers("switch.in7")[0];
    run(&mut class, 0.1);
    // Constant current.
    assert!((cells(&class) - 1.3).abs() < 1e-9, "{}", cells(&class));
    assert!(script.numbers("switch.in7")[0] > before);
    // Constant voltage: the nearly full pack takes less.
    class.world.charging.as_mut().unwrap().battery.soc = 0.99;
    run(&mut class, 0.1);
    assert!((0.05..0.5).contains(&cells(&class)), "{}", cells(&class));
}

/// The station's light arrives as low pulses at the pins of the receivers that
/// face it: the two at the front, not the one on the side.
#[test]
fn the_receivers_that_face_the_station_put_out_its_pulses() {
    let dock = crate::dock::fixture([0.1, 1.5, 0.]).dock;
    let ground = crate::scene::geometry_files::GroundSpec {
        dock,
        ..Default::default()
    };
    let (mut class, script) = open_at(
        [0.55, 1.5, std::f64::consts::PI],
        Vec::new(),
        Default::default(),
        ground,
    );
    run(&mut class, 0.5);
    let [left, right, side] = ["GPIO1_C2", "GPIO1_C1", "GPIO2_B5"].map(|pin| script.changes(pin));
    assert!(left >= 60 && right >= 60, "{left} {right}");
    assert!(side <= 1, "{side}");
}

/// Turned so that only its receiver left of forward faces the station, the robot
/// gets the pulses at `GPIO1_C2`. The robot's programs count the station's inner
/// left code there and the inner right code on `GPIO1_C1`; wired the other way
/// round, a centred robot closer than half a metre counts neither.
#[test]
fn the_receiver_left_of_forward_is_the_one_on_gpio1_c2() {
    let dock = crate::dock::fixture([0.1, 1.5, 0.]).dock;
    let ground = crate::scene::geometry_files::GroundSpec {
        dock,
        ..Default::default()
    };
    // The station is 40 degrees to the left of where the robot heads.
    let (mut class, script) = open_at(
        [0.55, 1.5, std::f64::consts::PI - 0.7],
        Vec::new(),
        Default::default(),
        ground,
    );
    run(&mut class, 0.5);
    let [left, right] = ["GPIO1_C2", "GPIO1_C1"].map(|pin| script.changes(pin));
    assert!(left >= 60, "{left}");
    assert!(right <= 1, "{right}");
}

/// A processor that takes levels ahead is given the same ones, at the same
/// moments, as one whose slices end at each.
#[test]
fn levels_handed_ahead_are_those_of_slices_that_end_at_each() {
    let levels = |sets_ahead: bool| {
        let dock = crate::dock::fixture([0.1, 1.5, 0.]).dock;
        let ground = crate::scene::geometry_files::GroundSpec {
            dock,
            ..Default::default()
        };
        let (mut class, script) = open_at(
            [0.6, 1.5, std::f64::consts::PI],
            Vec::new(),
            Default::default(),
            ground,
        );
        script.0.borrow_mut().sets_ahead = sets_ahead;
        drive(&script, 0.6, 0.6);
        script.put("GPIO1_C3", Value::Level(true));
        script.put("PWM1", Value::Share(0.6));
        // Ended each millisecond, as a session ends them.
        for ms in 1..=3000 {
            while class.now() < ms * tick::PER_MS {
                class.run(ms * tick::PER_MS, &mut Vec::new()).unwrap();
            }
        }
        let levels = script.0.borrow().levels.clone();
        (levels, class.slices(), class.sensed().pulses)
    };
    let (stepped, slices, pulses) = levels(false);
    let (ahead, fewer, counted) = levels(true);
    assert!(stepped.len() > 1000, "{}", stepped.len());
    let first = stepped.iter().zip(&ahead).position(|(a, b)| a != b);
    assert_eq!(first.map(|n| (stepped[n], ahead[n])), None);
    assert_eq!((stepped.len(), pulses), (ahead.len(), counted));
    assert!(fewer < slices * 3 / 4, "{fewer} slices, {slices} without");
}

#[test]
fn a_command_goes_out_on_the_radio_port_and_its_answer_is_told() {
    let (mut class, script) = open();
    assert_eq!(
        class.command("clean").unwrap(),
        "to the robot: clean (04 ff ff 70 01)"
    );
    assert_eq!(
        class.command("dock").unwrap(),
        "to the robot: dock (04 ff ff 70 02)"
    );
    assert_eq!(
        class.command("pause").unwrap_err().to_string(),
        "no command named pause"
    );
    let radio = Point(script.at("UART0") as u32);
    let given = script.0.borrow().given.clone();
    assert!(given.iter().all(|&(port, _)| port == radio));
    let bytes: String = given
        .iter()
        .map(|(_, byte)| format!("{byte:02x}"))
        .collect();
    assert_eq!(bytes, "6801000504ffff70014f11976801000504ffff70024e5197");

    script.0.borrow_mut().on_the_air = vec![0x68, 0x01, 0x00, 0x01, 0x50, 0x99, 0x45, 0x97];
    let mut told = Vec::new();
    class.run(class.now() + tick::PER_MS, &mut told).unwrap();
    assert_eq!(
        told,
        [Told::Radio {
            at: class.now(),
            line: "from the robot: accepted (50)".into()
        }]
    );
    // Nothing else goes over the link unasked.
    run(&mut class, 1.0);
    assert_eq!(script.0.borrow().given.len(), given.len());
}

/// What a session is told of the body: the wheels' rim speed as the world has
/// it, and whether each floor sensor sees floor.
#[test]
fn a_session_is_told_the_rim_speed_and_the_floor_sensors() {
    use crate::session::{SensorValue, VirtualTime};
    let (mut class, script) = open();
    drive(&script, 0.5, 0.5);
    run(&mut class, 0.5);
    let list = super::session::observations(class.sensed(), &class.floor_names(), VirtualTime(0));
    let value = |name: &str| list.iter().find(|o| o.sensor.0 == name).map(|o| &o.value);
    for wheel in ["wheel.left.pulses", "wheel.right.pulses"] {
        assert!(
            matches!(value(wheel), Some(&SensorValue::EncoderCount { rim_speed_m_s, .. }) if rim_speed_m_s > 0.05),
            "{wheel}: {:?}",
            value(wheel)
        );
    }
    for name in class.floor_names() {
        assert_eq!(
            value(&format!("{name}.drop")),
            Some(&SensorValue::Cliff(false)),
            "{name}"
        );
    }
}
