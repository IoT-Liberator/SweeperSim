// SPDX-License-Identifier: Apache-2.0
//! The firmware of the reference runs, not an example: it turns every output
//! at its own value, so that a build which drops, swaps or rescales one records
//! something else, finds the station by its infrared, seats and charges. It
//! runs as the whole robot, and leaves out what a robot lacks.
//!
//! The S50's station sends one code per 40 ms slot: 129 and 130 are its inner
//! left and right beams, 132 and 136 the outer ones. A bit is a low pulse on
//! the receiver pin, about 1 ms for 0 and 2.5 ms for 1, most significant first.

use std::fmt::Write as _;
use sweepersim_firmware::{firmware, Firmware, Input, Output, Port, Refusal, Robot, Step};

const MS: u64 = 1_000_000;
const CODES: [u32; 4] = [129, 130, 132, 136];
/// Charging current, A.
const CHARGE_A: f64 = 1.5;
/// What runs while the robot is not on the station, each at its own value.
const CLEANING: [(&str, f64); 4] = [
    ("main_brush.duty", 0.6123),
    ("side_brush.duty", -0.3456),
    ("fan.duty", 0.4567),
    ("lidar.duty", 0.6789),
];
/// The panel's lights, lit all the time.
const LIGHTS: [(&str, f64); 4] = [
    ("led.0", 0.15),
    ("led.1", 0.35),
    ("led.2", 0.55),
    ("led.3", 0.85),
];

#[derive(Default, Clone, Copy)]
struct Receiver {
    fell_ns: u64,
    bits: u32,
    count: u32,
    /// When each of [`CODES`] last arrived.
    heard: [Option<u64>; 4],
}

impl Receiver {
    fn edge(&mut self, time_ns: u64, low: bool) {
        if low {
            // A new frame starts after the gap between slots.
            if time_ns.saturating_sub(self.fell_ns) > 6 * MS {
                (self.bits, self.count) = (0, 0);
            }
            self.fell_ns = time_ns;
            return;
        }
        let one = time_ns.saturating_sub(self.fell_ns) > 7 * MS / 4;
        self.bits = (self.bits << 1 | u32::from(one)) & 0xff;
        self.count += 1;
        if self.count == 8 {
            if let Some(i) = CODES.iter().position(|&code| code == self.bits) {
                self.heard[i] = Some(time_ns);
            }
        }
    }
}

struct Reference {
    pulses: [Input; 2],
    bumper: [Input; 2],
    wheels: [Output; 2],
    receivers: [Option<Input>; 3],
    heard: [Receiver; 3],
    /// On the contacts: the station's test voltage, or its supply.
    contacts: [Option<Input>; 2],
    charging: Option<Input>,
    cleaning: Vec<(Output, f64)>,
    lights: Vec<(Output, f64)>,
    charger: Option<(Output, Output)>,
    console: Port,
    step_s: f64,
    track: f64,
    pulse_m: f64,
    reverse_until_ns: u64,
    last_pulses: [f64; 2],
    duty: [f64; 2],
    /// Wheel speed, smoothed, and its accumulated error.
    speed: [f64; 2],
    integral: [f64; 2],
}

impl Reference {
    /// The wanted speed: forward in m/s and turn rate in rad/s.
    fn navigate(&mut self, step: &Step) -> (f64, f64) {
        for (receiver, input) in self.heard.iter_mut().zip(self.receivers) {
            for change in input.into_iter().flat_map(|input| step.changes(input)) {
                receiver.edge(change.time_ns, change.value == 0.0);
            }
        }
        let now = step.time_ns();
        if self.bumper.iter().any(|bumper| step.is_on(*bumper)) {
            self.reverse_until_ns = now + 1500 * MS;
        }
        if now < self.reverse_until_ns {
            return (-0.08, 0.3);
        }
        let heard = |i: usize| {
            self.heard
                .iter()
                .filter(|r| r.heard[i].is_some_and(|at| now - at < 400 * MS))
                .count() as f64
        };
        let [left, right, far_left, far_right] = [heard(0), heard(1), heard(2), heard(3)];
        if left + right > 0.0 {
            // More of the left beam: the station's axis is to our right.
            (0.04, -0.15 * (left - right))
        } else if far_left + far_right > 0.0 {
            (0.06, if far_left > far_right { -0.6 } else { 0.6 })
        } else {
            (0.17, 0.4)
        }
    }

    /// Wheel duties for that speed: feed forward with a PI correction, since
    /// feed forward alone does not overcome the gear friction.
    fn drive(&mut self, step: &Step, step_s: f64, (linear, angular): (f64, f64)) {
        let pulses = self.pulses.map(|input| step.raw(input));
        for side in 0..2 {
            // Pulses only grow; the wheel turns the way it is driven.
            let moved =
                (pulses[side] - self.last_pulses[side]) * self.pulse_m * self.duty[side].signum();
            self.speed[side] += (moved / step_s - self.speed[side]) * 0.1;
            let sign = if side == 0 { -1.0 } else { 1.0 };
            let error = linear + sign * angular * self.track / 2.0 - self.speed[side];
            self.integral[side] = (self.integral[side] + error * step_s).clamp(-0.08, 0.08);
            let target = linear + sign * angular * self.track / 2.0;
            self.duty[side] =
                (target / 0.4 + 2.0 * error + 8.0 * self.integral[side]).clamp(-1.0, 1.0);
        }
        self.last_pulses = pulses;
    }
}

impl Firmware for Reference {
    fn start(robot: &Robot) -> Result<Self, Refusal> {
        let all = |list: &[(&str, f64)]| {
            list.iter()
                .filter_map(|&(name, value)| Some((robot.find_output(name)?, value)))
                .collect()
        };
        let receiver = |side: &str| robot.find_input(&format!("dock_ir.{side}.level"));
        Ok(Self {
            pulses: [
                robot.input("wheel.left.pulses")?,
                robot.input("wheel.right.pulses")?,
            ],
            bumper: [robot.input("bumper.left")?, robot.input("bumper.right")?],
            wheels: [
                robot.output("wheel.left.duty")?,
                robot.output("wheel.right.duty")?,
            ],
            receivers: [receiver("left"), receiver("top"), receiver("right")],
            heard: [Receiver::default(); 3],
            contacts: [
                robot.find_input("dock.pilot"),
                robot.find_input("dock.present"),
            ],
            charging: robot.find_input("charger.charging"),
            cleaning: all(&CLEANING),
            lights: all(&LIGHTS),
            charger: robot
                .find_output("charger.gate")
                .zip(robot.find_output("charger.current")),
            console: robot.port("console")?,
            step_s: robot.step_ns() as f64 / 1e9,
            track: robot.figure("wheel.track")?,
            pulse_m: std::f64::consts::TAU * robot.figure("wheel.radius")?
                / robot.figure("wheel.pulses_per_turn")?,
            reverse_until_ns: 0,
            last_pulses: [0.0; 2],
            duty: [0.0; 2],
            speed: [0.0; 2],
            integral: [0.0; 2],
        })
    }

    fn step(&mut self, step: &mut Step) -> Result<(), Refusal> {
        let docked = self
            .contacts
            .iter()
            .flatten()
            .any(|input| step.is_on(*input));
        let wanted = self.navigate(step);
        self.drive(step, self.step_s, wanted);
        if docked {
            self.duty = [0.0; 2];
            self.integral = [0.0; 2];
        }
        for (wheel, duty) in self.wheels.iter().zip(self.duty) {
            step.set(*wheel, duty);
        }
        for &(output, value) in &self.cleaning {
            step.set(output, if docked { 0.0 } else { value });
        }
        for &(output, value) in &self.lights {
            step.set(output, value);
        }
        if let Some((gate, current)) = self.charger {
            step.set(gate, f64::from(u8::from(docked)));
            step.set(current, if docked { CHARGE_A } else { 0.0 });
        }
        if step.time_ns() % (500 * MS) == 0 {
            let charging = self.charging.is_some_and(|input| step.is_on(input));
            let mut line = String::new();
            let _ = writeln!(line, "docked={docked} charging={charging}");
            step.send(self.console, line.as_bytes());
        }
        Ok(())
    }
}

firmware!(Reference, name: "reference", processors: "all");
