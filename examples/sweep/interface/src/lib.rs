// SPDX-License-Identifier: Apache-2.0
//! The only code that knows the simulator: the two halves of `sweep-core` on
//! the firmware interface. [`Motor`] turns what the robot lists into the motion
//! half's inputs and back, [`Navigator`] does the same for the lidar half. Each
//! answers with the bytes for the other; carrying them is for the firmware in
//! `targets/`. A name the robot does not list is read as 0 and not driven, if
//! the core can do without it.
use std::fmt::Write as _;
use sweep_core::{map, proto::Frame, Ap, Body, IrEdge, Mcu, McuInput, Pack, Ray, Wheel};
use sweepersim_firmware::{Input, Output, Port, Refusal, Robot, Step};

/// The motion half's sensors and drives.
struct Wiring {
    pulses: [Input; 2],
    accel: [Input; 3],
    gyro_z: Input,
    bumper: [Input; 2],
    cliff: Vec<Input>,
    keys: [Option<Input>; 3],
    cap: Option<Input>,
    dock: [Option<Input>; 2],
    charging: Option<Input>,
    bin: Option<Input>,
    hanging: [Input; 2],
    battery: Option<Input>,
    current: [Option<Input>; 2],
    receivers: [Option<Input>; 3],
    /// Wheels, brushes and fan, in the order of `McuOutput`.
    drives: [Output; 5],
    charger: [Option<Output>; 2],
    led: Option<Output>,
}

/// The motion half: everything but the lidar.
pub struct Motor {
    mcu: Box<Mcu>,
    wiring: Box<Wiring>,
    step_ns: u64,
}

/// The navigating half: the lidar, where to go, and what is reported.
pub struct Navigator {
    ap: Box<Ap>,
    lidar: Lidar,
    scanner: Output,
    console: Port,
    line: String,
}

/// Where the scanner's lens is when it measures, from the figures of the lidar
/// by the formula in `sweepersim_firmware.h`.
#[derive(Clone, Copy)]
struct Lidar {
    turret: (f64, f64),
    offset: f64,
    angle: f64,
}

impl Lidar {
    fn of(robot: &Robot) -> Result<Self, Refusal> {
        Ok(Self {
            turret: (robot.figure("lidar.x")?, robot.figure("lidar.y")?),
            offset: robot.figure("lidar.lens_offset")?,
            angle: robot.figure("lidar.lens_angle")?,
        })
    }

    fn ray(&self, ray: &sweepersim_firmware::Ray) -> Ray {
        let around = ray.angle + self.angle;
        let lens = (self.turret.0 - self.offset * around.cos(), self.turret.1 - self.offset * around.sin());
        Ray { metres: ray.metres as f32, angle: ray.angle as f32, lens: (lens.0 as f32, lens.1 as f32) }
    }
}

fn body(robot: &Robot) -> Result<Body, Refusal> {
    let mut cliff = [(0.0, 0.0); 8];
    let mut cliff_count = 0;
    // The places of the floor sensors, in the order of their bits.
    for (name, x) in robot.figures() {
        let Some(sensor) = name.strip_prefix("cliff_").and_then(|rest| rest.strip_suffix(".x")) else { continue };
        if cliff_count < cliff.len() {
            cliff[cliff_count] = (x as f32, robot.figure(&format!("cliff_{sensor}.y"))? as f32);
            cliff_count += 1;
        }
    }
    let turn = std::f64::consts::TAU * robot.figure("wheel.radius")?;
    Ok(Body {
        radius: robot.figure("body.radius")? as f32,
        x: robot.figure("body.x")? as f32,
        track: robot.figure("wheel.track")? as f32,
        pulse_m: (turn / robot.figure("wheel.pulses_per_turn")?) as f32,
        cliff,
        cliff_count,
    })
}

fn wiring(robot: &Robot) -> Result<Wiring, Refusal> {
    let input = |name: &str| robot.input(name);
    let output = |name: &str| robot.output(name);
    let find = |name: &str| robot.find_input(name);
    let cliff = robot.inputs().filter(|(name, _)| name.starts_with("cliff_") && name.ends_with(".drop"));
    Ok(Wiring {
        pulses: [input("wheel.left.pulses")?, input("wheel.right.pulses")?],
        accel: [input("imu.accel.x")?, input("imu.accel.y")?, input("imu.accel.z")?],
        gyro_z: input("imu.gyro.z")?,
        bumper: [input("bumper.left")?, input("bumper.right")?],
        cliff: cliff.map(|(_, input)| input).collect(),
        keys: [find("key.start"), find("key.dock"), find("key.spot")],
        cap: find("cap.pressed"),
        dock: [find("dock.present"), find("dock.pilot")],
        charging: find("charger.charging"),
        bin: find("bin.removed"),
        hanging: [input("wheel.left.hanging")?, input("wheel.right.hanging")?],
        battery: find("battery.voltage"),
        current: [find("wheel.left.current"), find("wheel.right.current")],
        receivers: [find("dock_ir.left.level"), find("dock_ir.top.level"), find("dock_ir.right.level")],
        drives: [
            output("wheel.left.duty")?,
            output("wheel.right.duty")?,
            output("main_brush.duty")?,
            output("side_brush.duty")?,
            output("fan.duty")?,
        ],
        charger: [robot.find_output("charger.gate"), robot.find_output("charger.current")],
        led: robot.find_output("led.0"),
    })
}

fn mcu_input(step: &Step, step_ns: u64, w: &Wiring) -> McuInput {
    let on = |input: Option<Input>| input.is_some_and(|input| step.is_on(input));
    let bits = |inputs: &mut dyn Iterator<Item = bool>| {
        inputs.enumerate().fold(0, |bits, (i, on)| bits | (u32::from(on) << i))
    };
    let mut given = McuInput {
        t_us: step.time_ns() / 1000,
        dt: (step_ns as f64 * 1e-9) as f32,
        pulses: w.pulses.map(|input| step.raw(input) as u64),
        accel: w.accel.map(|input| step.read(input) as f32),
        gyro_z: step.read(w.gyro_z) as f32,
        bumper: bits(&mut w.bumper.iter().map(|input| step.is_on(*input))),
        cliff: bits(&mut w.cliff.iter().map(|input| step.is_on(*input))),
        keys: bits(&mut w.keys.into_iter().map(on)),
        cap_pressed: on(w.cap),
        dock_present: w.dock.into_iter().any(on),
        charging: on(w.charging),
        bin_removed: on(w.bin),
        wheel_drop: w.hanging.map(|input| step.is_on(input)),
        battery_volts: w.battery.map_or(0.0, |input| step.read(input) as f32),
        wheel_current: match w.current {
            [Some(left), Some(right)] => Some([left, right].map(|input| step.read(input) as f32)),
            _ => None,
        },
        ..McuInput::default()
    };
    let mut edges: Vec<IrEdge> = (0u8..)
        .zip(w.receivers)
        .filter_map(|(receiver, input)| Some((receiver, input?)))
        .flat_map(|(receiver, input)| {
            step.changes(input).map(move |change| IrEdge {
                t_us: change.time_ns / 1000,
                receiver,
                level: change.value as u8,
            })
        })
        .collect();
    edges.sort_by_key(|edge| edge.t_us);
    // The newest, if a step ever holds more than the core takes.
    let newest = &edges[edges.len().saturating_sub(given.ir.len())..];
    given.ir[..newest.len()].copy_from_slice(newest);
    given.ir_count = newest.len();
    given
}

/// `@pose`, `@phase` and `@map` lines for the evaluation, and the events.
fn report(ap: &mut Ap, out: &mut String, ms: u64) {
    out.clear();
    while let Some(sweep_core::nav::Event { what, value, phase }) = ap.poll_event() {
        let p = ap.report_pose();
        if phase {
            let _ = writeln!(out, "@phase {what}");
        } else if what != "select" {
            let at = ms as f32 / 1000.0;
            let _ = writeln!(out, "ev t={at:.1} {what} {value:.3} at {:.2},{:.2} volts={:.2}", p.x, p.y, ap.volts);
        }
    }
    if ap.state == sweep_core::nav::State::Idle {
        return;
    }
    if ms % 500 == 0 {
        let p = ap.report_pose();
        let _ = writeln!(out, "@pose {:.3} {:.3} {:.4}", p.x, p.y, p.th);
    }
    if ms % 20_000 == 0 || (ap.state == sweep_core::nav::State::Docked && ms % 5000 == 0) {
        map_line(ap, out);
    }
}

/// The grid resampled into the reporting frame.
fn map_line(ap: &Ap, line: &mut String) {
    let m = &ap.map;
    let (i0, j0, i1, j1) = m.bounds();
    let (mut x0, mut y0, mut x1, mut y1) = (f32::MAX, f32::MAX, f32::MIN, f32::MIN);
    for (i, j) in [(i0, j0), (i1, j0), (i0, j1), (i1, j1)] {
        let c = map::centre(map::idx(i, j));
        let (x, y) = ap.start.inverse(c.0, c.1);
        (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
    }
    let r = map::RES;
    let (w, h) = (((x1 - x0) / r) as usize + 1, ((y1 - y0) / r) as usize + 1);
    let _ = write!(line, "@map {w} {h} {r} {x0:.3} {y0:.3} ");
    for j in 0..h {
        for i in 0..w {
            let (x, y) = ap.start.apply(x0 + (i as f32 + 0.5) * r, y0 + (j as f32 + 0.5) * r);
            let c = map::cell_at(x, y);
            line.push(if m.occupied(c) {
                '#'
            } else if m.lo[c] < -3 {
                '.'
            } else {
                '?'
            });
        }
    }
    line.push('\n');
}

impl Motor {
    pub fn new(robot: &Robot, wheel: Wheel, pack: Pack) -> Result<Self, Refusal> {
        let mcu = Box::new(Mcu::new(body(robot)?, wheel, pack));
        Ok(Self { mcu, wiring: Box::new(wiring(robot)?), step_ns: robot.step_ns() })
    }

    /// For a robot whose station sends other codes than the core's own: inner
    /// left, inner right, outer left and outer right beam.
    pub fn station_codes(&mut self, codes: [u8; 4]) {
        self.mcu.station_codes(codes);
    }

    /// Takes the bytes of the navigating half, steps, and returns those for it.
    pub fn step(&mut self, step: &mut Step, received: &[u8]) -> Option<Frame> {
        self.mcu.receive(step.time_ns() / 1000, received);
        let w = &self.wiring;
        let o = self.mcu.step(&mcu_input(step, self.step_ns, w));
        let drives = [o.duty[0], o.duty[1], o.main_brush, o.side_brush, o.fan];
        for (output, value) in w.drives.into_iter().zip(drives) {
            step.set(output, value.into());
        }
        let charger = [f32::from(o.charge_a > 0.0), o.charge_a];
        for (output, value) in w.charger.into_iter().zip(charger).chain([(w.led, o.led)]) {
            if let Some(output) = output {
                step.set(output, value.into());
            }
        }
        o.tx
    }
}

impl Navigator {
    /// For a robot that stands backed onto its station. `narrowest_m` is the
    /// station's: how far in front of the seat the strip that both inner beams
    /// light is about as wide as the front receivers are apart.
    pub fn leave_forward(&mut self, narrowest_m: f32) {
        self.ap.leaves_forward = Some(narrowest_m);
    }

    pub fn new(robot: &Robot, pack: Pack) -> Result<Self, Refusal> {
        Ok(Self {
            ap: Ap::boxed(body(robot)?, pack),
            lidar: Lidar::of(robot)?,
            scanner: robot.output("lidar.duty")?,
            console: robot.port("console")?,
            line: String::with_capacity(1 << 19),
        })
    }

    /// Takes the bytes of the motion half, steps, and returns those for it.
    pub fn step(&mut self, step: &mut Step, received: &[u8]) -> Option<Frame> {
        let t_us = step.time_ns() / 1000;
        self.ap.receive(t_us, received);
        let rays: Vec<Ray> = step.rays().iter().map(|ray| self.lidar.ray(ray)).collect();
        let o = self.ap.step(t_us, &rays);
        step.set(self.scanner, o.scanner.into());
        report(&mut self.ap, &mut self.line, t_us / 1000);
        step.send(self.console, self.line.as_bytes());
        o.tx
    }
}
