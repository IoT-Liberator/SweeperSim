// SPDX-License-Identifier: Apache-2.0
//! The only code that knows the simulator: it turns what a processor is given
//! into the inputs of `sweep-core` and back, and carries the bytes of the two
//! halves over the port between them. One library serves both processors.
use std::fmt::Write as _;
use sweep_core::{map, Ap, Body, IrEdge, Mcu, McuInput, Pack, Ray};
use sweepersim_firmware::{firmware, Firmware, Input, Output, Port, Refusal, Robot, Step};

/// The S50's pack, as the simulator's model of it behaves: it disconnects near
/// 20 % charge, and 13.5 V under load is about 30 %.
const PACK: Pack = Pack { charge_a: 1.472, low_v: 13.5, charged_v: 16.0 };

/// The motion processor's sensors and drives.
struct Wiring {
    pulses: [Input; 2],
    accel: [Input; 3],
    gyro_z: Input,
    bumper: [Input; 2],
    cliff: Vec<Input>,
    keys: [Input; 3],
    cap: Input,
    dock: [Input; 2],
    charging: Input,
    bin: Input,
    hanging: [Input; 2],
    battery: Input,
    current: [Input; 2],
    receivers: [Input; 3],
    /// Wheels, brushes and fan, in the order of `McuOutput`.
    drives: [Output; 5],
    charger: [Output; 2],
    led: Output,
}

enum Half {
    Ap { ap: Box<Ap>, lidar: Lidar, scanner: Output, line: String },
    Mcu { mcu: Box<Mcu>, wiring: Box<Wiring> },
}

struct Sweep {
    half: Half,
    /// The port to the other half, and the console.
    peer: Port,
    console: Port,
    step_ns: u64,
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
        track: robot.figure("wheel.track")? as f32,
        pulse_m: (turn / robot.figure("wheel.pulses_per_turn")?) as f32,
        cliff,
        cliff_count,
    })
}

fn wiring(robot: &Robot) -> Result<Wiring, Refusal> {
    let input = |name: &str| robot.input(name);
    let output = |name: &str| robot.output(name);
    let cliff = robot.inputs().filter(|(name, _)| name.starts_with("cliff_") && name.ends_with(".drop"));
    Ok(Wiring {
        pulses: [input("wheel.left.pulses")?, input("wheel.right.pulses")?],
        accel: [input("imu.accel.x")?, input("imu.accel.y")?, input("imu.accel.z")?],
        gyro_z: input("imu.gyro.z")?,
        bumper: [input("bumper.left")?, input("bumper.right")?],
        cliff: cliff.map(|(_, input)| input).collect(),
        keys: [input("key.start")?, input("key.dock")?, input("key.spot")?],
        cap: input("cap.pressed")?,
        dock: [input("dock.present")?, input("dock.pilot")?],
        charging: input("charger.charging")?,
        bin: input("bin.removed")?,
        hanging: [input("wheel.left.hanging")?, input("wheel.right.hanging")?],
        battery: input("battery.voltage")?,
        current: [input("wheel.left.current")?, input("wheel.right.current")?],
        receivers: [input("dock_ir.left.level")?, input("dock_ir.top.level")?, input("dock_ir.right.level")?],
        drives: [
            output("wheel.left.duty")?,
            output("wheel.right.duty")?,
            output("main_brush.duty")?,
            output("side_brush.duty")?,
            output("fan.duty")?,
        ],
        charger: [output("charger.gate")?, output("charger.current")?],
        led: output("led.0")?,
    })
}

fn mcu_input(step: &Step, step_ns: u64, w: &Wiring) -> McuInput {
    let bits = |inputs: &[Input]| {
        inputs.iter().enumerate().fold(0, |bits, (i, input)| bits | (u32::from(step.is_on(*input)) << i))
    };
    let mut given = McuInput {
        t_us: step.time_ns() / 1000,
        dt: (step_ns as f64 * 1e-9) as f32,
        pulses: w.pulses.map(|input| step.raw(input) as u64),
        accel: w.accel.map(|input| step.read(input) as f32),
        gyro_z: step.read(w.gyro_z) as f32,
        bumper: bits(&w.bumper),
        cliff: bits(&w.cliff),
        keys: bits(&w.keys),
        cap_pressed: step.is_on(w.cap),
        dock_present: w.dock.iter().any(|input| step.is_on(*input)),
        charging: step.is_on(w.charging),
        bin_removed: step.is_on(w.bin),
        wheel_drop: w.hanging.map(|input| step.is_on(input)),
        battery_volts: step.read(w.battery) as f32,
        wheel_current: Some(w.current.map(|input| step.read(input) as f32)),
        ..McuInput::default()
    };
    let mut edges: Vec<IrEdge> = (0u8..)
        .zip(w.receivers)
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

impl Firmware for Sweep {
    fn start(robot: &Robot) -> Result<Self, Refusal> {
        // The other processor's port tells which half this one is.
        let (half, peer) = match robot.find_port("ap") {
            Some(peer) => {
                (Half::Mcu { mcu: Box::new(Mcu::new(body(robot)?, PACK)), wiring: Box::new(wiring(robot)?) }, peer)
            }
            None => {
                let ap = Ap::boxed(body(robot)?, PACK);
                let scanner = robot.output("lidar.duty")?;
                (
                    Half::Ap { ap, lidar: Lidar::of(robot)?, scanner, line: String::with_capacity(1 << 19) },
                    robot.port("mcu")?,
                )
            }
        };
        Ok(Self { half, peer, console: robot.port("console")?, step_ns: robot.step_ns() })
    }

    fn step(&mut self, step: &mut Step) -> Result<(), Refusal> {
        let t_us = step.time_ns() / 1000;
        let received = step.received(self.peer);
        let frame = match &mut self.half {
            Half::Ap { ap, lidar, scanner, line } => {
                ap.receive(t_us, received);
                let rays: Vec<Ray> = step.rays().iter().map(|ray| lidar.ray(ray)).collect();
                let o = ap.step(t_us, &rays);
                step.set(*scanner, o.scanner.into());
                report(ap, line, t_us / 1000);
                step.send(self.console, line.as_bytes());
                o.tx
            }
            Half::Mcu { mcu, wiring } => {
                mcu.receive(t_us, received);
                let o = mcu.step(&mcu_input(step, self.step_ns, wiring));
                let drives = [o.duty[0], o.duty[1], o.main_brush, o.side_brush, o.fan];
                for (output, value) in wiring.drives.into_iter().zip(drives) {
                    step.set(output, value.into());
                }
                for (output, value) in wiring.charger.into_iter().zip([f32::from(o.charge_a > 0.0), o.charge_a]) {
                    step.set(output, value.into());
                }
                step.set(wiring.led, o.led.into());
                o.tx
            }
        };
        if let Some(frame) = frame {
            // A full port drops the message; the next one carries the same state.
            if step.room(self.peer) >= frame.bytes().len() {
                step.send(self.peer, frame.bytes());
            }
        }
        Ok(())
    }
}

firmware!(Sweep, name: "sweep", boards: "s50_mainboard", processors: "ap mcu");
