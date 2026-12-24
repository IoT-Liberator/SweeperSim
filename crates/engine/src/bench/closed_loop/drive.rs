// SPDX-License-Identifier: Apache-2.0
//! The bench's side of the loop: attach a scene, deliver due events, advance.

use super::*;
use crate::processor::{Processor, Value};

impl Bench {
    pub fn drive(&mut self, v: f32, w: f32) {
        if self.motion.is_none() {
            if self.power.is_none() { self.connect_power(); }
            s50_wiring::encoders::init(&mut self.chip, &self.pinout);
            s50_wiring::switches::restore(&mut self.chip, &self.pinout, &self.robot, &self.switches_and_keys);
            if self.physics.is_none() {
                self.physics = Some(physics::PhysicsHandle::with_robot(self.robot.clone(), self.standalone_bench));
            }
            self.motion = Some(Motion::new(
                self.trace_duty.then(DutyTrace::default),
                s50_wiring::motors::connect(&mut self.chip, &self.pinout, self.ticks, self.robot.clone()),
                Wall::for_robot(&self.robot),
            ));
        }
        self.motion.as_mut().unwrap().command = [v, w];
    }

    /// Attach a floor plan to the current chassis frame, also when the
    /// robot has already driven on the empty plane: the scene's `at` is
    /// where the robot stands now. Starts motion when there is none.
    /// `ground` is the geometry the scene names beside the grid.
    pub fn attach_scene(
        &mut self,
        (width, height, cell): (usize, usize, f64),
        grid: &str,
        at: [f64; 3],
        edge: Option<[f64; 4]>,
        ground: &crate::scene::geometry_files::GroundSpec,
    ) -> Result<(), String> {
        let pose = match &self.physics {
            Some(phy) => match phy.send(physics::Request::LidarFlushSnapshot(self.ticks)) {
                physics::Reply::Snapshot(snap) => snap.pose,
                _ => unreachable!(),
            },
            None => [0.0; 3],
        };
        let yaw = at[2] - pose[2];
        let (sin, cos) = yaw.sin_cos();
        let transform = [
            at[0] - cos * pose[0] + sin * pose[1],
            at[1] - sin * pose[0] - cos * pose[1],
            yaw,
        ];
        let scan = lidar::Lidar::new(width, height, cell, grid, transform, self.ticks, pose)?
            .with_sensor(self.robot.scanner());
        let scan = scan.with_ground_for(ground, &self.robot)?;
        // In a scene with a mesh the body needs room where the scene puts it,
        // as a native session's start does; nothing changes otherwise. A
        // refused scene leaves the bench as it was.
        let robot = &self.robot;
        if scan.dock.is_some() || scan.mesh_frame().is_some() || !scan.furnishings.is_empty() {
            let shell = robot.shell(pose);
            if !scan.can_place_for(shell, robot.radius, &robot.model) {
                return Err("scene start overlaps obstacle or boundary".into());
            }
        }
        if self.motion.is_none() {
            self.drive(0.0, 0.0);
        }
        let m = self.motion.as_mut().expect("started above");
        m.pending.retain(|e| !matches!(e.signal, physics::Signal::Dock { .. } | physics::Signal::DockIr { .. }));
        if let Some(board) = &mut self.power {
            board.sample(&mut self.chip, self.ticks, m.feedback.load_ma);
            board.place(&mut self.chip, scan.dock.as_ref());
            board.sample(&mut self.chip, self.ticks, m.feedback.load_ma);
            m.wall.update(&mut self.chip, &self.pinout, &self.points, Some(board));
        }
        m.inputs.edge = edge;
        let phy = self.physics.as_ref().expect("physics worker");
        phy.send(physics::Request::SetEdge(edge));
        phy.send(physics::Request::LoadLidar(Box::new(scan.clone())));
        // The new scene may change what the sensors see right now.
        match phy.send(physics::Request::ContactUpdate(self.ticks)) {
            physics::Reply::ContactUpdate(events) => m.queue(events),
            _ => unreachable!(),
        }
        self.lidar = Some(scan);
        Ok(())
    }

    /// After the board restarted. The robot goes on moving through the
    /// restart, on the same span grid; the changes queued for the old
    /// board are dropped, and since the new one's inputs start at rest,
    /// every input is reported again.
    pub fn restart_motion(&mut self) {
        let previous = self.motion.take();
        self.drive(0.0, 0.0);
        if let (Some(m), Some(old)) = (&mut self.motion, previous) {
            if let Some(board) = &mut self.power {
                m.wall.update(&mut self.chip, &self.pinout, &self.points, Some(board));
            }
            m.body = old.body;
            // A board-only reset removes power, while the rotors keep moving.
            m.feedback.rotor_speed = old.feedback.rotor_speed;
            m.wheels = old.wheels;
            m.pulses = old.pulses;
            m.next = old.next;
            m.started = old.started;
            m.inputs.edge = old.inputs.edge;
            m.received = old.received;
            m.reports = old.reports;
            m.trace = old.trace;
            if let Some(phy) = &self.physics {
                phy.send(physics::Request::Reset {
                    keep: true,
                    edge: m.inputs.edge,
                });
                if let physics::Reply::ContactUpdate(events) =
                    phy.send(physics::Request::ContactUpdate(self.ticks))
                {
                    m.queue(events);
                }
            }
        }
    }

    /// Apply the queued input changes due at the current tick.
    pub(super) fn deliver(&mut self, now: u64) {
        let Some(m) = &mut self.motion else { return };
        let (bumper, cliff) = (m.inputs.bumper(), m.inputs.cliff());
        while let Some(event) = m.pending.front().copied() {
            if event.tick > now {
                break;
            }
            // The bench reaches every queued tick as a batch deadline.
            debug_assert_eq!(event.tick, now, "input change applied late");
            m.pending.pop_front();
            match event.signal {
                physics::Signal::Encoder { wheel, high } => {
                    // A board that restarted holds its inputs low; the disc
                    // may already be past a rising edge.
                    #[cfg(test)]
                    if m.unplug_encoder[wheel] { continue; }
                    if m.levels[wheel] != high {
                        m.levels[wheel] = high;
                        m.pulses[wheel] += u64::from(high);
                        s50_wiring::encoders::set_level(&mut self.chip, &self.pinout, wheel, high);
                        self.events.push([now, 6 + wheel as u64, high.into(), 0]);
                    }
                }
                physics::Signal::Drop { side, lifted } => {
                    s50_wiring::switches::apply(&mut self.chip, &self.pinout, [self.switches_and_keys.wheel(side, lifted)]);
                    m.inputs.changes.push((now, format!("wheel {side} lifted {lifted}")));
                }
                physics::Signal::Cap { pressed } => {
                    s50_wiring::switches::apply(&mut self.chip, &self.pinout, [self.switches_and_keys.compression(pressed)]);
                    m.inputs.changes.push((now, format!("cap compressed {pressed}")));
                }
                physics::Signal::Bin { removed } => {
                    s50_wiring::switches::apply(&mut self.chip, &self.pinout, [self.switches_and_keys.bin(removed)]);
                    m.inputs.changes.push((now, format!("bin removed {removed}")));
                }
                physics::Signal::Bumper { side, closed } => {
                    m.inputs.set_bumper(side, closed);
                    s50_wiring::switches::set_bumper(&mut self.chip, &self.pinout, side, closed);
                }
                physics::Signal::Floor { sensor, missing } => {
                    m.inputs.set_cliff(sensor, missing);
                }
                physics::Signal::Wall { level } => m.wall.set(crate::s50_wiring::code(level)),
                physics::Signal::Dock { seated, masks } => {
                    if let Some(board) = &mut self.power {
                        board.charging.seated = seated;
                        board.charging.ir.receive(masks);
                        board.sample(&mut self.chip, now, m.feedback.load_ma);
                        m.wall.dirty = true;
                    }
                }
                physics::Signal::DockIr { masks } => {
                    if let Some(board) = &mut self.power { board.charging.ir.receive(masks); }
                }
            }
        }
        if m.wall.dirty { m.wall.update(&mut self.chip, &self.pinout, &self.points, self.power.as_ref()); }
        if let Some(board) = &mut self.power {
            // At a span boundary Step may still supply visibility for this tick.
            if m.next.is_some_and(|t| t > now) { board.drive_receivers(&mut self.chip, now); }
        }
        if m.inputs.bumper() != bumper {
            let mask = m.inputs.bumper();
            m.inputs
                .changes
                .push((now, format!("bumpers  {} {}", mask & 1, mask >> 1)));
        }
        if m.inputs.cliff() != cliff {
            s50_wiring::floor::update(&mut self.chip, &self.pinout, &mut m.floor, m.inputs.ground());
            let missing = m.inputs.cliff();
            m.inputs.changes.push((
                now,
                format!(
                    "ADC  LF RF LB RB  {} {} {} {}",
                    missing & 1,
                    (missing >> 1) & 1,
                    (missing >> 2) & 1,
                    missing >> 3
                ),
            ));
        }
    }

    pub fn advance_motion(&mut self, external: bool) {
        let now = self.ticks;
        if self.motion.is_none() {
            return;
        }
        self.deliver(now);
        let ready = self.ready.is_some();
        let Some(m) = &mut self.motion else { return };
        s50_wiring::floor::update(&mut self.chip, &self.pinout, &mut m.floor, m.inputs.ground());
        // The drive outputs have no write hook: look at them at every stop
        // of the bench, for the mean over the span.
        let sampled = s50_wiring::motors::read_drive(&self.chip, &self.pinout);
        m.mean.sample(now, sampled);
        s50_wiring::motors::tach(&mut self.chip, &self.pinout, &mut m.feedback, now);
        let start = *m.started.get_or_insert(now);
        if m.next.is_some_and(|t| t > now) {
            return;
        }
        // The deadlines keep every boundary on the grid of the first one.
        assert_eq!((now - start) % physics::SPAN, 0, "physics boundary off its grid");
        m.next = Some(now + physics::SPAN);
        // Integrate the elapsed load first. The next span consumes this
        // terminal voltage, never an observer's last velocity snapshot.
        if let Some(board) = &mut self.power {
            board.sample(&mut self.chip, now, m.feedback.load_ma);
            m.wall.dirty = true;
        }
        // Real firmware initialization and speed commands. No Linux process.
        let mut request = None;
        if !external && ready {
            let t = now - *m.controller.get_or_insert(now);
            match t {
                n if n == 50 * PER_MS => request = Some(m.message(0xb0, b"sys_md\0\0")),
                n if n == 100 * PER_MS => request = Some(m.message(0xb1, &[255; 4])),
                n if n == 700 * PER_MS => request = Some(m.message(0x82, &[])),
                n if n >= 1100 * PER_MS && n % (20 * PER_MS) == 0 => {
                    let [v, w] = m.command;
                    request = Some(speed_command::speed_command(m.seq(), v, w, self.robot.pitch));
                }
                n if n % (100 * PER_MS) == 75 * PER_MS => {
                    request = Some(m.message(0xd3, &[0; 4]));
                }
                _ => {}
            }
        }
        // The span that starts here is driven with the mean duty over the
        // span that ends here, which is the one known: the physics runs a
        // span ahead of the MCU. The first boundary has no span before it
        // and takes the duty it finds.
        let window = m.mean.boundary(now, sampled);
        let duty = window.mean.unwrap_or(sampled);
        if let Some(trace) = &mut m.trace {
            trace.first(now);
            trace.close(window.changes, duty);
        }
        let illuminated = self.chip.get(self.pinout.floor_emitter) == Value::Level(true);
        let phy = self.physics.as_ref().expect("physics worker");
        // Preserve a pulse that just ended at a grid boundary. With no
        // applied pulse, PA11 distinguishes open circuit from braking.
        let supply_v = self.robot.model.wheel_motor.map(|motor| {
            if duty == [0.; 2] && !s50_wiring::motors::bridge_enabled(&self.chip, &self.pinout) {
                0.
            } else {
                self.power.as_ref().map_or(motor.reference_v, |b| b.charging.battery.terminal_v)
            }
        });
        match phy.send(physics::Request::Step {
            supply_v,
            now,
            duty,
            illuminated,
        }) {
            physics::Reply::Step(stimuli) => {
                m.duty = duty;
                let pack_v = self.power.as_ref().map(|b| b.charging.battery.terminal_v);
                let load = motors::Load { winding_a: stimuli.winding_a, pack_v, brush_contact: stimuli.brush_contact };
                s50_wiring::motors::sample(&mut self.chip, &self.pinout, &mut m.feedback, duty, load);
                if let Some(board) = &mut self.power {
                    // New loads cause immediate sag, without integrating time twice.
                    board.sample(&mut self.chip, now, m.feedback.load_ma);
                }
                m.captured = stimuli.captured;
                m.live = stimuli.live.map(|mut row| {
                    // The electrical command at this tick. The time-weighted
                    // duty applied to the dynamics belongs to the last span.
                    row.duty = sampled;
                    row
                });
                m.queue(stimuli.events);
            }
            _ => unreachable!(),
        }
        if let Some(trace) = &mut m.trace {
            let physics::Reply::Pose(pose) = phy.send(physics::Request::Pose) else { unreachable!() };
            trace.pending = Some((now, duty, pose, supply_v));
        }
        // Changes stamped with this very tick apply now.
        self.deliver(now);
        if let Some(bytes) = request {
            self.enqueue(now, bytes);
        }
    }
}
