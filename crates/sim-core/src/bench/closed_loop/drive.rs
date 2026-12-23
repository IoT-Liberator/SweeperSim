// SPDX-License-Identifier: Apache-2.0
//! The bench's side of the loop: attach a scene, deliver due events, advance.

use super::*;

impl Bench {
    pub fn drive(&mut self, v: f32, w: f32) {
        if self.motion.is_none() {
            if self.power.is_none() { self.connect_power(); }
            encoder::init(&self.mcu);
            self.button.restore(&self.mcu);
            if self.physics.is_none() {
                self.physics = Some(match &self.robot.0 {
                    Some(robot) => physics::PhysicsHandle::with_robot(robot.clone(), self.standalone_bench),
                    None => physics::PhysicsHandle::with_source(self.standalone_bench),
                });
            }
            self.motion = Some(Motion {
                trace: self.trace_duty.then(DutyTrace::default),
                feedback: motor_readback::Feedback::for_robot(&self.mcu, self.ticks, self.robot.clone()),
                wall: Wall::for_robot(&self.robot),
                ..Motion::default()
            });
        }
        self.motion.as_mut().unwrap().command = [v, w];
    }

    /// Attach a V6 floor plan to the current chassis frame, also when the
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
        let scan = match &self.robot.0 {
            Some(robot) => scan.with_ground_for(ground, robot)?,
            None => scan.with_ground(ground)?,
        };
        // In a scene with a mesh the body needs room where the scene puts it,
        // as a native session's start does; nothing changes otherwise. A
        // refused scene leaves the bench as it was.
        let robot = &self.robot;
        if scan.dock.is_some() || scan.mesh_frame().is_some() || !scan.furnishings.is_empty() {
            let shell = robot.shell(pose);
            let clear = match &robot.0 {
                Some(profile) => scan.can_place_for(shell, profile.radius, &profile.model),
                None => scan.can_place(shell, robot.radius),
            };
            if !clear {
                return Err("scene start overlaps obstacle or boundary".into());
            }
        }
        if self.motion.is_none() {
            self.drive(0.0, 0.0);
        }
        let m = self.motion.as_mut().expect("started above");
        m.pending.retain(|e| !matches!(e.signal, physics::Signal::Dock { .. } | physics::Signal::DockIr { .. }));
        if let Some(board) = &mut self.power {
            board.sample(&self.mcu, self.ticks, m.feedback.load_ma);
            board.place(&self.mcu, scan.dock.as_ref());
            board.sample(&self.mcu, self.ticks, m.feedback.load_ma);
            m.wall.update(&self.mcu, Some(board));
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
                m.wall.update(&self.mcu, Some(board));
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
                        encoder::set_level(&self.mcu, wheel, high);
                        self.events.push([now, 6 + wheel as u64, high.into(), 0]);
                    }
                }
                physics::Signal::Drop { side, lifted } => {
                    self.button.wheel(&self.mcu, side, lifted);
                    m.inputs.changes.push((now, format!("wheel {side} lifted {lifted}")));
                }
                physics::Signal::Cap { pressed } => {
                    self.button.compression(&self.mcu, pressed);
                    m.inputs.changes.push((now, format!("cap compressed {pressed}")));
                }
                physics::Signal::Bin { removed } => {
                    self.button.bin(&self.mcu, removed);
                    m.inputs.changes.push((now, format!("bin removed {removed}")));
                }
                physics::Signal::Bumper { side, closed } => {
                    m.inputs.set_bumper(side, closed);
                    self.mcu.gpio_set_input(3, [8, 10][side], closed);
                }
                physics::Signal::Floor { sensor, missing } => {
                    m.inputs.set_cliff(sensor, missing);
                }
                physics::Signal::Wall { code } => m.wall.set(code),
                physics::Signal::Dock { seated, masks } => {
                    if let Some(board) = &mut self.power {
                        board.seated = seated;
                        board.ir.receive(masks);
                        board.sample(&self.mcu, now, m.feedback.load_ma);
                        m.wall.dirty = true;
                    }
                }
                physics::Signal::DockIr { masks } => {
                    if let Some(board) = &mut self.power { board.ir.receive(masks); }
                }
            }
        }
        if m.wall.dirty { m.wall.update(&self.mcu, self.power.as_ref()); }
        if let Some(board) = &mut self.power {
            // At a span boundary Step may still supply visibility for this tick.
            if m.next.is_some_and(|t| t > now) { board.ir.drive(&self.mcu, now); }
        }
        if m.inputs.bumper() != bumper {
            let mask = m.inputs.bumper();
            m.inputs
                .changes
                .push((now, format!("PD8/10  {} {}", mask & 1, mask >> 1)));
        }
        if m.inputs.cliff() != cliff {
            m.floor.update(&self.mcu, m.inputs.ground());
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
        m.floor.update(&self.mcu, m.inputs.ground());
        // The drive outputs have no write hook: look at them at every stop
        // of the bench, for the mean over the span.
        let sampled = motor_readback::read_drive(&self.mcu);
        m.mean.sample(now, sampled);
        m.feedback.tach(&self.mcu, now);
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
            board.sample(&self.mcu, now, m.feedback.load_ma);
            m.wall.dirty = true;
        }
        // Real firmware initialization and speed commands. No Linux process.
        let mut request = None;
        if !external && ready {
            let t = now - *m.controller.get_or_insert(now);
            match t {
                n if n == 50 * MS => request = Some(m.message(0xb0, b"sys_md\0\0")),
                n if n == 100 * MS => request = Some(m.message(0xb1, &[255; 4])),
                n if n == 700 * MS => request = Some(m.message(0x82, &[])),
                n if n >= 1100 * MS && n % (20 * MS) == 0 => {
                    let [v, w] = m.command;
                    request = Some(motor_readback::command(m.seq(), v, w, self.robot.pitch));
                }
                n if n % (100 * MS) == 75 * MS => {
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
        let illuminated = self.mcu.periph_peek(0x4001_140c).unwrap_or_default() & (1 << 15) != 0;
        let phy = self.physics.as_ref().expect("physics worker");
        // Preserve a pulse that just ended at a grid boundary. With no
        // applied pulse, PA11 distinguishes open circuit from braking.
        let supply_v = self.robot.model.wheel_motor.map(|motor| {
            if duty == [0.; 2] && !motor_readback::bridge_enabled(&self.mcu) {
                0.
            } else {
                self.power.as_ref().map_or(motor.reference_v, |b| b.battery.terminal_v)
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
                let pack_v = self.power.as_ref().map(|b| b.battery.terminal_v);
                m.feedback.sample_loaded(&self.mcu, duty, stimuli.winding_a, pack_v, stimuli.brush_contact);
                if let Some(board) = &mut self.power {
                    // New loads cause immediate sag, without integrating time twice.
                    board.sample(&self.mcu, now, m.feedback.load_ma);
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
