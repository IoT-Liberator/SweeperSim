// SPDX-License-Identifier: Apache-2.0
//! One request at a time: the tick, contact updates and the dispatcher.

use super::*;

impl Worker {
    /// Report at `now` every switch and floor sensor whose level, once the
    /// MCU has applied the events up to `now`, differs from what the
    /// sensors read at the end of the integrated time: after the scene
    /// changed or the board restarted.
    pub(super) fn contact_update(&mut self, now: u64) -> Vec<Event> {
        self.reading = self.read();
        self.touch = self.touch();
        let (want_switches, want_missing) = levels(&self.fit, &self.reading);
        let (_, switches, missing, _) = self.inputs_at(now + 1);
        let later = |matches: &dyn Fn(&Signal) -> bool| {
            self.span
                .as_ref()
                .is_some_and(|sp| sp.events.iter().any(|e| e.tick > now && matches(&e.signal)))
        };
        let mut events = Vec::new();
        for side in 0..2 {
            let (bit, want) = (1 << side, want_switches & (1 << side));
            if switches & bit != want {
                events.push(Event {
                    tick: now,
                    signal: Signal::Bumper { side, closed: want != 0 },
                });
            }
            if !later(&|s| matches!(s, Signal::Bumper { side: k, .. } if *k == side)) {
                self.switches = (self.switches & !bit) | want;
            }
        }
        if self.reassert_travel {
            let (start, before) = self.span.as_ref()
                .map_or((now, &self.reading), |sp| (sp.path.start, &sp.reading));
            travel_events(&self.fit, start, before, &self.reading, Some(now), &mut events);
            self.reassert_travel = false;
        }
        for sensor in 0..self.fit.floor.len() {
            let (bit, want) = (1 << sensor, want_missing & (1 << sensor));
            if missing & bit != want {
                events.push(Event {
                    tick: now,
                    signal: Signal::Floor { sensor, missing: want != 0 },
                });
            }
            if !later(&|s| matches!(s, Signal::Floor { sensor: k, .. } if *k == sensor)) {
                self.missing = (self.missing & !bit) | want;
            }
        }
        if let Some(w) = &self.fit.wall {
            let want = wall_level(&w.response, self.reading.wall);
            if self.wall_at(now + 1) != Some(want) {
                events.push(Event {
                    tick: now,
                    signal: Signal::Wall { level: want },
                });
            }
            if !later(&|s| matches!(s, Signal::Wall { .. })) {
                self.wall = Some(want);
            }
        }
        if let Some(signal) = self.dock_input(now, &self.path().at(now)) {
            events.push(Event { tick: now, signal });
            if let Some(span) = &self.span {
                self.dock_pulses(span.path, now, &mut events);
            }
        }
        events.sort_by_key(|e| e.tick);
        // Discard any queued optical samples from a replaced scene.
        if let Some(span) = &mut self.span {
            span.events.retain(|e| e.tick < now || !matches!(e.signal, Signal::Dock { .. } | Signal::DockIr { .. }));
            span.events.extend(&events);
            span.events.sort_by_key(|e| e.tick);
        }
        self.clock = self.clock.max(now);
        events
    }

    /// One control tick, as [`Request::Tick`] has it.
    pub(super) fn tick(
        &mut self, now: u64, duty: [f64; 2], illuminated: bool, brushes: [bool; 2], imu: bool,
    ) -> TickReply {
        // The boundary rule of `Step`: the first call starts the grid; after
        // that one falls where the current span ends, and `step` asserts it
        // is exactly there when the caller is at or past it.
        let boundary = self.span.as_ref().map_or(true, |s| now >= s.path.start + SPAN);
        let mut brush_contact = [0.; 2];
        let supply_v = self.supply_v;
        let (events, winding_a) = if boundary {
            self.illuminated = illuminated;
            self.brushes = brushes;
            if supply_v.is_some() {
                brush_contact = self.cleaning.as_ref().map_or([0.; 2], |c| self.brush_contact(c));
            }
            self.integrate(now, duty, supply_v)
        } else {
            (Vec::new(), None)
        };
        self.flush(now);
        let (scene_pose, rays) = match &mut self.lidar {
            Some(scan) => {
                let (pose, rays) = scan.take_delta();
                (Some(pose), rays)
            }
            None => (None, Vec::new()),
        };
        let imu = imu.then(|| {
            let (accel, gyro) = self.imu();
            (imu::bosch_raw(accel, gyro), accel, gyro)
        });
        let snap = self.view(false);
        // Native SIL consumes Tick at 1 ms with an IMU sample. At a 2.5 ms
        // boundary inside a control tick, wait for that tick's actual inputs.
        // This path has no GPIO/ADC pins and no wall field in Sensors.
        let mut captured = None;
        if let (Some(v), Some(((gyro, accel), _, _))) = (&mut self.viewer, imu) {
            if let (false, Some(mut row)) = (v.bench, v.boundary.take()) {
                row.ticks = now;
                row.pose = scene_pose.unwrap_or(snap.pose);
                row.flags |= latest_io::SIL | latest_io::IMU_VALID;
                row.duty = duty;
                row.rim = snap.wheels;
                row.pulses = snap.pulses;
                row.bumper = snap.bumper.into();
                row.cliff = snap.cliff.into();
                row.raw_gyro = gyro;
                row.raw_accel = accel;
                row.imu_hz = 1000;
                v.readouts.live.publish(row);
                captured = v.captured.take();
                if let Some(snapshot) = &mut captured { snapshot.live = row; }
            }
        }
        // Kept only for a session whose libraries asked for the board.
        if supply_v.is_some() {
            self.board_step.winding_a = winding_a.or(self.board_step.winding_a);
            self.board_step.brush_contact = brush_contact;
            self.board_step.events.extend_from_slice(&events);
        }
        #[cfg(not(test))]
        drop(events);
        let mut wheels = snap.wheels;
        for (speed, cut) in wheels.iter_mut().zip(self.faults.encoder_cut) {
            if cut {
                *speed = 0.0;
            }
        }
        TickReply {
            captured,
            #[cfg(test)]
            stimuli: Stimuli { events },
            imu,
            #[cfg(test)]
            pose: snap.pose,
            z: snap.z,
            roll: snap.roll,
            pitch: snap.pitch,
            scene_pose,
            wheels,
            pulses: snap.pulses,
            bumper: snap.bumper,
            cliff: snap.cliff,
            rays,
        }
    }

    /// Two floor halves form a 40 mm slot under the selected tyre.
    /// With both sides removed only the 140 mm central support remains,
    /// leaving the side cliff rays clear of the support. No sensor overrides.
    #[cfg(test)]
    pub(super) fn lift(&mut self, lifted: [bool; 2]) {
        let [x, y, yaw] = self.body().pose;
        let (sin, cos) = yaw.sin_cos();
        let floor = |offset: f64, half| dynamics::Block {
            center: [x - offset * sin, y + offset * cos, -0.5],
            half: [5., half, 0.5],
            yaw,
            friction: self.fit.floor_friction,
        };
        match lifted {
            [false, false] => self.dynamics.set_floor(None),
            [true, true] => self.dynamics.set_floor(Some(&[floor(0., 0.070)])),
            _ => {
                let centre = if lifted[0] { 0.1195 } else { -0.1195 };
                self.dynamics.set_floor(Some(&[
                    floor(centre - 2.52, 2.5),
                    floor(centre + 2.52, 2.5),
                ]));
            }
        }
    }

    pub(super) fn handle(&mut self, req: Request) -> Reply {
        match req {
            Request::Reseed(seed) => {
                self.seed_mix = seed.wrapping_mul(0x9e37_79b9_7f4a_7c15);
                self.noise = self.noise.reseeded(self.seed_mix);
                if let Some(scan) = &mut self.lidar {
                    scan.reseed(self.seed_mix);
                }
                Reply::Ok
            }
            Request::Fan(on) => {
                self.fan = on;
                Reply::Ok
            }
            Request::Disturb(d) => {
                self.disturb(d);
                Reply::Ok
            }
            Request::Record => {
                if let Some(v) = &mut self.viewer { v.recording = true; }
                Reply::Ok
            }
            #[cfg(test)]
            Request::NoTraction => {
                self.dynamics.set_floor(Some(&[dynamics::Block {
                    center: [0., 0., -0.5], half: [5., 5., 0.5],
                    yaw: 0., friction: 0.,
                }]));
                Reply::Ok
            }
            #[cfg(test)]
            Request::BlockWheel { side, blocked } => {
                self.dynamics.block_wheel(side, blocked);
                Reply::Ok
            }
            Request::Step { now, duty, illuminated, brushes, supply_v } => {
                self.illuminated = illuminated;
                self.brushes = brushes;
                let brush_contact = self.cleaning.as_ref()
                    .map_or([0.; 2], |c| self.brush_contact(c));
                let (events, winding_a) = self.integrate(now, duty, supply_v);
                Reply::Step(StepReply {
                    brush_contact,
                    captured: self.viewer.as_mut().and_then(|v| v.captured.take()),
                    events,
                    winding_a,
                    live: self.viewer.as_mut().and_then(|v| v.boundary.take()),
                })
            }
            Request::Pose => Reply::Pose(self.body().pose),
            Request::Imu => {
                let (accel, gyro) = self.imu();
                let raw = imu::bosch_raw(accel, gyro);
                Reply::Imu { raw, accel, gyro }
            }
            Request::Tick {
                now,
                duty,
                illuminated,
                brushes,
                imu,
            } => Reply::Tick(Box::new(self.tick(now, duty, illuminated, brushes, imu))),
            Request::TakeBoard => {
                let mut step = std::mem::take(&mut self.board_step);
                step.wheel_drop = self.touch.wheel_drop;
                step.wall = self.wall;
                Reply::Board(Box::new(step))
            }
            Request::Supply(volts) => {
                self.supply_v = volts;
                Reply::Ok
            }
            Request::LoadLidar(scan) => {
                let mut scan = *scan;
                scan.reseed(self.seed_mix);
                scan.place(self.path().at(self.clock).placement());
                if let Some(v) = &mut self.viewer {
                    v.sweep_start = 0;
                }
                self.lidar = Some(scan);
                self.build_scene();
                Reply::Ok
            }
            #[cfg(test)]
            Request::Lift(lifted) => {
                self.lift(lifted);
                Reply::Ok
            }
            #[cfg(test)]
            Request::PressCap(pressed) => {
                self.dynamics.press_cap(pressed);
                Reply::Ok
            }
            Request::SetEdge(e) => {
                self.edge = e;
                if self.lidar.is_some() {
                    self.build_static_scene();
                }
                Reply::Ok
            }
            #[cfg(test)]
            Request::LidarFlush(tick) => {
                self.flush(tick);
                Reply::Ok
            }
            Request::LidarFlushSnapshot(tick) => {
                self.flush(tick);
                Reply::Snapshot(self.snapshot())
            }
            Request::Observe(tick) => {
                self.flush(tick);
                let (pose, rays) = match &mut self.lidar {
                    Some(scan) => {
                        let (pose, rays) = scan.take_delta();
                        (Some(pose), rays)
                    }
                    None => (None, Vec::new()),
                };
                let body = self.path().at(tick);
                Reply::Observation {
                    pose,
                    z_roll_pitch: pose.map(|_| [body.z, body.roll, body.pitch]),
                    rays,
                }
            }
            Request::LidarClearDelta => {
                if let Some(scan) = &mut self.lidar {
                    scan.clear_delta();
                }
                Reply::Ok
            }
            Request::SetTable { at, table } => {
                self.set_table(at, table);
                Reply::Ok
            }
            Request::ContactUpdate(now) => Reply::ContactUpdate(self.contact_update(now)),
            #[cfg(test)]
            Request::Snapshot => Reply::Snapshot(self.snapshot()),
            Request::Reset { keep, edge } => {
                self.reset(keep, edge);
                Reply::Ok
            }
            Request::Shutdown => Reply::Ok,
        }
    }

    /// Drive the scanner's turntable as `table` says from tick `at` on.
    fn set_table(&mut self, at: u64, table: lidar::Table) {
        if self.lidar.is_some() {
            self.flush(at);
            if let Some(scan) = &mut self.lidar {
                scan.set_table(table);
                if table.rpm <= 0.0 {
                    if let Some(v) = &mut self.viewer {
                        v.sweep_start = scan.sample_count();
                    }
                }
            }
        }
    }

    /// See [`Request::Reset`].
    fn reset(&mut self, keep: bool, edge: Option<[f64; 4]>) {
        if keep {
            // The restarted board's inputs are at rest; the next
            // ContactUpdate or step reports the levels again.
            if let Some(span) = &mut self.span {
                span.events.clear();
                span.inputs = (0, 0);
                span.touch.wheel_drop = [false; 2];
                span.touch.lds_cap = self.fit.lds_cap.map(|_| false);
                span.wall = None;
            }
            self.reassert_travel = true;
            self.switches = 0;
            self.missing = 0;
            self.wall = None;
        } else {
            let lidar = self.lidar.take();
            let truth = self.truth.restarted();
            let mut viewer = self.viewer.take();
            if let Some(v) = &mut viewer {
                v.velocity = None;
                v.boundary = None;
                v.captured = None;
                v.sweep_start = lidar.as_ref().map_or(0, |scan| scan.sample_count());
            }
            let (seed_mix, noise) = (self.seed_mix, self.noise.reseeded(0));
            *self = Self::with_model(&self.model.clone());
            (self.seed_mix, self.noise) = (seed_mix, noise);
            self.viewer = viewer;
            self.lidar = lidar;
            self.truth = truth;
        }
        self.edge = edge;
        if keep {
            self.build_static_scene();
        } else {
            self.build_scene();
        }
    }
}
