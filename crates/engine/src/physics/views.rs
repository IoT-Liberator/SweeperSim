// SPDX-License-Identifier: Apache-2.0
//! What a step shows to observers: truth, snapshot and view rows.

use super::*;

impl Worker {
    /// Publish the robot and the turntable at `now`, the start of the span
    /// about to be integrated, for a viewer in another thread.
    pub(super) fn publish_truth(
        &mut self,
        now: u64,
        body: &Body,
        state: &dynamics::State,
        roller: Option<f64>,
    ) {
        if self.truth.is_idle() {
            return;
        }
        let frame = self.truth_frame(now, body);
        let published = self.truth.publish(&frame);

        // Independent of the latest-only slot: the desktop's standalone
        // bench may start while Linux or the example firmware is running.
        // The viewer is out of the worker while its rows are read from it.
        let Some(mut viewer) = self.viewer.take() else {
            return;
        };
        let (run, epoch) = self.truth.identity();
        // Latest-only surface snapshots at 50 Hz of virtual time.
        if viewer.sequence % 8 == 0 {
            let skins = self
                .lidar
                .as_ref()
                .map_or(&[][..], |scan| scan.skins.as_slice());
            viewer.readouts.skin.publish(run, epoch, skins);
        }
        viewer.sequence += 1;
        let before = viewer.velocity.replace(state.velocity);
        let row = self.history_row((now, body, state, roller), &frame, before, &viewer);
        viewer.readouts.history.publish(row);
        let live = self.live_row(body, state.velocity, &frame, &row, viewer.sweep_start);
        viewer.boundary = Some(live);
        if !viewer.bench && viewer.recording && record_step(row.sequence) {
            viewer.captured = Some(Box::new(Captured {
                physics: row,
                truth: published,
                live,
            }));
        }
        self.viewer = Some(viewer);
    }

    /// The true pose and the turntable, in the scene's frame where there is one.
    fn truth_frame(&self, now: u64, body: &Body) -> true_pose::Frame {
        match &self.lidar {
            Some(scan) => {
                let pose = scan.to_scene(body.pose);
                let at = scan.to_scene(body.scanner);
                true_pose::Frame {
                    ticks: now,
                    pose,
                    z: body.z,
                    roll: body.roll,
                    pitch: body.pitch,
                    floor_z: scan.floor_z(),
                    scanner: scan.head().map(|h| true_pose::Scanner {
                        at: [at[0], at[1]],
                        head: h.angle,
                        rpm: h.rpm,
                        spinning: h.spinning,
                        bin: h.bin,
                        bins: h.bins as u32,
                        z: scan.floor_z() + body.scanner_z,
                    }),
                }
            }
            None => true_pose::Frame {
                ticks: now,
                pose: body.pose,
                z: body.z,
                roll: body.roll,
                pitch: body.pitch,
                floor_z: 0.0,
                scanner: None,
            },
        }
    }

    /// The step as the views keep it; `before` is the last step's velocity.
    fn history_row(
        &self,
        (now, body, s, roller): (u64, &Body, &dynamics::State, Option<f64>),
        frame: &true_pose::Frame,
        before: Option<[f64; 3]>,
        viewer: &Viewer,
    ) -> history::PhysicsV1 {
        let turn = body.rotation();
        let mut force = match before {
            Some(before) => std::array::from_fn(|i| (s.velocity[i] - before[i]) / dynamics::DT),
            None => [0.0; 3],
        };
        force[2] += imu::GRAVITY;
        let (run, epoch) = self.truth.identity();
        history::PhysicsV1 {
            abi: 1,
            size: history::SIZE,
            run,
            epoch,
            sequence: viewer.sequence,
            ticks: now,
            roll: body.roll,
            pitch: body.pitch,
            accel: unapply(&turn, force),
            yaw_rate: unapply(&turn, s.angular_velocity)[2],
            suspension: s.suspension,
            compression: std::array::from_fn(|i| s.suspension[i] - self.fit.spring_reference[i]),
            angle: s.wheels.map(|w| w.angle),
            speed: s.wheels.map(|w| w.speed),
            rim: std::array::from_fn(|i| s.wheels[i].speed * self.fit.wheel[i]),
            load: s.wheels.map(|w| w.load),
            swivel: s.swivel,
            roller: roller.unwrap_or_default(),
            bumper: s.bumper,
            cap: s.lds_cap.unwrap_or_default(),
            head: frame.scanner.map_or(0.0, |h| h.head),
            rpm: frame.scanner.map_or(0.0, |h| h.rpm),
            flags: u32::from(frame.scanner.is_some()) * true_pose::FLAG_HEAD
                | u32::from(frame.scanner.is_some_and(|h| h.spinning)) * true_pose::FLAG_SPINNING
                | u32::from(s.wheels[0].slipping) * history::SLIP_LEFT
                | u32::from(s.wheels[1].slipping) * history::SLIP_RIGHT
                | u32::from(s.lds_cap.is_some()) * history::CAP
                | u32::from(roller.is_some()) * history::ROLLER
                | u32::from(viewer.bench) * history::BENCH
                | u32::from(self.brushes[0]) * history::MAIN_BRUSH
                | u32::from(self.brushes[1]) * history::SIDE_BRUSH,
            model: self.fit.model,
        }
    }

    /// A viewer's half of the live row; the board fills in its pins.
    fn live_row(
        &self,
        body: &Body,
        velocity: [f64; 3],
        frame: &true_pose::Frame,
        row: &history::PhysicsV1,
        sweep_start: u64,
    ) -> latest_io::RobotLiveV1 {
        latest_io::RobotLiveV1 {
            abi: 1,
            size: latest_io::SIZE,
            run: row.run,
            epoch: row.epoch,
            sequence: row.sequence,
            ticks: row.ticks,
            velocity: [unapply(&body.rotation(), velocity)[0], row.yaw_rate],
            rim: row.rim,
            travel_mm: (-row.bumper).max(0.0) * 1000.0,
            pose: frame.pose,
            rpm: row.rpm,
            // Sequential bins wrap once per turn, so the latest sweep
            // fills one bearing per sample until all have been seen.
            rays: match (&self.lidar, frame.scanner) {
                (Some(scan), Some(head)) if head.spinning => scan
                    .sample_count()
                    .saturating_sub(sweep_start)
                    .min(u64::from(head.bins)),
                _ => 0,
            },
            flags: (row.flags & (true_pose::FLAG_HEAD | true_pose::FLAG_SPINNING))
                | (((1 << self.fit.floor.len().min(4)) - 1) * latest_io::FIRST_CLIFF),
            ..Default::default()
        }
    }

    pub(super) fn snapshot(&self) -> Snapshot {
        self.view(true)
    }

    /// The state at the latest instant named; `describe` copies the rays too,
    /// which is most of the cost.
    pub(super) fn view(&self, describe: bool) -> Snapshot {
        let tick = self.clock;
        let body = self.path().at(tick);
        let (pulses, bumper, cliff, _) = self.inputs_at(tick);
        #[cfg(test)]
        let touch = self.inputs_at(tick).3;
        Snapshot {
            pose: body.pose,
            z: body.z,
            roll: body.roll,
            pitch: body.pitch,
            wheels: self.span.as_ref().map_or([0.0; 2], |sp| sp.wheels),
            pulses,
            #[cfg(test)]
            contact: touch.contact,
            bumper,
            cliff,
            #[cfg(test)]
            compression: self.compression_at(tick),
            #[cfg(test)]
            wheel_drop: touch.wheel_drop,
            #[cfg(test)]
            lds_cap: touch.lds_cap,
            #[cfg(test)]
            pending: self
                .span
                .as_ref()
                .map(|sp| {
                    sp.events
                        .iter()
                        .filter(|e| e.tick >= tick)
                        .copied()
                        .collect()
                })
                .unwrap_or_default(),
            rays: self
                .lidar
                .as_ref()
                .filter(|_| describe)
                .map(|scan| scan.delta().to_vec())
                .unwrap_or_default(),
            preview: self
                .lidar
                .as_ref()
                .filter(|_| describe)
                .map(|scan| scan.preview_rays())
                .unwrap_or_default(),
            scene_pose: self
                .lidar
                .as_ref()
                .map_or(body.pose, |scan| scan.to_scene(body.pose)),
            scanner_hz: self.lidar.as_ref().map(|scan| scan.hz()),
        }
    }

    /// Shell displacement at `tick`, seen by the switches on the side of the
    /// contact, mm.
    #[cfg(test)]
    fn compression_at(&self, tick: u64) -> [f64; 2] {
        let b1 = self.reading.bumper;
        let b0 = self.span.as_ref().map_or(b1, |sp| sp.reading.bumper);
        let f = self.span.as_ref().map_or(1.0, |sp| {
            (tick.saturating_sub(sp.path.start) as f64 / SPAN as f64).min(1.0)
        });
        let shell = (b0 + f * (b1 - b0)).max(0.0) * 1000.0;
        match self.reading.side {
            Some(y) => [
                if y >= -CENTRE_BAND { shell } else { 0.0 },
                if y <= CENTRE_BAND { shell } else { 0.0 },
            ],
            None => [0.0; 2],
        }
    }
}
