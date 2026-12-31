// SPDX-License-Identifier: Apache-2.0
//! The worker: one robot, its scene and one span of integration.

use super::*;

/// The current span: its motion and what it produced.
pub(super) struct Span {
    pub(super) path: Path,
    pub(super) duty: [f64; 2],
    /// Rim speeds during the span, m/s.
    pub(super) wheels: [f64; 2],
    /// The IMU point's velocity and the body's angular velocity during the
    /// span, world frame.
    pub(super) velocity: [f64; 3],
    pub(super) spin: [f64; 3],
    pub(super) events: Vec<Event>,
    /// Sensor readings and contacts at the start, rising edges and input
    /// levels before the span.
    pub(super) reading: Reading,
    pub(super) touch: Touch,
    pub(super) pulses: [u64; 2],
    pub(super) inputs: (u8, u8),
    /// The wall-follow code the MCU had before the span.
    pub(super) wall: Option<f64>,
}

/// The body moved through a span whose changes are not yet worked out,
/// with what that needs of the moment before.
pub(super) struct Moved {
    duty: [f64; 2],
    supply_v: Option<f64>,
    from: Body,
    state: dynamics::State,
    roller: Option<f64>,
    pub(super) brush_contact: [f64; 2],
    winding_a: Option<[f64; 2]>,
}

// ── worker state (lives on the physics thread) ─────────────────────

/// Kept private to this worker until the controller supplies matching inputs.
/// The board and library paths complete the live row at different instants.
#[derive(Debug)]
pub struct Captured {
    pub physics: history::PhysicsV1,
    pub truth: true_pose::TruthV1,
    pub live: latest_io::RobotLiveV1,
}

// First boundary on or after each 1/60 s target. In 50 ms there are
// exactly 20 boundaries and three targets. No floating point drift.
pub(super) fn record_step(sequence: u64) -> bool {
    matches!((sequence - 1) % 20, 0 | 7 | 14)
}

/// The viewer's own differentiation state. Sampling must never touch the
/// IMU's sample clock, noise, or previous measurement.
pub(super) struct Viewer {
    pub(super) recording: bool,
    pub(super) captured: Option<Box<Captured>>,
    /// Where the steps, the skin and the live row go.
    pub(super) readouts: std::sync::Arc<Readouts>,
    pub(super) sequence: u64,
    pub(super) velocity: Option<[f64; 3]>,
    /// The worker of an MCU alone, whose steps say so and are not recorded.
    pub(super) bench: bool,
    pub(super) boundary: Option<latest_io::RobotLiveV1>,
    /// Acquisition counter at the last stop, independent of the ray stream.
    pub(super) sweep_start: u64,
}

impl Viewer {
    pub(super) fn new(readouts: std::sync::Arc<Readouts>, run: u32, bench: bool) -> Self {
        readouts.history.begin(run);
        readouts.skin.begin(run);
        readouts.live.begin(run);
        Self {
            readouts,
            sequence: 0,
            velocity: None,
            bench,
            boundary: None,
            recording: false,
            captured: None,
            sweep_start: 0,
        }
    }
}

/// What an IMU sample leaves for the next: the span it was taken in, the IMU
/// point's velocity and attitude, and the force it found.
#[derive(Clone, Copy)]
pub(super) struct Sampled {
    span: u64,
    velocity: [f64; 3],
    attitude: [f64; 3],
    force: [f64; 3],
}

pub(super) struct Worker {
    pub(super) cleaning: Option<description::CleaningDrives>,
    pub(super) fit: Fit,
    pub(super) dynamics: dynamics::Dynamics,
    pub(super) lidar: Option<lidar::Lidar>,
    pub(super) edge: Option<[f64; 4]>,
    pub(super) span: Option<Span>,
    /// The body moved through the next span already. While this is here, `span`, `reading`
    /// and `touch` are still those before it.
    pub(super) moved: Option<Moved>,
    /// Disturbances that came after that.
    pub(super) held_back: Vec<crate::physics::disturbances::Disturbance>,
    /// The latest instant a request named.
    pub(super) clock: u64,
    /// Sensor readings and contacts at the end of the integrated time.
    pub(super) reading: Reading,
    pub(super) touch: Touch,
    /// The new board starts with released switch levels.
    pub(super) reassert_travel: bool,
    /// Accumulated rim travel of each wheel, either direction, m, and the
    /// half pitches it has passed.
    pub(super) odometer: [f64; 2],
    pub(super) halves: [u64; 2],
    pub(super) pulses: [u64; 2],
    /// Bumper and floor levels the MCU has once it applied the events so
    /// far.
    pub(super) switches: u8,
    pub(super) missing: u8,
    /// The wall-follow code the MCU has once it applied the events so far;
    /// none before the first one.
    pub(super) wall: Option<f64>,
    /// The scene's walls and unknown cells, which the wall-follow ray meets:
    /// the same boxes as the dynamics' obstacles.
    pub(super) walls: Vec<dynamics::Block>,
    /// In a scene with a mesh, the mesh, which the wall-follow ray meets
    /// instead, and the pose that carries the world frame into its map
    /// frame.
    pub(super) mesh: Option<(
        std::sync::Arc<crate::scene::mesh::MeshScene>,
        rapier3d_f64::prelude::Pose,
    )>,
    /// Whether the main and the side brush motor are driven.
    pub(super) brushes: [bool; 2],
    /// The fan turns: with the brushes and the wheels it shakes the body.
    pub(super) fan: bool,
    /// The previous IMU sample.
    pub(super) imu: Option<Sampled>,
    /// The body's past motion, where the description has the IMU late.
    pub(super) late: Option<Late>,
    pub(super) noise: imu::Noise,
    /// Zero without a session seed: the model's own noise sequence.
    pub(super) seed_mix: u64,
    pub(super) faults: crate::physics::disturbances::Physical,
    pub(super) supply_v: Option<f64>,
    pub(super) board_step: BoardStep,
    /// Publishes the true state for a viewer; reads nothing back.
    pub(super) truth: true_pose::Writer,
    pub(super) viewer: Option<Viewer>,
}

impl Worker {
    #[cfg(test)]
    pub(super) fn new() -> Self {
        Self::with_model(&description::s50().model)
    }

    pub(super) fn with_model(model: &description::Model) -> Self {
        let fit = Fit::new(model);
        let mut dynamics = dynamics::Dynamics::new(model, fit.floor_friction);
        for _ in 0..SETTLE {
            dynamics.step([0.0; 2]);
        }
        // Settled; put the axle back on the origin, heading along +X.
        let axle = dynamics.state().axle;
        let origin = dynamics.state().origin;
        dynamics.place(origin[0] - axle[0], origin[1] - axle[1], 0.0);
        let mut worker = Self {
            cleaning: None,
            fit,
            dynamics,
            lidar: None,
            edge: None,
            span: None,
            moved: None,
            held_back: Vec::new(),
            clock: 0,
            reading: Reading::default(),
            touch: Touch::default(),
            reassert_travel: true,
            odometer: [0.0; 2],
            halves: [1; 2],
            pulses: [0; 2],
            switches: 0,
            missing: 0,
            wall: None,
            walls: Vec::new(),
            mesh: None,
            brushes: [false; 2],
            fan: false,
            imu: None,
            late: Late::new(model),
            noise: imu::Noise::new(
                model.sensors.iter().find_map(|s| s.imu),
                model
                    .sensors
                    .iter()
                    .find_map(|s| s.imu)
                    .map_or(description::IMU_SEED, |f| f.seed),
            ),
            seed_mix: 0,
            faults: Default::default(),
            supply_v: None,
            board_step: Default::default(),
            truth: true_pose::Writer::idle(),
            viewer: None,
        };
        worker.reading = worker.read();
        worker.touch = worker.touch();
        worker
    }

    pub(super) fn touch(&self) -> Touch {
        let s = self.dynamics.state();
        Touch {
            contact: s.touching,
            wheel_drop: std::array::from_fn(|i| s.suspension[i] <= self.fit.wheel_drop[i]),
            lds_cap: self
                .fit
                .lds_cap
                .zip(s.lds_cap)
                .map(|(trigger, q)| -q >= trigger),
        }
    }

    /// The robot as the dynamics has it now, at the end of the integrated
    /// time.
    pub(super) fn body(&self) -> Body {
        let s = self.dynamics.state();
        let [roll, pitch, yaw] = s.attitude;
        let turn = rotation(roll, pitch, yaw);
        let scanner = apply(&turn, self.fit.scanner);
        Body {
            pose: [s.axle[0], s.axle[1], yaw],
            z: s.axle[2],
            roll,
            pitch,
            scanner: [s.axle[0] + scanner[0], s.axle[1] + scanner[1], yaw],
            scanner_z: s.axle[2] + scanner[2],
        }
    }

    pub(super) fn path(&self) -> Path {
        self.span
            .as_ref()
            .map_or_else(|| Path::still(self.body()), |s| s.path)
    }

    /// Approximate bristle engagement from the physical floor under the
    /// roller and rotating sweep. Independent of cliff inputs and commands.
    pub(super) fn brush_contact(&self, spec: &description::CleaningDrives) -> [f64; 2] {
        let body = self.body();
        let turn = body.rotation();
        let axle = [body.pose[0], body.pose[1], body.z];
        let down = apply(&turn, [0., 0., -1.]);
        let engagement = |at: [f64; 3], x, y, travel: f64| {
            let local = [at[0] + x, at[1] + y, at[2]];
            let offset = apply(&turn, std::array::from_fn(|i| local[i] - self.fit.axle[i]));
            let origin = std::array::from_fn(|k| axle[k] + offset[k]);
            self.dynamics
                .floor_ray(origin, down, at[2] + travel)
                .map_or(0., |gap| (1. + (at[2] - gap) / travel).clamp(0., 2.))
        };
        let [main, side] = spec.position;
        let travel = spec.travel.min(spec.roller_radius - main[2]);
        let roller = [-spec.half_width, 0., spec.half_width]
            .map(|y| engagement(main, 0., y, travel))
            .iter()
            .sum::<f64>()
            / 3.;
        let r = spec.sweep;
        let sweep = [(r, 0.), (-r, 0.), (0., r), (0., -r)]
            .map(|(x, y)| engagement(side, x, y, side[2]))
            .iter()
            .sum::<f64>()
            / 4.;
        [roller, sweep]
    }

    /// Wheel angles, shell and floor sensors at the end of the integrated
    /// time.
    pub(super) fn read(&self) -> Reading {
        let s = self.dynamics.state();
        let body = self.body();
        let turn = body.rotation();
        let axle = [body.pose[0], body.pose[1], body.z];
        let mut floor = [0.0; FLOOR_MAX];
        for (i, ray) in self.fit.floor.iter().enumerate() {
            let offset = apply(&turn, ray.at);
            let origin = std::array::from_fn(|k| axle[k] + offset[k]);
            floor[i] = self
                .dynamics
                .floor_ray(origin, apply(&turn, ray.look), ray.range)
                .unwrap_or(ray.range);
        }
        for (value, (sight, ray)) in floor
            .iter_mut()
            .zip(self.faults.cliff.iter().zip(&self.fit.floor))
        {
            match sight {
                crate::physics::disturbances::Sight::Clear => {}
                crate::physics::disturbances::Sight::Dark => *value = ray.range,
                crate::physics::disturbances::Sight::Blocked => *value = 0.0,
            }
        }
        let wall = self.fit.wall.as_ref().and_then(|w| {
            let offset = apply(&turn, w.position);
            let origin = std::array::from_fn(|k| axle[k] + offset[k]);
            let ray = match &self.mesh {
                None => wall_ray(&self.walls, origin, apply(&turn, w.look), w.range),
                Some((mesh, to_map)) => {
                    use rapier3d_f64::prelude::Vector;
                    let at = *to_map * Vector::from(origin);
                    let look =
                        to_map.rotation * Vector::from(apply(&turn, w.look)).try_normalize()?;
                    mesh.ray([at.x, at.y, at.z], [look.x, look.y, look.z], w.range)
                }
            };
            let ray = self
                .lidar
                .as_ref()
                .and_then(|scan| {
                    scan.dock_ray(origin, apply(&turn, w.look), ray.unwrap_or(w.range))
                })
                .or(ray);
            let soft = self
                .dynamics
                .furnishings
                .iter()
                .filter_map(|b| {
                    b.skin.ray(
                        origin.into(),
                        apply(&turn, w.look).into(),
                        ray.unwrap_or(w.range),
                    )
                })
                .reduce(f64::min);
            soft.or(ray).map(|ray| (ray - w.edge).max(0.0))
        });
        let wall = match self.faults.wall {
            crate::physics::disturbances::Sight::Clear => wall,
            crate::physics::disturbances::Sight::Dark => None,
            crate::physics::disturbances::Sight::Blocked => Some(0.0),
        };
        Reading {
            angle: [s.wheels[0].angle, s.wheels[1].angle],
            suspension: s.suspension,
            cap: s.lds_cap,
            bumper: -s.bumper,
            clicked: -s.bumper >= self.fit.bumper_trigger
                || (self.reading.clicked && -s.bumper >= self.fit.bumper_release),
            // A shell pushed in without a contact (springing back) keeps
            // the side of the contact that pushed it.
            side: s.bumper_contact.or(if -s.bumper > 0.0 {
                self.reading.side
            } else {
                None
            }),
            floor,
            wall,
        }
    }

    pub(super) fn dock_input(&self, now: u64, body: &Body) -> Option<Signal> {
        let scan = self.lidar.as_ref()?;
        let dock = scan.dock.as_ref()?;
        let rx = &dock.board.as_ref()?.receivers;
        let seen = dock
            .beacon
            .as_ref()
            .map_or([0; 3], |beacon| beacon.visible(now, rx, body, scan));
        Some(Signal::Dock {
            seated: dock.seated(body),
            masks: self.faults.ir(seen),
        })
    }

    /// Re-evaluate the optical paths at actual bit starts. A start on the
    /// span boundary uses Dock itself. The MCU side times each trailing edge.
    pub(super) fn dock_pulses(&self, path: Path, now: u64, events: &mut Vec<Event>) {
        let Some(scan) = &self.lidar else { return };
        let Some(dock) = &scan.dock else { return };
        let Some(receivers) = dock.board.as_ref().map(|board| &board.receivers) else {
            return;
        };
        let Some(beacon) = &dock.beacon else { return };
        let timing = beacon.timing_ticks();
        let mut tick = crate::dock::ir_paths::next_pulse(now, timing);
        while tick < path.start + SPAN {
            let masks = self
                .faults
                .ir(beacon.visible(tick, receivers, &path.at(tick), scan));
            events.push(Event {
                tick,
                signal: Signal::DockIr { masks },
            });
            tick = crate::dock::ir_paths::next_pulse(tick, timing);
        }
    }

    #[cfg(test)]
    /// Integrate one span from `now` and stamp its input changes.
    pub(super) fn step(&mut self, now: u64, duty: [f64; 2]) -> Vec<Event> {
        self.integrate(now, duty, None).0
    }

    /// Move the body through the next span.
    pub(super) fn move_body(&mut self, duty: [f64; 2], supply_v: Option<f64>) -> Moved {
        let from = self.body();
        let state = *self.dynamics.state();
        let roller = self.dynamics.roller_angle();
        let brush_contact = self
            .cleaning
            .as_ref()
            .map_or([0.; 2], |c| self.brush_contact(c));
        let winding_a = match supply_v {
            Some(v) => Some(self.dynamics.step_powered(duty, v)),
            None => {
                self.dynamics.step(duty);
                None
            }
        };
        Moved {
            duty,
            supply_v,
            from,
            state,
            roller,
            brush_contact,
            winding_a,
        }
    }

    /// Start the span at `now`: move the body through it, unless
    /// [`Request::Ahead`] has done that, and work out what changes in it.
    /// Returns the changes, the winding currents and the brush contact.
    pub(super) fn integrate(
        &mut self,
        now: u64,
        duty: [f64; 2],
        supply_v: Option<f64>,
    ) -> (Vec<Event>, Option<[f64; 2]>, [f64; 2]) {
        if let Some(span) = &self.span {
            assert_eq!(
                now,
                span.path.start + SPAN,
                "physics step off its 2.5 ms schedule"
            );
        }
        let Moved {
            from,
            state,
            roller,
            brush_contact,
            winding_a,
            ..
        } = match self.moved.take() {
            Some(ahead) => {
                debug_assert_eq!((ahead.duty, ahead.supply_v), (duty, supply_v));
                ahead
            }
            None => self.move_body(duty, supply_v),
        };
        self.flush(now);
        let dock = self.dock_input(now, &from);
        self.publish_truth(now, &from, &state, roller);
        let before = self.reading;
        let (pulses, inputs, wall) = (self.pulses, (self.switches, self.missing), self.wall);
        if !self.dynamics.furnishings.is_empty() {
            self.update_skins(Some(now));
        }
        let after = self.read();
        let mut events = Vec::new();

        let powered = winding_a.is_some();
        self.encoder_events(now, &before, &after, powered, &mut events);
        // Switches and floor sensors: a level the MCU does not have yet at
        // the start is reported at the start; a change during the span at
        // the instant its quantity crosses the threshold.
        let (s0, m0) = levels(&self.fit, &before);
        let (s1, m1) = levels(&self.fit, &after);
        self.bumper_events(
            now,
            &before,
            &after,
            [s0, s1].map(|s| self.faults.switches(s)),
            &mut events,
        );
        travel_events(
            &self.fit,
            now,
            &before,
            &after,
            self.reassert_travel.then_some(now),
            &mut events,
        );
        self.reassert_travel = false;
        self.floor_events(now, &before, &after, [m0, m1], &mut events);
        self.wall_event(now, &before, &mut events);
        let path = Path {
            start: now,
            from,
            to: self.body(),
        };
        if let Some(signal) = dock {
            events.push(Event { tick: now, signal });
            self.dock_pulses(path, now, &mut events);
        }
        events.sort_by_key(|e| e.tick);

        let s = self.dynamics.state();
        self.span = Some(Span {
            path,
            duty,
            wheels: std::array::from_fn(|i| s.wheels[i].speed * self.fit.wheel[i]),
            velocity: self.dynamics.point(self.imu_point()).1,
            spin: s.angular_velocity,
            events: events.clone(),
            reading: before,
            touch: self.touch,
            pulses,
            inputs,
            wall,
        });
        self.remember(now);
        self.reading = after;
        self.touch = self.touch();
        self.clock = now;
        for disturbance in std::mem::take(&mut self.held_back) {
            self.disturb(disturbance);
        }
        (events, winding_a, brush_contact)
    }

    /// The IMU position in the model frame.
    pub(super) fn imu_point(&self) -> [f64; 3] {
        std::array::from_fn(|i| self.fit.imu[i] + self.fit.axle[i])
    }

    /// Keep the motion of the span that starts at `now`, for a late IMU.
    fn remember(&mut self, now: u64) {
        if let (Some(late), Some(s)) = (&mut self.late, &self.span) {
            let mid = s.path.at(now + SPAN / 2);
            late.push(Moment {
                tick: now,
                velocity: s.velocity,
                attitude: [mid.roll, mid.pitch, mid.pose[2]],
                spin: s.spin,
            });
        }
    }

    /// Advance the scanner through `now` along the current span.
    pub(super) fn flush(&mut self, now: u64) {
        let path = self.path();
        if let Some(scan) = &mut self.lidar {
            scan.advance(now, |t| path.at(t).placement());
        }
        self.clock = self.clock.max(now);
    }

    /// One IMU sample from the current span: the IMU point's acceleration
    /// as the change of its velocity since the previous sample's span,
    /// gravity through roll and pitch, and the body's angular velocity.
    pub(super) fn sample(&mut self) -> ImuSample {
        let (accel, gyro) = self.imu();
        ImuSample {
            raw: imu::bosch_raw(accel, gyro),
            accel,
            gyro,
        }
    }

    pub(super) fn imu(&mut self) -> ([f64; 3], [f64; 3]) {
        let (start, velocity, spin, mid, activity) = match &self.span {
            Some(s) => (
                s.path.start,
                s.velocity,
                s.spin,
                s.path.at(s.path.start + SPAN / 2),
                imu::Activity {
                    turning: s.spin[2].abs() > imu::BODY_TURNING,
                    brush: self.brushes.contains(&true),
                    fan: self.fan,
                    ..imu::Activity::of_drive(s.duty, s.wheels)
                },
            ),
            None => {
                let s = self.dynamics.state();
                (
                    self.clock,
                    self.dynamics.point(self.imu_point()).1,
                    s.angular_velocity,
                    self.body(),
                    imu::Activity {
                        brush: self.brushes.contains(&true),
                        fan: self.fan,
                        drive: false,
                        turning: false,
                    },
                )
            }
        };
        // What the chip is given: the body's motion now, or as it was, for
        // the gyroscope and the accelerometer apart. Noise, vibration, bias
        // and faults are those of this sample's own moment.
        let live = Moment {
            tick: start,
            velocity,
            attitude: [mid.roll, mid.pitch, mid.pose[2]],
            spin,
        };
        let [turned, pushed] = match &self.late {
            Some(late) => late.at(live),
            None => [live; 2],
        };
        let (velocity, attitude) = (pushed.velocity, pushed.attitude);
        let now = rotation(attitude[0], attitude[1], attitude[2]);
        let kinematic = match self.imu {
            // Two samples in the same span see the same motion.
            Some(Sampled { span, force, .. }) if span == start => force,
            Some(Sampled {
                span: last,
                velocity: before,
                attitude: previous,
                ..
            }) if last < start => {
                let dt = (start - last) as f64 / crate::tick::PER_SECOND as f64;
                let accel = std::array::from_fn(|i| (velocity[i] - before[i]) / dt);
                // Rotated with the attitude halfway between the samples.
                let mean: [f64; 3] = std::array::from_fn(|i| (attitude[i] + previous[i]) / 2.0);
                unapply(&rotation(mean[0], mean[1], mean[2]), accel)
            }
            _ => [0.0; 3],
        };
        self.imu = Some(Sampled {
            span: start,
            velocity,
            attitude,
            force: kinematic,
        });
        let up = unapply(&now, [0.0, 0.0, imu::GRAVITY]);
        let accel = std::array::from_fn(|i| kinematic[i] + up[i]);
        let [roll, pitch, yaw] = turned.attitude;
        let gyro = unapply(&rotation(roll, pitch, yaw), turned.spin);
        // Noise and vibration are a function of the sample's tick.
        let (mut accel, mut gyro) = self.noise.apply(start, activity, accel, gyro);
        if let Some((gyro_rms, accel_rms, seed)) = self.faults.imu_noise {
            (accel, gyro) = imu::Noise::white(gyro_rms, accel_rms, seed ^ self.seed_mix)
                .apply(start, activity, accel, gyro);
        }
        for i in 0..3 {
            gyro[i] += self.faults.imu_bias[0][i];
            accel[i] += self.faults.imu_bias[1][i];
        }
        (accel, gyro)
    }

    pub(super) fn disturb(&mut self, d: crate::physics::disturbances::Disturbance) {
        use crate::physics::disturbances::Disturbance::*;
        match d {
            WheelStall { side, on } => self.dynamics.block_wheel(side, on),
            WheelFree { side, on } => self.dynamics.open_wheel(side, on),
            EncoderCut { side, on } => self.faults.encoder_cut[side] = on,
            Bumper { side, stuck } => self.faults.bumper[side] = stuck,
            Cliff { index, sight } => self.faults.cliff[index] = sight,
            Wall(sight) => self.faults.wall = sight,
            DockIr { receiver, on } => self.faults.dock_ir_dark[receiver] = on,
            Lidar { dark } => {
                if let Some(scan) = &mut self.lidar {
                    scan.dark = dark;
                }
            }
            ImuBias { gyro, accel } => self.faults.imu_bias = [gyro, accel],
            ImuNoise {
                gyro_rms,
                accel_rms,
                seed,
            } => {
                self.faults.imu_noise =
                    (gyro_rms != 0. || accel_rms != 0.).then_some((gyro_rms, accel_rms, seed));
            }
            Lift(on) => match (on, self.faults.held) {
                (true, None) => {
                    let [x, y, yaw] = self.body().pose;
                    let z = self.dynamics.height();
                    self.faults.held = Some((z, [x, y, yaw]));
                    let [fx, fy] = self.frame_of([x, y, yaw]);
                    self.dynamics.hand(Some([fx, fy, yaw, z + LIFT_HEIGHT]));
                }
                (false, Some((z, pose))) => {
                    self.faults.held = None;
                    self.dynamics.hand(None);
                    self.set_down(pose, z);
                }
                _ => {}
            },
            Place(at) => {
                let pose = self.lidar.as_ref().map_or(at, |scan| scan.to_world(at));
                let z = self
                    .faults
                    .held
                    .take()
                    .map_or_else(|| self.dynamics.height(), |held| held.0);
                self.dynamics.hand(None);
                self.set_down(pose, z);
            }
            Push(force) => {
                // The force is named in the scene; the world is turned by its start.
                let turn = self
                    .lidar
                    .as_ref()
                    .map_or(0., |scan| scan.to_scene([0.; 3])[2]);
                let (s, c) = turn.sin_cos();
                self.dynamics
                    .push([c * force[0] + s * force[1], -s * force[0] + c * force[1]]);
            }
            // Switches the board owns; see the board models.
            Part { .. } | Cap { .. } => {}
            // Only a firmware session has the link.
            Link { .. } | Halt { .. } => {}
        }
    }

    /// Input levels before `tick`: those before the span and its events
    /// before `tick`.
    pub(super) fn inputs_at(&self, tick: u64) -> ([u64; 2], u8, u8, Touch) {
        let Some(span) = &self.span else {
            return (self.pulses, self.switches, self.missing, self.touch);
        };
        let mut touch = span.touch;
        if tick >= span.path.start + SPAN {
            touch.contact = self.touch.contact;
        }
        let (mut pulses, (mut switches, mut missing)) = (span.pulses, span.inputs);
        for e in span.events.iter().take_while(|e| e.tick < tick) {
            match e.signal {
                Signal::Encoder { wheel, high } => pulses[wheel] += u64::from(high),
                Signal::Bumper { side, closed } => {
                    switches = (switches & !(1 << side)) | (u8::from(closed) << side)
                }
                Signal::Floor { sensor, missing: m } => {
                    missing = (missing & !(1 << sensor)) | (u8::from(m) << sensor)
                }
                Signal::Drop { side, lifted } => touch.wheel_drop[side] = lifted,
                Signal::Cap { pressed } => touch.lds_cap = Some(pressed),
                Signal::Part { .. }
                | Signal::Wall { .. }
                | Signal::Dock { .. }
                | Signal::DockIr { .. } => {}
            }
        }
        (pulses, switches, missing, touch)
    }

    /// The wall-follow code before `tick`, as [`Self::inputs_at`] has the
    /// other levels.
    pub(super) fn wall_at(&self, tick: u64) -> Option<f64> {
        let Some(span) = &self.span else {
            return self.wall;
        };
        span.events
            .iter()
            .take_while(|e| e.tick < tick)
            .fold(span.wall, |held, e| match e.signal {
                Signal::Wall { level } => Some(level),
                _ => held,
            })
    }
}
