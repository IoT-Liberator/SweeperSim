// SPDX-License-Identifier: Apache-2.0
//! The robot's body in its room, with the parts no chip holds: the physics
//! worker, switches and keys, the battery and the charging side with its
//! receivers, and what the motors' sense shows.
//!
//! The world works in values. It knows wheels, volts and contacts, but no chip,
//! pin or robot: whoever owns it asks it to run to a moment, lets it read what
//! the electronics drive ([`Outputs`]) and puts each [`Change`] at its chip.
//! All times are the simulator's ticks.

use sweepersim_error::Error;
mod body;
mod duty_mean;
mod stepped;
#[cfg(test)]
mod tests;

pub(crate) use stepped::Timed;

use crate::session::Removable;
use crate::{
    description::Robot,
    dock::Charging,
    observe::{latest_io, readouts::Readouts},
    physics::{self, ImuSample, PhysicsHandle, Reply, Request},
    processor::Value,
    scene::geometry_files::GroundSpec,
    sensors::{battery::ChargeLimits, lidar, motors, switches_and_keys},
};
use body::Motion;
#[cfg(test)]
pub(crate) use body::{SpanWatch, ACTUATION_LEAD};
use std::{collections::VecDeque, sync::Arc};

/// What the robot's electronics drive. The world asks only when it needs a
/// value: its owner stops it far more often than the body uses most of them.
pub(crate) trait Outputs {
    /// Signed duty of the left and right wheel bridges; zero while they are off.
    fn wheels(&self) -> [f64; 2];
    /// An unpowered bridge is open, a powered one at duty zero brakes.
    fn wheels_powered(&self) -> bool;
    /// Signed duty of the fan, the main brush and the side brush.
    fn cleaning(&self) -> [f64; 3];
    /// Whether the main and the side brush motor are driven.
    fn brushes_driven(&self) -> [bool; 2] {
        let [_, main, side] = self.cleaning();
        [main != 0., side != 0.]
    }
    /// Whether the fan motor is driven.
    fn fan_driven(&self) -> bool {
        self.cleaning()[0] != 0.
    }
    /// The fan's supply switch, which also powers its tachometer.
    fn fan_powered(&self) -> bool;
    /// What the charger asks for, and the supply switch.
    fn charger(&self) -> (ChargeLimits, bool);
}

/// One thing the body or its parts now show, in the order it happened.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Change {
    /// The single optical channel of the left (0) or right (1) wheel.
    Encoder { wheel: usize, high: bool },
    /// The left or right bumper switch.
    Bumper { side: usize, closed: bool },
    /// The floor sensor, in the description's order, sees no floor.
    Floor { sensor: usize, missing: bool },
    /// The wall-follow receiver's output as a share of full scale.
    Wall { level: f64 },
    /// The body itself pressed the scanner's cap, or let it go.
    CapPressed(bool),
    /// A switch or key contact.
    Contact(switches_and_keys::ContactState),
    /// The charging side was brought up to date: whether rated voltage stands
    /// at the contacts.
    Supply { contact: bool },
    /// A dock receiver's output.
    Receiver { side: usize, high: bool },
    /// Current sense of the left and right wheel, fan, main and side brush, as
    /// shares of full scale.
    MotorSense([f64; 5]),
    /// The fan's tachometer.
    Tach(bool),
    /// A span of physics starts at this moment.
    Span,
}

pub(crate) type Readings = Vec<Change>;

/// A room to stand in: its floor plan, where the robot stands in it, the stair
/// edge and the geometry beside the grid.
pub(crate) struct Room<'a> {
    pub width: usize,
    pub height: usize,
    pub cell: f64,
    pub at: [f64; 3],
    pub grid: &'a str,
    pub edge: Option<[f64; 4]>,
    pub ground: &'a GroundSpec,
}

/// A room that has been looked at and has place for the robot.
pub(crate) struct Surveyed {
    scan: lidar::Lidar,
    edge: Option<[f64; 4]>,
}

impl Surveyed {
    /// The robot's body, at the room's origin of its own frame, overlaps
    /// nothing.
    pub(crate) fn has_place_for(&self, robot: &Robot) -> bool {
        self.scan
            .can_place_for(robot.shell([0.0; 3]), robot.radius, &robot.model)
    }
}

/// The next tick of each thing the world does by itself; `u64::MAX`: none.
pub(crate) struct Due {
    /// The physics' spans and the changes they computed, the station's events
    /// and pulses, the battery of a body at rest.
    pub body: u64,
    /// The end of a timed press of the scanner's cap, and of the panel keys.
    pub cap: u64,
    pub keys: u64,
    /// The fan tachometer's next edge.
    pub tachometer: u64,
}

pub(crate) struct World {
    robot: Arc<Robot>,
    /// The body of a chip alone on the bench shows its viewer samples apart
    /// from a robot's.
    pub(crate) standalone: bool,
    /// The physics thread, from the first time the body moves.
    pub(crate) physics: Option<PhysicsHandle>,
    /// The body in motion: its span grid and what is computed ahead.
    pub(crate) body: Option<Motion>,
    pub(crate) switches: switches_and_keys::SwitchesAndKeys,
    pub(crate) charging: Option<Charging>,
    /// Where a viewer reads this body; one of its own until its owner says.
    readouts: Option<Arc<Readouts>>,
    /// The motors' sense: what flows and turns.
    pub(crate) motors: motors::Feedback,
    /// The wheel duty over the span that runs, and when it was last looked at
    /// by a stepped body.
    mean: duty_mean::DutyMean,
    seen_at: u64,
    /// The wall-follow receiver's level as the body last saw it, when stepped
    /// by the caller.
    pub(crate) wall: Option<f64>,
    /// The station's events computed ahead of a stepped body.
    ahead: VecDeque<physics::Event>,
    /// The turntable as the electronics last drove it.
    table: Option<lidar::Table>,
    room: bool,
    /// What the IMU's chip last said it makes late itself, once the physics
    /// thread has it, and whether it has been warned about.
    chip_latency: [f64; 2],
    latency_warned: bool,
}

impl World {
    /// The robot on a bare floor, standing still, without a battery.
    pub(crate) fn new(robot: Arc<Robot>) -> Self {
        let mut switches = switches_and_keys::SwitchesAndKeys::default();
        for part in robot.removable_parts() {
            switches.fit(part, robot.fitted_at_start(part));
        }
        Self {
            motors: motors::Feedback::new(robot.clone(), 0),
            readouts: None,
            mean: Default::default(),
            seen_at: 0,
            wall: None,
            ahead: VecDeque::new(),
            robot,
            standalone: false,
            physics: None,
            body: None,
            switches,
            charging: None,
            table: None,
            room: false,
            chip_latency: [0.0; 2],
            latency_warned: false,
        }
    }

    /// Publish to `readouts`, said before the body first moves.
    pub(crate) fn publish_to(&mut self, readouts: Arc<Readouts>) {
        self.readouts = Some(readouts);
    }

    /// The row of the instant [`Self::take_live`] gave, completed by the
    /// electronics that drive the body.
    pub(crate) fn publish_live(&self, row: latest_io::RobotLiveV1) {
        if let Some(readouts) = &self.readouts {
            readouts.live.publish(row);
        }
    }

    pub(crate) fn is_moving(&self) -> bool {
        self.body.is_some()
    }

    pub(crate) fn has_room(&self) -> bool {
        self.room
    }

    /// The next tick at which the world has something to do by itself, which
    /// its owner steps it at or before; `u64::MAX` when there is none.
    pub(crate) fn next_event(&self) -> u64 {
        let due = self.due();
        due.body.min(due.cap).min(due.keys).min(due.tachometer)
    }

    /// What [`Self::next_event`] is made of, for an owner that chooses at which
    /// of these it stops exactly.
    pub(crate) fn due(&self) -> Due {
        let charging = self.charging.as_ref();
        let body = self.body.as_ref();
        let physics = body
            .and_then(Motion::physics_due)
            .into_iter()
            .chain(body.and_then(|b| b.pending.front()).map(|e| e.tick))
            .chain(self.ahead.front().map(|e| e.tick))
            .chain(charging.and_then(|c| c.ir.next))
            .chain(
                charging
                    .filter(|_| body.is_none())
                    .map(Charging::next_sample),
            )
            .min();
        let never = |tick: Option<u64>| tick.unwrap_or(u64::MAX);
        Due {
            body: never(physics),
            cap: never(self.switches.next_cap_release()),
            keys: never(self.switches.next_key_release()),
            tachometer: never(self.motors.tach_due()),
        }
    }

    /// Run to `now`, which is not past [`Self::next_event`].
    pub(crate) fn step(&mut self, now: u64, out: &dyn Outputs) -> Readings {
        let mut changes = Vec::new();
        if self.body.is_some() {
            self.advance(now, out, &mut changes);
        } else if self
            .charging
            .as_ref()
            .is_some_and(|c| now >= c.next_sample())
        {
            self.integrate_charging(now, 0., out, &mut changes);
        }
        // A physical edge of the cap applies before a press that expires with it.
        changes.extend(self.switches.advance(now).into_iter().map(Change::Contact));
        changes
    }

    /// The motors' sense as it stands at power-up, for a body at rest.
    pub(crate) fn motors_at_rest(&self, now: u64, out: &dyn Outputs) -> Readings {
        let mut changes = Vec::new();
        self.connect_motors(now, out, &mut changes);
        changes
    }

    /// The sense circuits can be connected between physics boundaries: the
    /// drive levels of `now` are at the inputs before the first conversion.
    fn connect_motors(
        &self,
        now: u64,
        out: &dyn Outputs,
        changes: &mut Readings,
    ) -> motors::Feedback {
        let mut feedback = motors::Feedback::new(self.robot.clone(), now);
        if self.robot.motor_feedback.is_some() {
            changes.push(Change::Tach(false));
            sample_motors(
                &mut feedback,
                out,
                out.wheels(),
                motors::Load::default(),
                changes,
            );
        }
        feedback
    }

    /// The body moves from now on.
    pub(crate) fn start(&mut self, now: u64, out: &dyn Outputs) -> Readings {
        if self.physics.is_none() {
            let readouts = self.readouts.get_or_insert_default().clone();
            self.physics = Some(PhysicsHandle::with_robot(
                self.robot.clone(),
                readouts,
                self.standalone,
            ));
        }
        let mut changes = Vec::new();
        self.motors = self.connect_motors(now, out, &mut changes);
        self.mean = Default::default();
        self.body = Some(Motion::new(now));
        changes
    }

    /// The electronics restarted. The body goes on moving, on the same span
    /// grid; the changes computed ahead for them are dropped and, since their
    /// inputs start at rest, every input is reported again.
    pub(crate) fn rewired(&mut self, now: u64, out: &dyn Outputs) -> Readings {
        let previous = self.body.take();
        let rotor_speed = self.motors.rotor_speed;
        let mut changes = self.start(now, out);
        if let (Some(body), Some(old)) = (&mut self.body, previous) {
            // A restart removes the electronics' power; the rotors keep moving.
            self.motors.rotor_speed = rotor_speed;
            body.take_over(old);
            let parts = Removable::ALL.map(|part| self.switches.part_state(part));
            changes.extend(
                parts
                    .into_iter()
                    .filter(|c| c.asserted)
                    .map(Change::Contact),
            );
            if self.switches.cap() {
                changes.push(Change::Contact(self.switches.cap_state()));
            }
            let physics = self.physics.as_ref().expect("a moving body");
            physics.send(Request::BoardRestarted { edge: body.edge });
            if let Reply::ContactUpdate(events) = physics.send(Request::ContactUpdate(now)) {
                body.queue(events);
            }
        }
        changes
    }

    /// Look at a room before moving into it: the scene's `at` is where the
    /// robot stands now, also when it has already driven on the bare floor.
    pub(crate) fn survey(&mut self, now: u64, room: &Room) -> Result<Surveyed, Error> {
        let pose = match &self.physics {
            Some(physics) => match physics.send(Request::LidarFlushSnapshot(now)) {
                Reply::Snapshot(snap) => snap.pose,
                _ => unreachable!(),
            },
            None => [0.0; 3],
        };
        let yaw = room.at[2] - pose[2];
        let (sin, cos) = yaw.sin_cos();
        let transform = [
            room.at[0] - cos * pose[0] + sin * pose[1],
            room.at[1] - sin * pose[0] - cos * pose[1],
            yaw,
        ];
        let robot = &self.robot;
        let scan = lidar::Lidar::new(
            room.width,
            room.height,
            room.cell,
            room.grid,
            transform,
            now,
            pose,
        )?
        .with_sensor(robot.scanner())
        .with_ground_for(room.ground, robot)?;
        // In a room with a mesh the body needs space where the scene puts it.
        if (scan.dock.is_some() || scan.mesh_frame().is_some() || !scan.furnishings.is_empty())
            && !scan.can_place_for(robot.shell(pose), robot.radius, &robot.model)
        {
            return Err(Error::fault("scene start overlaps obstacle or boundary"));
        }
        Ok(Surveyed {
            scan,
            edge: room.edge,
        })
    }

    /// Move the moving body into a surveyed room.
    pub(crate) fn enter(&mut self, now: u64, room: Surveyed, out: &dyn Outputs) -> Readings {
        let mut changes = Vec::new();
        let body = self.body.as_mut().expect("a body that moves");
        body.pending.retain(|e| {
            !matches!(
                e.signal,
                physics::Signal::Dock { .. } | physics::Signal::DockIr { .. }
            )
        });
        let load = self.motors.load_ma;
        body.edge = room.edge;
        self.integrate_charging(now, load, out, &mut changes);
        if self
            .charging
            .as_mut()
            .is_some_and(|c| c.place(room.scan.dock.as_ref()))
        {
            self.idle_receivers(&mut changes);
        }
        self.integrate_charging(now, load, out, &mut changes);
        let physics = self.physics.as_ref().expect("a moving body");
        physics.send(Request::SetEdge(room.edge));
        physics.send(Request::LoadLidar(Box::new(room.scan)));
        // The new room's scanner stands on the turntable as it is driven.
        if let Some(table) = self.table {
            physics.send(Request::SetTable { at: now, table });
        }
        // The new room may change what the sensors see right now.
        match physics.send(Request::ContactUpdate(now)) {
            Reply::ContactUpdate(events) => {
                self.body.as_mut().expect("a moving body").queue(events)
            }
            _ => unreachable!(),
        }
        self.room = true;
        changes
    }

    /// Power the robot's own supply: the charging side is fitted, its
    /// receivers rest and the pack shows what it has.
    pub(crate) fn power_on(&mut self, now: u64, out: &dyn Outputs) -> Readings {
        let mut changes = Readings::new();
        self.fit_battery();
        self.idle_receivers(&mut changes);
        self.integrate_charging(now, 0., out, &mut changes);
        changes
    }

    fn fit_battery(&mut self) {
        if let (None, Some(side)) = (&self.charging, &self.robot.charging) {
            self.charging = Some(Charging::new(side.power.clone()));
        }
    }

    /// The dock receivers go to rest, their outputs high.
    fn idle_receivers(&mut self, changes: &mut Readings) {
        if let Some(charging) = &mut self.charging {
            changes.extend((0..3).map(|side| Change::Receiver { side, high: true }));
            charging.ir.idle();
        }
    }

    /// The motor rail, V: the pack's terminals, or the reference supply of a
    /// robot without one; none for a description without a wheel motor model.
    fn supply_v(&self) -> Option<f64> {
        let terminal = self.charging.as_ref().map(|c| c.battery.terminal_v);
        self.robot
            .model
            .wheel_motor
            .map(|motor| terminal.unwrap_or(motor.reference_v))
    }

    /// The motor rail of a span driven with `duty`. A pulse that just ended
    /// still counts; with no applied pulse, an unpowered bridge is open rather
    /// than braking.
    fn span_supply(&self, duty: [f64; 2], out: &dyn Outputs) -> Option<f64> {
        if duty == [0.; 2] && !out.wheels_powered() {
            self.robot.model.wheel_motor.map(|_| 0.)
        } else {
            self.supply_v()
        }
    }

    /// Bring the charging side to `now`, under the motors' load.
    pub(crate) fn integrate_charging(
        &mut self,
        now: u64,
        load_ma: f64,
        out: &dyn Outputs,
        changes: &mut Readings,
    ) {
        let Some(charging) = &mut self.charging else {
            return;
        };
        let (limits, supply_on) = out.charger();
        let contact = charging.sample(now, load_ma, limits, supply_on);
        changes.push(Change::Supply { contact });
    }

    /// The pack's charge now, as if it had been fitted so.
    pub(crate) fn set_charge(&mut self, soc: f64, now: u64, out: &dyn Outputs) -> Readings {
        let mut changes = Vec::new();
        if let Some(charging) = &mut self.charging {
            charging.battery.soc = soc;
            self.integrate_charging(now, 0., out, &mut changes);
        }
        changes
    }

    /// Put a removable part on or take it off, at this exact tick.
    pub(crate) fn fit(
        &mut self,
        now: u64,
        part: Removable,
        fitted: bool,
        out: &dyn Outputs,
    ) -> Readings {
        let mut changes = Vec::new();
        match &mut self.body {
            Some(body) => {
                body.queue([physics::Event {
                    tick: now,
                    signal: physics::Signal::Part { part, fitted },
                }]);
                self.deliver(now, out, &mut changes);
            }
            None => changes.push(Change::Contact(self.switches.fit(part, fitted))),
        }
        changes
    }

    /// Hold the scanner's cap contact closed for `ms`.
    pub(crate) fn press_cap(&mut self, now: u64, ms: u64) -> Readings {
        self.switches
            .press(now, ms)
            .map(Change::Contact)
            .into_iter()
            .collect()
    }

    /// End a timed press of the cap now.
    pub(crate) fn release_cap(&mut self, now: u64) -> Readings {
        self.switches.release_at = Some(now);
        self.switches
            .advance(now)
            .into_iter()
            .map(Change::Contact)
            .collect()
    }

    /// Hold panel key `index` for `ms`.
    pub(crate) fn press_key(&mut self, index: usize, now: u64, ms: u64) -> Readings {
        self.switches
            .press_key(index, now, ms)
            .map(Change::Contact)
            .into_iter()
            .collect()
    }

    /// Something physical: a fault or a hand. Switches are set through their own
    /// methods.
    pub(crate) fn disturb(&mut self, disturbance: crate::physics::disturbances::Disturbance) {
        if let Some(physics) = &self.physics {
            physics.send(Request::Disturb(disturbance));
        }
    }

    /// The noise of a session's seed, from now on.
    pub(crate) fn reseed(&mut self, seed: u64) {
        self.physics
            .as_ref()
            .expect("an open world")
            .send(Request::Reseed(seed));
    }

    /// The scanner's turntable from `now` on.
    pub(crate) fn turn_scanner(&mut self, now: u64, table: lidar::Table) {
        if self.table != Some(table) {
            if let Some(physics) = &self.physics {
                physics.send(Request::SetTable { at: now, table });
            }
            self.table = Some(table);
        }
    }

    /// Bring the scanner to `at` and take what changed since the last look: the
    /// axle pose in the room, its height, roll and pitch, and the new rays.
    pub(crate) fn observe(
        &mut self,
        at: u64,
    ) -> (Option<[f64; 3]>, Option<[f64; 3]>, Vec<lidar::Ray>) {
        match self
            .physics
            .as_ref()
            .expect("a moving body")
            .send(Request::Observe(at))
        {
            Reply::Observation {
                pose,
                z_roll_pitch,
                rays,
            } => (pose, z_roll_pitch, rays),
            _ => unreachable!(),
        }
    }

    /// Forget the rays seen so far: what follows belongs to a new frame.
    pub(crate) fn clear_scan(&mut self) {
        if let Some(physics) = &self.physics {
            physics.send(Request::LidarClearDelta);
        }
    }

    /// Everything the moving body shows at `at`, inside the span under way.
    pub(crate) fn snapshot(&mut self, at: u64) -> physics::Snapshot {
        let body = self.body.as_mut().expect("a moving body");
        match self
            .physics
            .as_ref()
            .expect("a moving body")
            .send(Request::LidarFlushSnapshot(at))
        {
            Reply::Snapshot(snap) => {
                body.observe(&snap);
                snap
            }
            _ => unreachable!(),
        }
    }

    /// Keep the physics thread's samples for a recording.
    pub(crate) fn record(&mut self) {
        self.physics
            .as_ref()
            .expect("a moving body")
            .send(Request::Record);
    }

    /// One IMU sample of the current span.
    pub(crate) fn imu(&self) -> Option<ImuSample> {
        match self.physics.as_ref()?.send(Request::Imu) {
            Reply::Imu(sample) => Some(sample),
            _ => unreachable!(),
        }
    }

    /// Note what the IMU's chip says it makes late itself (`own`, seconds,
    /// gyroscope then accelerometer), before the samples it is given. A line to
    /// tell, once, when that is already more than the description's latency.
    pub(crate) fn imu_latency(&mut self, own: &Value) -> Option<String> {
        let sensors = &self.robot.model.sensors;
        let total = sensors.iter().find(|s| s.imu.is_some())?.latency;
        let Value::Numbers(own) = own else {
            return None;
        };
        let own: [f64; 2] = own.as_slice().try_into().ok()?;
        if total == [0.0; 2] {
            return None;
        }
        if let Some(physics) = self.physics.as_ref().filter(|_| own != self.chip_latency) {
            physics.send(Request::ImuLatency(own));
            self.chip_latency = own;
        }
        let over = (0..2).find(|&i| total[i] > 0.0 && own[i] > total[i])?;
        if std::mem::replace(&mut self.latency_warned, true) {
            return None;
        }
        Some(format!(
            "The inertial chip's own filter makes the {} late by {:.1} ms, more than the {:.1} ms the robot's description declares. No delay is added.",
            ["turning rate", "acceleration"][over],
            own[over] * 1e3,
            total[over] * 1e3
        ))
    }

    /// The finished half of the row that observers read, once a span.
    pub(crate) fn take_live(&mut self) -> Option<latest_io::RobotLiveV1> {
        self.body.as_mut()?.live.take()
    }

    /// The physics samples behind the latest row, while recording.
    pub(crate) fn take_captured(&mut self) -> Option<Box<physics::Captured>> {
        self.body.as_mut()?.captured.take()
    }
}

/// The motors' sense with the wheels at `wheels` and the other outputs as they
/// stand.
fn sample_motors(
    feedback: &mut motors::Feedback,
    out: &dyn Outputs,
    wheels: [f64; 2],
    load: motors::Load,
    changes: &mut Readings,
) {
    let drive = motors::Drive {
        wheels,
        cleaning: out.cleaning(),
        fan_powered: out.fan_powered(),
    };
    let Some(sampled) = feedback.sample(&drive, &load) else {
        return;
    };
    changes.push(Change::MotorSense(sampled.sense));
    changes.extend(sampled.tach.map(Change::Tach));
}
