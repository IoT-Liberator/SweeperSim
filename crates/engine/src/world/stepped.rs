// SPDX-License-Identifier: Apache-2.0
//! The body stepped at fixed times by its caller, for firmware that reads
//! measurements instead of watching pins: each call takes the drive that holds
//! from the previous moment, and what is timed (the station's events, the
//! receivers' pulses, the tachometer's edges, presses that end) happens at its
//! own tick in between. The body moves by the same rule as under [`World::step`].

use super::{sample_motors, Change, Outputs, Readings, Surveyed, World};
use crate::{
    physics::{self, PhysicsHandle, Reply, Request, Signal, TickReply},
    sensors::motors,
};

/// What happened beside a tick, each change with its moment.
pub(crate) type Timed = Vec<(u64, Change)>;

fn at(tick: u64, changes: Readings, timed: &mut Timed) {
    timed.extend(changes.into_iter().map(|change| (tick, change)));
}

impl World {
    /// Stand in `room` from time zero, with the pack at `charge` when given,
    /// and take the first span with everything off.
    pub(crate) fn open(
        &mut self,
        room: Surveyed,
        charge: Option<f64>,
        record: bool,
        out: &dyn Outputs,
    ) -> (Box<TickReply>, Timed) {
        let mut timed = Timed::new();
        self.motors
            .sample(&motors::Drive::default(), &motors::Load::default());
        self.fit_battery();
        let mut changes = Readings::new();
        if let Some(charging) = &mut self.charging {
            if let Some(soc) = charge {
                charging.battery.soc = soc;
            }
        }
        self.integrate_charging(0, 0., out, &mut changes);
        if let Some(charging) = &mut self.charging {
            charging.place(room.scan.dock.as_ref());
        }
        self.integrate_charging(0, 0., out, &mut changes);
        at(0, changes, &mut timed);
        let physics = self.physics.get_or_insert_with(|| {
            let readouts = self.readouts.get_or_insert_default().clone();
            PhysicsHandle::with_robot(self.robot.clone(), readouts, false)
        });
        if record {
            physics.send(Request::Record);
        }
        physics.send(Request::LoadLidar(Box::new(room.scan)));
        physics.send(Request::SetEdge(room.edge));
        let Reply::ContactUpdate(events) = physics.send(Request::ContactUpdate(0)) else {
            unreachable!()
        };
        physics.send(Request::LidarClearDelta);
        self.room = true;
        self.expect(events);
        self.until(0, out, &mut timed);
        // The physics grid starts at time zero with the motors off; this first
        // span also gives the measurements of the first moment.
        self.mean = Default::default();
        self.mean.boundary(0, [0.; 2]);
        self.seen_at = 0;
        let reply = self.physics_tick(0, [0.; 2], out, true);
        self.take_span(0, [0.; 2], out, &mut timed);
        self.until(0, out, &mut timed);
        (reply, timed)
    }

    /// Bring the body to `now`, under the drive that `out` has held since the
    /// previous call. A physics span starts there when `now` is on the grid.
    pub(crate) fn tick(
        &mut self,
        now: u64,
        out: &dyn Outputs,
        imu: bool,
    ) -> (Box<TickReply>, Timed) {
        let mut timed = Timed::new();
        let sampled = out.wheels();
        self.mean.sample(self.seen_at, sampled);
        self.seen_at = now;
        let boundary = now % physics::SPAN == 0;
        self.until(now, out, &mut timed);
        let mut duty = sampled;
        if boundary {
            // Integrate the elapsed load first: the span takes this voltage.
            let mut changes = Readings::new();
            self.integrate_charging(now, self.motors.load_ma, out, &mut changes);
            at(now, changes, &mut timed);
            duty = self.mean.boundary(now, sampled).mean.unwrap_or(sampled);
            let supply = self.span_supply(duty, out);
            self.physics
                .as_ref()
                .expect("an open world")
                .send(Request::Supply(supply));
        }
        let mut reply = self.physics_tick(now, duty, out, imu);
        // The row tells the command at its tick, as under `step`; the mean
        // is what the span is driven with.
        if let Some(row) = &mut reply.live {
            row.duty = sampled;
        }
        if boundary {
            self.take_span(now, duty, out, &mut timed);
        }
        (reply, timed)
    }

    fn physics_tick(
        &mut self,
        now: u64,
        duty: [f64; 2],
        out: &dyn Outputs,
        imu: bool,
    ) -> Box<TickReply> {
        let physics = self.physics.as_ref().expect("an open world");
        let (brushes, fan) = (out.brushes_driven(), out.fan_driven());
        let request = Request::Tick {
            now,
            duty,
            brushes,
            fan,
            imu,
        };
        match physics.send(request) {
            Reply::Tick(reply) => reply,
            _ => unreachable!("the physics thread answers Tick with Tick"),
        }
    }

    /// Take what the span that starts at `now` computed.
    fn take_span(&mut self, now: u64, duty: [f64; 2], out: &dyn Outputs, timed: &mut Timed) {
        let physics = self.physics.as_ref().expect("an open world");
        let Reply::Board(step) = physics.send(Request::TakeBoard) else {
            unreachable!("the physics thread answers TakeBoard with Board")
        };
        self.switches.lifted = step.wheel_drop;
        self.wall = step.wall;
        let pack_v = self.charging.as_ref().map(|c| c.battery.terminal_v);
        let load = motors::Load {
            winding_a: step.winding_a,
            pack_v,
            brush_contact: step.brush_contact,
        };
        let mut changes = Readings::new();
        sample_motors(&mut self.motors, out, duty, load, &mut changes);
        self.integrate_charging(now, self.motors.load_ma, out, &mut changes);
        at(now, changes, timed);
        self.expect(step.events);
    }

    /// Keep the station's and the cap's events for their ticks.
    fn expect(&mut self, events: impl IntoIterator<Item = physics::Event>) {
        self.ahead.extend(events.into_iter().filter(|e| {
            matches!(
                e.signal,
                Signal::Dock { .. } | Signal::DockIr { .. } | Signal::Cap { .. }
            )
        }));
        self.ahead.make_contiguous().sort_by_key(|e| e.tick);
    }

    /// Everything timed through `now`, each at its own tick: the station's
    /// events, the receivers' pulses, the tachometer's edges and the presses
    /// that end.
    pub(crate) fn until(&mut self, now: u64, out: &dyn Outputs, timed: &mut Timed) {
        loop {
            let event = self.ahead.front().map(|e| e.tick);
            let pulse = self.charging.as_ref().and_then(|c| c.ir.next);
            let releases = [
                self.switches.next_cap_release(),
                self.switches.next_key_release(),
            ];
            let next = [event, pulse, self.motors.tach_due()]
                .into_iter()
                .chain(releases);
            let Some(tick) = next.flatten().min().filter(|&t| t <= now) else {
                break;
            };
            let mut changes = Readings::new();
            if event == Some(tick) {
                let signal = self.ahead.pop_front().expect("peeked").signal;
                self.apply(tick, signal, out, &mut changes);
            }
            self.drive_receivers(tick, &mut changes);
            changes.extend(self.motors.tach(tick).map(Change::Tach));
            changes.extend(self.switches.advance(tick).into_iter().map(Change::Contact));
            at(tick, changes, timed);
        }
    }
}
