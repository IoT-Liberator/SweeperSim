// SPDX-License-Identifier: Apache-2.0
//! The body stepped at fixed times by its caller, for firmware that reads
//! measurements instead of watching pins: each call takes the drive that holds
//! from the previous moment, and the station's changes computed ahead happen at
//! their own ticks in between.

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
        &mut self, room: Surveyed, charge: Option<f64>, record: bool, out: &dyn Outputs,
    ) -> (Box<TickReply>, Timed) {
        let mut timed = Timed::new();
        self.motors.sample(&motors::Drive::default(), &motors::Load::default());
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
        let physics = self.physics.get_or_insert_with(|| PhysicsHandle::with_robot(self.robot.clone(), false));
        if record {
            physics.send(Request::Record);
        }
        physics.send(Request::LoadLidar(Box::new(room.scan)));
        physics.send(Request::SetEdge(room.edge));
        let Reply::ContactUpdate(events) = physics.send(Request::ContactUpdate(0)) else { unreachable!() };
        physics.send(Request::LidarClearDelta);
        self.room = true;
        self.expect(events);
        self.station_until(0, out, &mut timed);
        // The physics grid starts at time zero with the motors off; this first
        // span also gives the measurements of the first moment.
        let reply = self.physics_tick(0, out, true);
        self.take_span(0, out, &mut timed);
        self.station_until(0, out, &mut timed);
        (reply, timed)
    }

    /// Bring the body to `now` under `out`'s drive. A physics span starts
    /// there when `now` is on the grid.
    pub(crate) fn tick(&mut self, now: u64, out: &dyn Outputs, imu: bool) -> (Box<TickReply>, Timed) {
        let mut timed = Timed::new();
        let boundary = now % physics::SPAN == 0;
        self.station_until(now, out, &mut timed);
        if boundary {
            // Integrate the elapsed load first: the span takes this voltage.
            let mut changes = Readings::new();
            self.integrate_charging(now, self.motors.load_ma, out, &mut changes);
            at(now, changes, &mut timed);
            let supply = self.supply_v();
            self.physics.as_ref().expect("an open world").send(Request::Supply(supply));
        }
        let reply = self.physics_tick(now, out, imu);
        if boundary {
            self.take_span(now, out, &mut timed);
        }
        (reply, timed)
    }

    fn physics_tick(&mut self, now: u64, out: &dyn Outputs, imu: bool) -> Box<TickReply> {
        let physics = self.physics.as_ref().expect("an open world");
        let request = Request::Tick { now, duty: out.wheels(), illuminated: out.emitters_lit(), imu };
        match physics.send(request) {
            Reply::Tick(reply) => reply,
            _ => unreachable!("the physics thread answers Tick with Tick"),
        }
    }

    /// Take what the span that starts at `now` computed.
    fn take_span(&mut self, now: u64, out: &dyn Outputs, timed: &mut Timed) {
        let physics = self.physics.as_ref().expect("an open world");
        let Reply::Board(step) = physics.send(Request::TakeBoard) else {
            unreachable!("the physics thread answers TakeBoard with Board")
        };
        self.switches.lifted = step.wheel_drop;
        self.wall = step.wall;
        let pack_v = self.charging.as_ref().map(|c| c.battery.terminal_v);
        let load = motors::Load { winding_a: step.winding_a, pack_v, brush_contact: step.brush_contact };
        let mut changes = Readings::new();
        sample_motors(&mut self.motors, out, out.wheels(), load, &mut changes);
        self.integrate_charging(now, self.motors.load_ma, out, &mut changes);
        at(now, changes, timed);
        self.expect(step.events);
    }

    /// Keep the station's and the cap's events for their ticks.
    fn expect(&mut self, events: impl IntoIterator<Item = physics::Event>) {
        self.ahead.extend(events.into_iter().filter(|e| {
            matches!(e.signal, Signal::Dock { .. } | Signal::DockIr { .. } | Signal::Cap { .. })
        }));
        self.ahead.make_contiguous().sort_by_key(|e| e.tick);
    }

    /// Apply the station's events and the receivers' pulses through `now`,
    /// each at its own tick.
    pub(crate) fn station_until(&mut self, now: u64, out: &dyn Outputs, timed: &mut Timed) {
        loop {
            let event = self.ahead.front().map(|e| e.tick).filter(|&t| t <= now);
            let pulse = self.charging.as_ref().and_then(|c| c.ir.next).filter(|&t| t <= now);
            let Some(tick) = event.into_iter().chain(pulse).min() else { break };
            let mut changes = Readings::new();
            if event == Some(tick) {
                let signal = self.ahead.pop_front().expect("peeked").signal;
                self.apply(tick, signal, out, &mut changes);
            }
            self.drive_receivers(tick, &mut changes);
            at(tick, changes, timed);
        }
    }
}
