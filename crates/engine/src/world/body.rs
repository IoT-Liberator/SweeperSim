// SPDX-License-Identifier: Apache-2.0
//! The body in motion.
//!
//! At each 2.5 ms boundary the physics worker integrates the span that starts
//! there with the duties held, which are the time-weighted means of the drive
//! outputs over the span that ended at that boundary (see
//! [`super::duty_mean::DutyMean`]): a pulse shorter than a span acts through its
//! length, wherever it falls, and the actuation stays one span behind the
//! electronics. Every input change it returns carries its own tick
//! inside that span; the queue applies it exactly at that tick, the owner of
//! the world making that tick a deadline.

use super::{sample_motors, Change, Outputs, Readings, World};
use crate::{
    observe::latest_io,
    physics::{self, Reply, Request, Signal},
    sensors::motors,
};
use std::collections::VecDeque;

/// What a test records of each span of a body in motion.
#[cfg(test)]
pub(crate) trait SpanWatch: Send {
    /// The boundary at `now`, with how often the duty changed over the span
    /// that ends there and its mean.
    fn boundary(&mut self, now: u64, changes: u32, mean: [f64; 2]);
    /// The span that starts at `now`: its duty, the pose it leaves and its
    /// supply.
    fn span(&mut self, now: u64, duty: [f64; 2], pose: [f64; 3], supply_v: Option<f64>);
}

pub(crate) struct Motion {
    /// Next physics boundary, and the first one: the span grid.
    pub(crate) next: Option<u64>,
    pub(crate) started: Option<u64>,
    /// Input changes computed ahead, in tick order, not yet applied. This
    /// is state: it outlives the end of any interval.
    pub(crate) pending: VecDeque<physics::Event>,
    /// Duties applied over the current span: the means of the previous one.
    pub(crate) duty: [f64; 2],

    #[cfg(test)]
    pub(crate) watch: Option<Box<dyn SpanWatch>>,
    /// Rim speeds at the latest snapshot, m/s.
    pub(crate) wheels: [f64; 2],
    /// The stair edge of the room.
    pub(crate) edge: Option<[f64; 4]>,
    /// Only the mechanical half is known when the step returns. Its reader
    /// finishes it after applying all changes due at this tick.
    pub(super) live: Option<latest_io::RobotLiveV1>,
    pub(super) captured: Option<Box<physics::Captured>>,
}

impl Motion {
    /// A body whose first span starts at `now`.
    pub(super) fn new(now: u64) -> Self {
        Self {
            next: Some(now),
            started: None,
            pending: Default::default(),
            duty: Default::default(),

            #[cfg(test)]
            watch: None,
            wheels: Default::default(),
            edge: None,
            live: None,
            captured: None,
        }
    }

    /// Go on as `old`, whose electronics restarted.
    pub(super) fn take_over(&mut self, old: Self) {
        self.wheels = old.wheels;
        self.next = old.next;
        self.started = old.started;
        self.edge = old.edge;
        #[cfg(test)]
        {
            self.watch = old.watch;
        }
    }

    /// Queue input changes, keeping tick order; changes at the same tick
    /// keep the order they arrived in.
    pub(crate) fn queue(&mut self, events: impl IntoIterator<Item = physics::Event>) {
        self.pending.extend(events);
        self.pending.make_contiguous().sort_by_key(|e| e.tick);
    }

    /// Take the rim speeds from a worker snapshot.
    pub(crate) fn observe(&mut self, snap: &physics::Snapshot) {
        self.wheels = snap.wheels;
    }
}

impl World {
    /// Apply the queued input changes due at `now`.
    pub(super) fn deliver(&mut self, now: u64, out: &dyn Outputs, changes: &mut Readings) {
        while let Some(body) = &mut self.body {
            let Some(event) = body.pending.front().copied().filter(|e| e.tick <= now) else {
                break;
            };
            // The owner reaches every queued tick as a deadline.
            debug_assert_eq!(event.tick, now, "input change applied late");
            body.pending.pop_front();
            self.apply(now, event.signal, out, changes);
        }
        // At a span boundary the step may still supply visibility for this tick.
        let running = self
            .body
            .as_ref()
            .is_some_and(|b| b.next.is_some_and(|t| t > now));
        if running {
            self.drive_receivers(now, changes);
        }
    }

    /// The dock receivers' outputs that changed by `now`.
    pub(super) fn drive_receivers(&mut self, now: u64, changes: &mut Readings) {
        if let Some(charging) = &mut self.charging {
            for (side, level) in charging.ir.drive(now).into_iter().enumerate() {
                changes.extend(level.map(|high| Change::Receiver { side, high }));
            }
        }
    }

    /// What one signal of the physics does to the parts, at its tick.
    pub(super) fn apply(
        &mut self,
        now: u64,
        signal: Signal,
        out: &dyn Outputs,
        changes: &mut Readings,
    ) {
        match signal {
            Signal::Encoder { wheel, high } => changes.push(Change::Encoder { wheel, high }),
            Signal::Drop { side, lifted } => {
                changes.push(Change::Contact(self.switches.wheel(side, lifted)))
            }
            Signal::Cap { pressed } => {
                changes.push(Change::CapPressed(pressed));
                changes.push(Change::Contact(self.switches.compression(pressed)));
            }
            Signal::Part { part, fitted } => {
                changes.push(Change::Contact(self.switches.fit(part, fitted)))
            }
            Signal::Bumper { side, closed } => changes.push(Change::Bumper { side, closed }),
            Signal::Floor { sensor, missing } => changes.push(Change::Floor { sensor, missing }),
            Signal::Wall { level } => changes.push(Change::Wall { level }),
            Signal::Dock { seated, masks } => {
                if let Some(charging) = &mut self.charging {
                    charging.seated = seated;
                    charging.ir.receive(masks);
                }
                self.integrate_charging(now, self.motors.load_ma, out, changes);
            }
            Signal::DockIr { masks } => {
                if let Some(charging) = &mut self.charging {
                    charging.ir.receive(masks);
                }
            }
        }
    }

    pub(super) fn advance(&mut self, now: u64, out: &dyn Outputs, changes: &mut Readings) {
        self.deliver(now, out, changes);
        let Some(body) = &mut self.body else { return };
        // The drive outputs have no write hook: look at them at every stop,
        // for the mean over the span.
        let sampled = out.wheels();
        self.mean.sample(now, sampled);
        changes.extend(self.motors.tach(now).map(Change::Tach));
        let start = *body.started.get_or_insert(now);
        if body.next.is_some_and(|t| t > now) {
            return;
        }
        // The deadlines keep every boundary on the grid of the first one.
        assert_eq!(
            (now - start) % physics::SPAN,
            0,
            "physics boundary off its grid"
        );
        body.next = Some(now + physics::SPAN);
        let load = self.motors.load_ma;
        // Integrate the elapsed load first. The next span consumes this
        // terminal voltage, never an observer's last velocity snapshot.
        self.integrate_charging(now, load, out, changes);
        changes.push(Change::Span);
        // The span that starts here is driven with the mean duty over the
        // span that ends here, which is the one known: the physics runs a
        // span ahead. The first boundary has no span before it and takes the
        // duty it finds.
        let window = self.mean.boundary(now, sampled);
        let duty = window.mean.unwrap_or(sampled);
        #[cfg(test)]
        if let Some(watch) = self.body.as_mut().and_then(|body| body.watch.as_mut()) {
            watch.boundary(now, window.changes, duty);
        }
        let (brushes, fan) = (out.brushes_driven(), out.fan_driven());
        let supply_v = self.span_supply(duty, out);
        let Some(body) = &mut self.body else { return };
        let physics = self.physics.as_ref().expect("a moving body");
        let Reply::Step(step) = physics.send(Request::Step {
            supply_v,
            now,
            duty,
            brushes,
            fan,
        }) else {
            unreachable!()
        };
        body.duty = duty;
        let pack_v = self.charging.as_ref().map(|c| c.battery.terminal_v);
        let load = motors::Load {
            winding_a: step.winding_a,
            pack_v,
            brush_contact: step.brush_contact,
        };
        sample_motors(&mut self.motors, out, duty, load, changes);
        let load = self.motors.load_ma;
        body.captured = step.captured;
        body.live = step.live.map(|mut row| {
            // The electrical command at this tick. The time-weighted duty
            // applied to the dynamics belongs to the last span.
            row.duty = sampled;
            row
        });
        body.queue(step.events);
        #[cfg(test)]
        if let Some(watch) = &mut body.watch {
            let Reply::Pose(pose) = physics.send(Request::Pose) else {
                unreachable!()
            };
            watch.span(now, duty, pose, supply_v);
        }
        // New loads cause immediate sag, without integrating time twice.
        self.integrate_charging(now, load, out, changes);
        // Changes stamped with this very tick apply now.
        self.deliver(now, out, changes);
    }
}
