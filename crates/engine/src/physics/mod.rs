// SPDX-License-Identifier: Apache-2.0
//! The `sweepersim-physics` worker owns the robot's 3D dynamics
//! ([`dynamics::Dynamics`], Rapier), the scene built from the floor plan and
//! the optional LiDAR model ([`lidar::Lidar`]). It returns measurements and
//! timestamped changes as data. The world and processor code apply them.
//!
//! Communication is a pair of bounded `mpsc` channels, and every request but
//! one blocks until the worker replies: no free-running clock, no copies of
//! the full map, deterministic ordering. [`Request::Ahead`] is not answered,
//! so that the body is integrated while the owner goes on.
//!
//! # Time and causality
//!
//! The worker advances in spans of [`SPAN`] board ticks (2.5 ms), one Rapier
//! step each. At a boundary `T` it integrates `[T, T + SPAN)` with the wheel
//! duties held constant. It timestamps changes within the span by linear
//! interpolation of the underlying quantities, such as wheel angle, bumper
//! displacement and floor range.
//!
//! For a board driven through pins, the world sends [`Request::Ahead`] shortly
//! before each boundary and [`Request::Step`] at it, and applies the returned
//! changes at their ticks. For a firmware
//! library, the world sends [`Request::Tick`] to sample the robot at a control
//! tick and to start a new span at a boundary. Measurements within a span,
//! including observations from [`Request::Observe`], are interpolated to the
//! requested instant.

pub(crate) mod disturbances;
pub(crate) mod duty_replay;
pub(crate) mod dynamics;
mod late;
use late::{Late, Moment};
pub(crate) mod soft;
use crate::{
    description,
    observe::latest_io,
    observe::true_pose,
    observe::{physics_history as history, readouts::Readouts},
    scene::grid_boxes,
    sensors::imu,
    sensors::lidar,
    tick,
};
use std::sync::mpsc;
use std::thread::{self, JoinHandle};

mod protocol;
mod readings;
mod room;
mod spare;
mod step_events;
mod worker;
#[cfg(test)]
pub(crate) use spare::{COLD as COLD_BODIES, SPARE};
mod requests;
mod views;
pub use protocol::*;
use readings::*;
pub use worker::*;

/// Ticks per physics step: 2.5 ms.
pub const SPAN: u64 = tick::PER_MS * 5 / 2;
const _: () = assert!(SPAN as f64 == dynamics::DT * tick::PER_SECOND as f64);
/// The physics clock's rate.
pub(crate) const SPANS_PER_SECOND: u64 = tick::PER_SECOND / SPAN;

/// Spans that lie wholly before `ns` of virtual time.
pub(crate) fn spans_at(ns: u64) -> u64 {
    ns / tick::ns(SPAN)
}
/// Steps of zero duty (one second) the robot gets to settle on the floor
/// before time starts: it was standing there before the board powered up.
const SETTLE: usize = 400;
/// Coulomb coefficient of walls against the shell (estimate: plastic on
/// painted plaster). The robot model gives none for the shell.
pub(crate) const WALL_FRICTION: f64 = 0.5;
/// How far a lifted robot is held above where it stood, m.
const LIFT_HEIGHT: f64 = 0.12;
/// Half width of the band around the centre line where a contact closes
/// both bumper switches, m.
const CENTRE_BAND: f64 = 0.010;

#[cfg(test)]
mod wall_tests;

// ── public handle (lives on the MCU thread) ─────────────────────────

pub struct PhysicsHandle {
    tx: mpsc::SyncSender<Request>,
    rx: mpsc::Receiver<Reply>,
    join: Option<JoinHandle<()>>,
}

impl PhysicsHandle {
    #[cfg(test)]
    pub fn new() -> Self {
        Self::with_robot(description::s50().clone(), Default::default(), false)
    }

    pub(crate) fn with_robot(
        robot: std::sync::Arc<description::Robot>,
        readouts: std::sync::Arc<Readouts>,
        bench: bool,
    ) -> Self {
        // Room for the one request that is not answered: its sender goes on.
        let (req_tx, req_rx) = mpsc::sync_channel::<Request>(1);
        let (rep_tx, rep_rx) = mpsc::sync_channel::<Reply>(0);
        let waiting = spare::SPARE.take_or_spawn(&robot.model);
        let model = robot.model.clone();
        let join = waiting.run(spare::Run {
            robot,
            readouts,
            bench,
            requests: req_rx,
            replies: rep_tx,
        });
        if crate::warmup::enabled() {
            spare::SPARE.prepare(model);
        }

        Self {
            tx: req_tx,
            rx: rep_rx,
            join: Some(join),
        }
    }

    /// Send the one request that is not answered, [`Request::Ahead`], and go
    /// on without waiting.
    pub(crate) fn post(&self, req: Request) {
        debug_assert!(matches!(req, Request::Ahead { .. }));
        self.tx.send(req).expect("sweepersim-physics worker gone");
    }

    /// Send a request and block until the worker replies.
    pub fn send(&self, req: Request) -> Reply {
        self.tx.send(req).expect("sweepersim-physics worker gone");
        self.rx.recv().expect("sweepersim-physics worker gone")
    }

    /// Deterministic shutdown: waits for the worker to exit.
    pub fn shutdown(&mut self) {
        if self.join.is_some() {
            let _ = self.tx.send(Request::Shutdown);
            let _ = self.rx.recv();
            if let Some(h) = self.join.take() {
                let _ = h.join();
            }
        }
    }
}

impl Drop for PhysicsHandle {
    fn drop(&mut self) {
        self.shutdown();
    }
}

#[cfg(test)]
mod tests;
