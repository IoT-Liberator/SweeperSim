// SPDX-License-Identifier: Apache-2.0
//! Persistent `sweepersim-physics` worker thread. Owns the robot's 3D rigid-body
//! dynamics ([`dynamics::Dynamics`], Rapier), the static scene built from
//! the floor plan, and optionally the LiDAR's optical model
//! ([`lidar::Lidar`]). It never calls `s50_stm32`: everything the MCU should
//! see comes back as plain data for the MCU thread to commit.
//!
//! Communication is a bounded (capacity-0) synchronous `mpsc` channel pair,
//! so every request blocks until the worker replies: no free-running clock,
//! no copies of the full map, deterministic ordering.
//!
//! # Time and causality
//!
//! The dynamics advances in spans of [`SPAN`] board ticks (2.5 ms), one
//! Rapier step each, on a grid fixed by the first step. At a boundary `T`
//! the MCU thread reads the bridge duties and sends [`Request::Step`]; the
//! worker integrates `[T, T + SPAN)` with those duties held and returns
//! every input change of that span with its own tick, `T <= tick < T +
//! SPAN`. The MCU thread queues them and applies each at its tick. A change
//! is stamped with the tick in which it happens, found by interpolating
//! the quantity behind it (wheel angle, shell displacement, floor range)
//! linearly over the span, as the integrator moves the bodies.
//!
//! Observations at an instant inside a span (`Observe`, `Snapshot`,
//! `LidarFlush`) see the robot interpolated to that instant, never the end
//! of the span the worker has already computed.

pub(crate) mod disturbances;
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
pub(crate) mod duty_replay;
pub(crate) mod dynamics;
pub(crate) mod soft;
use crate::{
    sensors::imu,
    sensors::lidar,
    observe::physics_history as history,
    robot,
    observe::latest_io,
    scene::grid_boxes,
    observe::true_pose,
};
use std::sync::mpsc;
use std::thread::{self, JoinHandle};

mod protocol;
mod readings;
mod worker;
mod world;
mod views;
mod requests;
pub use protocol::*;
use readings::*;
pub use worker::*;

/// Board ticks per physics step: 2.5 ms of the 72 MHz clock.
pub const SPAN: u64 = super::MS * 5 / 2;
const _: () = assert!(SPAN as f64 == dynamics::DT * 72e6);
/// Steps of zero duty (one second) the robot gets to settle on the floor
/// before time starts: it was standing there before the board powered up.
const SETTLE: usize = 400;
/// Coulomb coefficient of walls against the shell (estimate: plastic on
/// painted plaster). The robot model gives none for the shell.
const WALL_FRICTION: f64 = 0.5;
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
        Self::with_source(false)
    }

    pub(crate) fn with_source(bench: bool) -> Self {
        Self::with_robot(std::sync::Arc::new(robot::active().clone()), bench)
    }

    pub(crate) fn with_robot(robot: std::sync::Arc<robot::Robot>, bench: bool) -> Self {
        let (req_tx, req_rx) = mpsc::sync_channel::<Request>(0);
        let (rep_tx, rep_rx) = mpsc::sync_channel::<Reply>(0);

        let join = thread::Builder::new()
            .name("sweepersim-physics".into())
            .spawn(move || {
                let mut worker = Worker::with_model(&robot.model);
                worker.cleaning = robot.motor_feedback.as_ref().and_then(|m| m.cleaning);
                worker.truth = true_pose::Writer::begin();
                let ring = if bench { &history::BENCH_HISTORY } else { &history::ROBOT_HISTORY };
                worker.viewer = Some(Viewer::new(
                    ring, crate::observe::soft_skin::slot(bench), worker.truth.identity().0,
                    (!bench).then_some(&latest_io::ROBOT),
                ));
                loop {
                    let Ok(req) = req_rx.recv() else { break };
                    let shutdown = matches!(req, Request::Shutdown);
                    let _ = rep_tx.send(worker.handle(req));
                    if shutdown {
                        break;
                    }
                }
            })
            .expect("failed to spawn sweepersim-physics thread");

        Self {
            tx: req_tx,
            rx: rep_rx,
            join: Some(join),
        }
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
