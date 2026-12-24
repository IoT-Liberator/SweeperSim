// SPDX-License-Identifier: Apache-2.0
//! What a viewer reads of one session while it runs: the true state, the
//! contact forces step by step, the soft bodies' skin and the robot's live
//! values. The simulation writes without waiting; any thread reads at any time.

use super::{
    latest_io::{self, RobotLiveV1},
    physics_history::{History, PhysicsV1},
    soft_skin,
    true_pose::{self, TruthV1},
};
use std::sync::{Arc, OnceLock};

#[derive(Default)]
pub struct Readouts {
    pub(crate) truth: Arc<true_pose::Slot>,
    pub(crate) history: History,
    pub(crate) skin: soft_skin::Slot,
    pub(crate) live: latest_io::Slot,
}

impl Readouts {
    /// The latest true state.
    pub fn truth(&self) -> Option<TruthV1> {
        self.truth.read()
    }

    /// The latest inputs and outputs of the robot; none for an MCU alone.
    pub fn live(&self) -> Option<RobotLiveV1> {
        self.live.read()
    }

    /// The physics steps after the cursor (`run`, `after`), each with its
    /// contact forces, as `sweepersim_native_physics_v1` describes: how many
    /// rows were copied and how many were lost before the first.
    pub fn forces(&self, run: u32, after: u64, capacity: usize, copy: impl FnMut(usize, PhysicsV1)) -> (usize, u64) {
        self.history.read(run, after, capacity, copy)
    }

    /// The soft bodies' triangles of the step (`run`, `epoch`), as
    /// `sweepersim_native_soft_v1` describes.
    pub fn soft_skin(&self, run: u32, epoch: u32, out: &mut [f32]) -> i32 {
        if run == 0 {
            return -1;
        }
        self.skin.read(run, epoch, out)
    }
}

/// The readouts of the program's own session, which the C readers show: a
/// robot's, and the MCU bench's. The two show one true state, that of the run
/// that began last.
pub(crate) fn application(bench: bool) -> Arc<Readouts> {
    static APPLICATION: OnceLock<[Arc<Readouts>; 2]> = OnceLock::new();
    let both = APPLICATION.get_or_init(|| {
        let robot = Readouts::default();
        let bench = Readouts { truth: robot.truth.clone(), ..Readouts::default() };
        [Arc::new(robot), Arc::new(bench)]
    });
    both[usize::from(bench)].clone()
}
