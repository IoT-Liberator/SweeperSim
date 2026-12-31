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
use std::sync::Arc;

#[derive(Default)]
pub struct Readouts {
    pub(crate) truth: Arc<true_pose::Slot>,
    pub(crate) history: History,
    pub(crate) skin: soft_skin::Slot,
    pub(crate) live: latest_io::Slot,
    pub(crate) posted: crate::host::Posted,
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
    /// contact forces: how many
    /// rows were copied and how many were lost before the first.
    pub fn forces(
        &self,
        run: u32,
        after: u64,
        capacity: usize,
        copy: impl FnMut(usize, PhysicsV1),
    ) -> (usize, u64) {
        self.history.read(run, after, capacity, copy)
    }

    /// The soft bodies' triangles of the newest step, if published since the
    /// revision `after`.
    pub(crate) fn soft_skin_since(
        &self,
        after: u64,
        out: &mut [[f32; 10]],
    ) -> Option<crate::host::Taken> {
        let unchanged = crate::host::Taken {
            count: 0,
            next: after,
        };
        let revision = self.skin.revision();
        let Some(truth) = self.truth().filter(|_| revision != after) else {
            return Some(unchanged);
        };
        match self
            .skin
            .read(truth.run, truth.epoch, out.as_flattened_mut())
        {
            -2 => None,
            count if count < 0 => Some(unchanged),
            count => Some(crate::host::Taken {
                count: count as usize,
                next: revision,
            }),
        }
    }
}
