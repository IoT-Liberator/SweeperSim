// SPDX-License-Identifier: Apache-2.0
//! Read-only outputs of a run: what a viewer or a recording may see, and
//! nothing that feeds back into it.

pub mod latest_io;
pub mod physics_history;
pub mod readouts;
pub(crate) mod soft_skin;
pub(crate) mod telemetry;
pub mod true_pose;
