// SPDX-License-Identifier: Apache-2.0
//! How the S50's emulated chips are run: what a session or a command line chose.

use crate::{observe::telemetry::Recorder, s50_board::ApSpeed, scene::grid_boxes::MagneticField};
use std::{
    path::PathBuf,
    sync::{Arc, Mutex},
};

#[derive(Default)]
pub(crate) struct Options {
    /// The scene as the chips' boards read it: a `lidar` command line.
    pub scene: String,
    /// The CPU emulator's library and the directory of its shim.
    pub unicorn: PathBuf,
    pub shim: PathBuf,
    /// The program that emulates the Linux processor; else found beside this one.
    pub worker: Option<PathBuf>,
    /// The processors run beside each other, not in turns.
    pub parallel: bool,
    /// Guest code per slice of the Linux processor.
    pub speed: ApSpeed,
    /// The phone app's "Map saving" on the robot's fresh data partition.
    pub map_saving: bool,
    /// Overrides the scene's magnetic field.
    pub magnetic_field_ut: Option<MagneticField>,
    /// Publish what the board's sensors read.
    pub board_view: bool,
    /// Trace the duty applied to each physics span.
    pub trace_duty: bool,
    /// Write what the Linux processor receives to this file, under this name of
    /// the scene.
    pub record_slam: Option<(PathBuf, String)>,
    pub robot_map: MapRequest,
    pub telemetry: Option<Recorder>,
}

/// What the apps' `robot-map` lines ask of a run while it goes: the robot's map
/// every so many virtual seconds, or no more. Gone with those lines.
#[derive(Clone, Default)]
pub(crate) struct MapRequest(Arc<Mutex<Option<Option<f64>>>>);

impl MapRequest {
    pub(crate) fn ask(&self, period: Option<f64>) {
        *self.0.lock().unwrap_or_else(|e| e.into_inner()) = Some(period);
    }

    /// What was asked since the last look.
    pub(crate) fn take(&self) -> Option<Option<f64>> {
        self.0.lock().unwrap_or_else(|e| e.into_inner()).take()
    }
}
