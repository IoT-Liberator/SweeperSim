// SPDX-License-Identifier: Apache-2.0
//! How a board's emulated chips are run: what a session or a command line chose.

use crate::{processor::allwinner_r16::ApSpeed, scene::geometry_files::MagneticField};
use std::path::PathBuf;

#[derive(Default)]
pub(crate) struct BoardRun {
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
    /// Write what the Linux processor receives to this file, under this name of
    /// the scene.
    pub record_slam: Option<(PathBuf, String)>,
    /// The MCU alone: nothing stands in for the Linux processor on its link.
    pub without_stand_in: bool,
    /// The Linux chip's ID file, in place of the one beside its image.
    pub chip_id_file: Option<PathBuf>,
}
