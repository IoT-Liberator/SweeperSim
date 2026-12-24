// SPDX-License-Identifier: Apache-2.0
//! What the `sweepersim-bench` program calls: the MCU alone behind the line
//! protocol and the other modes it dispatches to.

pub use crate::robot::{Robot, RULE as ROBOT_RULE};
use crate::bench::line_protocol;
use std::{
    ffi::{OsStr, OsString},
    io::{self, BufRead},
    path::PathBuf,
    sync::Arc,
};

/// How `--live` runs the chip.
pub struct Live {
    /// The raw flash image; `-` reads it from standard input, behind its length.
    pub image: PathBuf,
    pub ram_kib: u32,
    /// The lines put the Linux processor's bytes on the link themselves.
    pub external: bool,
    pub trace: bool,
}

/// The robot `--robot` in `args` names, else `env` (`SWEEPERSIM_ROBOT`),
/// else the first of the registry.
pub fn robot(args: &[OsString], env: Option<&OsStr>) -> Result<Arc<Robot>, String> {
    crate::robot::resolve(args, env).map(|selected| Arc::new(selected.robot))
}

/// `sweepersim-bench --live`: lines from standard input, replies to standard
/// output, until `quit` or the end of the input.
pub fn live(how: &Live, robot: Arc<Robot>) -> Result<(), String> {
    let chip = line_protocol::Chip {
        image: line_protocol::Image::File(how.image.clone()),
        ram_kib: how.ram_kib,
        external: how.external,
        trace: how.trace,
    };
    // The image may be read from standard input before the first line.
    let lines = std::iter::once_with(|| io::stdin().lock().lines()).flatten();
    line_protocol::run(chip, robot, lines, io::stdout())
}

/// `sweepersim-bench --allwinner-r16-native`.
pub fn allwinner_r16_native(robot: Arc<Robot>) -> Result<(), String> {
    crate::abi::native::cli(robot)
}

/// `sweepersim-bench --replay-duty`: false when the replay differs from the trace.
pub fn duty_replay(robot: Arc<Robot>) -> Result<bool, String> {
    crate::physics::duty_replay::cli(robot)
}
