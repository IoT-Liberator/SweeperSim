// SPDX-License-Identifier: Apache-2.0
//! The board's command line, and the C readers of what a run publishes.
//!
//! Status of a reader: 0 = success, 1 = invalid input, 4 = nothing published
//! yet, -1 = panic.
use crate::robot_classes::roborock_s50::linux;
use std::{
    ffi::{c_char, c_int, c_void, CStr},
    io::{self, BufRead, Read, Write},
    panic::{catch_unwind, AssertUnwindSafe},
    path::{Path, PathBuf},
    ptr,
    sync::mpsc,
};

mod arguments;
mod readers;
mod board_run;
mod lines;
mod cli;
// The unit tests call the exports by name.
#[cfg(test)]
use readers::*;
use arguments::*;
pub(crate) use cli::*;
use board_run::BoardRun;
use crate::scene::json::*;

pub(crate) const MAX_SCENE: usize = 16 * 1024 * 1024;
const MAX_COMMAND: usize = 4096;
const QUEUE_CAPACITY: usize = 256;
const MAX_PATH: usize = 4096;
const OK: c_int = 0;
const ERROR: c_int = 1;
const PANIC: c_int = -1;
const NO_SNAPSHOT: c_int = 4;

type OutputFn = unsafe extern "C" fn(*mut c_void, *const u8, usize);

pub(crate) fn scene_command(value: &str) -> Result<String, String> {
    if value.len() > MAX_SCENE {
        return Err(format!("scene command exceeds {MAX_SCENE} bytes"));
    }
    let line = command_line(value)?;
    if line.split_ascii_whitespace().next() != Some("lidar") {
        return Err("scene command must start with lidar".into());
    }
    Ok(line.to_owned())
}

#[cfg(test)]
mod tests;
