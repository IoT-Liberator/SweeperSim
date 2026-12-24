// SPDX-License-Identifier: Apache-2.0
//! Native runtime ABI v1. A session belongs to its creator. Run synchronously
//! on a worker thread; send may be called concurrently, including from output.
//! Stop producers and join the run thread before freeing the session exactly
//! once. All input pointers must remain readable for the duration of the call.
//! Output bytes are borrowed only until the callback returns. The callback
//! must not unwind, free the session, or retain the byte pointer.
//!
//! Status: 0 = success, 1 = invalid input or runtime error, 2 = busy/full
//! (retry send without discarding the command), 3 = closed, -1 = panic.
use crate::{robot_classes::roborock_s50::linux, bench::line_protocol, library_runner, FLASH_SIZE};
use std::{
    collections::VecDeque,
    ffi::{c_char, c_int, c_void, CStr},
    fs::File,
    io::{self, BufRead, Read, Write},
    panic::{catch_unwind, AssertUnwindSafe},
    path::{Path, PathBuf},
    ptr,
    sync::{mpsc, Condvar, Mutex},
};

mod session;
mod arguments;
mod catalog;
mod lifecycle;
mod run;
mod readers;
mod board_run;
mod lines;
mod cli;
use session::*;
// The unit tests call the exports by name.
#[cfg(test)]
use {lifecycle::*, readers::*};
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
const BUSY: c_int = 2;
const CLOSED: c_int = 3;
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
