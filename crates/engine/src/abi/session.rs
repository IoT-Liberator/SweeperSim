// SPDX-License-Identifier: Apache-2.0
//! Open, command, read and close: a session as an app drives it through C,
//! documented in `session.h`. The catalog is in `catalog.rs`.

use sweepersim_error::Error;
use super::{
    asked::{self, Command},
    WriteFn, FAILED, OK, PANIC,
};
use crate::{
    host::{AppSession, HostSettings, Recording, RunState, Taken},
    session::*,
};
use serde_json::{json, Value};
use std::{
    ffi::{c_char, c_int, c_void, CStr},
    fs::File,
    io::BufWriter,
    panic::{catch_unwind, AssertUnwindSafe},
    ptr,
};

const READ_POSES: u32 = 2;
const READ_TRAIL: u32 = 3;
const READ_SIGNALS: u32 = 4;
const READ_MARKS: u32 = 5;
const READ_PINS: u32 = 6;
const READ_CONSOLE: u32 = 7;
const READ_NAMES: u32 = 8;
const READ_TRUTH: u32 = 9;
const READ_LIVE: u32 = 10;
const READ_PHYSICS: u32 = 11;
const READ_SOFT_SKIN: u32 = 12;
const READ_SCAN: u32 = 13;
const READ_ROBOT_MAP: u32 = 14;
const READ_ROBOT_PATH: u32 = 15;
const READ_PROGRESS: u32 = 16;
const READ_COUNTERS: u32 = 17;
const READ_MCU: u32 = 18;
const READ_REGISTERS: u32 = 19;
const READ_REPORTS: u32 = 20;
const READ_DERIVED: u32 = 21;
const READ_CLOUD: u32 = 22;
const PANICKED: &str = "the engine panicked";

/// # Safety
/// `text` is null or a NUL-terminated string.
unsafe fn parse(text: *const c_char) -> Result<Value, Error> {
    if text.is_null() {
        return Err(Error::refused("nothing was asked"));
    }
    // SAFETY: not null, and NUL-terminated by the caller's promise.
    let text = unsafe { CStr::from_ptr(text) }.to_str().map_err(|e| Error::refused(e.to_string()).caused_by(e))?;
    serde_json::from_str(text).map_err(|e| Error::refused(e.to_string()).caused_by(e))
}

/// The caller's file of `descriptor`, where one is given.
fn file(descriptor: Option<i32>) -> Result<Option<File>, Error> {
    let Some(descriptor) = descriptor else { return Ok(None) };
    #[cfg(unix)]
    {
        use std::os::fd::BorrowedFd;
        // SAFETY: the caller lends an open descriptor for this call.
        let file = unsafe { BorrowedFd::borrow_raw(descriptor) }.try_clone_to_owned().map_err(|e| Error::refused(e.to_string()).caused_by(e))?;
        Ok(Some(file.into()))
    }
    #[cfg(not(unix))]
    {
        let _ = descriptor;
        Err(Error::refused("this system takes no descriptor to record into"))
    }
}

/// The telemetry file, where one is given.
fn recording(record_power: bool, descriptor: Option<i32>, board: bool) -> Result<Option<Recording>, Error> {
    // Power is recorded from an emulated board when asked for: by `record_power`,
    // the way in for a program that writes the configuration, or by the variable,
    // for whoever starts the macOS app from a shell (docs/telemetry.md).
    let power = board && (record_power || std::env::var_os("SWEEPERSIM_TELEMETRY_POWER").is_some_and(|v| v == "1"));
    Ok(file(descriptor)?.map(|file| Recording { file, power }))
}

fn open(config: &Value) -> Result<AppSession, Error> {
    let asked = asked::session(config)?;
    let events = file(asked.events_descriptor)?;
    let mut session = AppSession::config(&asked.robot, asked.scene, asked.slots)?;
    session.recording.signal_interval = asked.signal_interval;
    if let Some(pace) = asked.pace {
        session.pace = pace;
    }
    session.board.map_saving = asked.map_saving;
    session.end = asked.end;
    let host = HostSettings {
        unicorn_library: asked.unicorn_library,
        shim_dir: asked.shim_dir,
        unicorn_worker: asked.unicorn_worker,
    };
    let board = session.mode() != Some(RunMode::FirmwareLibraries);
    let record = recording(asked.record_power, asked.record_descriptor, board)?;
    let session = AppSession::open(session, host, record)?;
    if let Some(file) = events {
        session.record_events(Box::new(BufWriter::new(file)))?;
    }
    Ok(session)
}

fn reply(session: &AppSession, state: &RunState) -> Value {
    let name = match state.state {
        SessionState::Created => "created",
        SessionState::Running => "running",
        SessionState::Paused => "paused",
        SessionState::Stopped => "stopped",
        SessionState::Failed => "failed",
    };
    let controls = session.controls();
    json!({"state": name, "robot": session.robot(), "ns": state.ns, "error": state.error,
        "pace": controls.pace, "step": controls.step,
        "commands": super::catalog::commands(session.commands()), "mcu_console": session.mcu_console()})
}

fn command(session: &AppSession, command: &Value) -> Result<Value, Error> {
    // The reply of the stop that ended the run answers every later command.
    if let Some(ended) = session.ended() {
        return Ok(reply(session, &ended));
    }
    match asked::command(command)? {
        Command::Info => session.wake(),
        Command::Start => session.start()?,
        Command::Resume => session.resume()?,
        Command::Pause => session.pause()?,
        Command::Stop => return Ok(reply(session, &session.stop()?)),
        Command::RunUntil(milestone) => session.run_until(milestone)?,
        Command::Step(length) => session.step(length)?,
        Command::Pace(pace) => session.set_pace(pace)?,
        Command::Trace(on) => session.set_trace(on)?,
        Command::RobotMap(period) => session.tell_robot_map(period),
        Command::Input(input) => session.input(input)?,
        Command::Console(bytes) => session.type_console(bytes)?,
    }
    Ok(reply(session, &session.state()?))
}

/// Give `write` the outcome and return its status.
///
/// # Safety
/// `write` is callable with `user`.
unsafe fn answer(write: Option<WriteFn>, user: *mut c_void, run: impl FnOnce() -> Result<String, Error>) -> c_int {
    let (status, text) = match catch_unwind(AssertUnwindSafe(run)) {
        Ok(Ok(text)) => (OK, text),
        Ok(Err(why)) => (FAILED, why.to_string()),
        Err(_) => (PANIC, PANICKED.into()),
    };
    if let Some(write) = write {
        // SAFETY: the caller's callback and its pointer.
        unsafe { write(user, text.as_ptr(), text.len()) };
    }
    status
}

/// See `session.h`.
///
/// # Safety
/// `config_json` is null or a NUL-terminated string; `session` is writable;
/// `refusal` is callable with `user`.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_open_v1(
    config_json: *const c_char,
    session: *mut *mut c_void,
    refusal: Option<WriteFn>,
    user: *mut c_void,
) -> c_int {
    let run = || {
        if session.is_null() {
            return Err(Error::refused("nowhere to put the session"));
        }
        // SAFETY: the caller's promises.
        unsafe { session.write(ptr::null_mut()) };
        // SAFETY: `session` is not null, and writable by the caller's promise.
        let opened = open(&unsafe { parse(config_json) }?)?;
        // SAFETY: `config_json` is null or NUL-terminated, by the caller's promise.
        unsafe { session.write(Box::into_raw(Box::new(opened)).cast()) };
        Ok(String::new())
    };
    // SAFETY: `refusal` is callable with `user`, by the caller's promise.
    unsafe { answer(refusal, user, run) }
}

/// See `session.h`.
///
/// # Safety
/// `session` is a live result of open; `command_json` is null or a
/// NUL-terminated string; `reply` is callable with `user`.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_command_v1(
    session: *mut c_void,
    command_json: *const c_char,
    reply: Option<WriteFn>,
    user: *mut c_void,
) -> c_int {
    let run = || {
        // SAFETY: a live session, by the caller's promise.
        let open = unsafe { session.cast::<AppSession>().as_ref() }.ok_or_else(|| Error::refused("no session"))?;
        // SAFETY: `command_json` is null or NUL-terminated, by the caller's promise.
        Ok(command(open, &unsafe { parse(command_json) }?)?.to_string())
    };
    // SAFETY: `reply` is callable with `user`, by the caller's promise.
    unsafe { answer(reply, user, run) }
}

/// Rows of a kind, into the caller's buffer.
///
/// # Safety
/// `rows` holds `capacity` rows of `T`, aligned for it and used by no one else
/// during the call. `T` is plain numbers, and `read` only writes them.
unsafe fn typed<T>(
    rows: *mut c_void,
    capacity: u32,
    read: impl FnOnce(&mut [T]) -> Option<Taken>,
) -> Option<(usize, u64)> {
    // SAFETY: by the caller's promise.
    let out = unsafe { std::slice::from_raw_parts_mut(rows.cast::<T>(), capacity as usize) };
    read(out).map(|taken| (taken.count, taken.next))
}

/// See `session.h`.
///
/// # Safety
/// `session` is a live result of open; `rows` holds `capacity` rows of `kind`;
/// `next` is writable.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_read_v1(
    session: *mut c_void,
    kind: u32,
    after: u64,
    rows: *mut c_void,
    capacity: u32,
    next: *mut u64,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: a live session, by the caller's promise.
        let Some(open) = (unsafe { session.cast::<AppSession>().as_ref() }) else { return -1 };
        if rows.is_null() || next.is_null() || capacity == 0 || capacity > i32::MAX as u32 {
            return -1;
        }
        // SAFETY: every arm makes rows of the type of its `kind`, of which the
        // caller promised `capacity` at `rows`.
        let read = unsafe {
            match kind {
                READ_POSES => typed(rows, capacity, |out| open.poses(after, out)),
                READ_TRAIL => typed(rows, capacity, |out| open.trail(after, out)),
                READ_SIGNALS => typed(rows, capacity, |out| open.signals(after, out)),
                READ_MARKS => typed(rows, capacity, |out| open.marks(after, out)),
                READ_PINS => typed(rows, capacity, |out| open.pins(after, out)),
                READ_CONSOLE => typed(rows, capacity, |out| open.console(after, out)),
                READ_NAMES => typed(rows, capacity, |out| open.names(after, out)),
                READ_TRUTH => typed(rows, capacity, |out| open.truth(after, out)),
                READ_LIVE => typed(rows, capacity, |out| open.live(after, out)),
                READ_PHYSICS => typed(rows, capacity, |out| open.physics(after, out)),
                READ_SOFT_SKIN => typed(rows, capacity, |out| open.soft_skin(after, out)),
                READ_SCAN => typed(rows, capacity, |out| open.scan(after, out)),
                READ_ROBOT_MAP => typed(rows, capacity, |out| open.robot_map(after, out)),
                READ_ROBOT_PATH => typed(rows, capacity, |out| open.robot_path(after, out)),
                READ_PROGRESS => typed(rows, capacity, |out| open.progress(after, out)),
                READ_COUNTERS => typed(rows, capacity, |out| open.counters(after, out)),
                READ_MCU => typed(rows, capacity, |out| open.mcu(after, out)),
                READ_REGISTERS => typed(rows, capacity, |out| open.registers(after, out)),
                READ_REPORTS => typed(rows, capacity, |out| open.reports(after, out)),
                READ_DERIVED => typed(rows, capacity, |out| open.derived(after, out)),
                READ_CLOUD => typed(rows, capacity, |out| open.cloud(after, out)),
                _ => None,
            }
        };
        let Some((count, after)) = read else { return -1 };
        // SAFETY: `next` is not null, and writable by the caller's promise.
        unsafe { next.write(after) };
        count as c_int
    }))
    .unwrap_or(-2)
}

/// See `session.h`.
///
/// # Safety
/// `session` is a live result of open; `now` is writable.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_wait_v1(session: *mut c_void, after: u64, now: *mut u64) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: a live session, by the caller's promise.
        let Some(open) = (unsafe { session.cast::<AppSession>().as_ref() }) else { return -1 };
        if now.is_null() {
            return -1;
        }
        let new = open.wait(after);
        // SAFETY: writable, by the caller's promise.
        unsafe { now.write(new.unwrap_or(after)) };
        c_int::from(new.is_some())
    }))
    .unwrap_or(-2)
}

/// See `session.h`.
#[no_mangle]
pub extern "C" fn sweepersim_leave_if_library_stuck_v1(code: c_int) {
    crate::library_runner::stuck_library::leave_if_library_stuck(code);
}

/// See `session.h`.
///
/// # Safety
/// `session` is null or a result of open that nothing else is using.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_close_v1(session: *mut c_void) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if session.is_null() {
            return;
        }
        // SAFETY: the last use of what open made.
        drop(unsafe { Box::from_raw(session.cast::<AppSession>()) });
    }));
}
