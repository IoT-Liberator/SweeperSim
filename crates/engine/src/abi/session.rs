// SPDX-License-Identifier: Apache-2.0
//! Open, command, read and close: a session as an app drives it through C,
//! documented in `session.h`. The catalog is in `catalog.rs`.

use crate::{
    host::{AppSession, HostSettings, Recording, RunState, Taken},
    session::*,
};
use serde_json::{json, Value};
use std::{
    collections::BTreeMap,
    ffi::{c_char, c_int, c_void, CStr},
    fs::File,
    io::BufWriter,
    num::NonZeroU64,
    panic::{catch_unwind, AssertUnwindSafe},
    path::PathBuf,
    ptr,
};

const OK: c_int = 0;
const FAILED: c_int = 1;
const PANIC: c_int = -1;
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

type WriteFn = unsafe extern "C" fn(*mut c_void, *const u8, usize);

/// # Safety
/// `text` is null or a NUL-terminated string.
unsafe fn parse(text: *const c_char) -> Result<Value, String> {
    if text.is_null() {
        return Err("nothing was asked".into());
    }
    // SAFETY: not null, and NUL-terminated by the caller's promise.
    let text = unsafe { CStr::from_ptr(text) }.to_str().map_err(|e| e.to_string())?;
    serde_json::from_str(text).map_err(|e| e.to_string())
}

fn path(value: &Value, what: &str) -> Result<PathBuf, String> {
    match value.as_str() {
        Some(text) if !text.is_empty() => Ok(text.into()),
        _ => Err(format!("missing {what}")),
    }
}

fn image(slot: &str, filled: &Value) -> Result<SlotImage, String> {
    let file = |key: &str| path(&filled[key], &format!("file of slot {slot}"));
    let has = |key: &str| !filled[key].is_null();
    let vendor = |artifacts| SlotImage::Vendor { artifacts };
    Ok(if has("image") {
        SlotImage::Custom { artifacts: ImageArtifacts::Raw(file("image")?) }
    } else if has("vendor_image") {
        vendor(ImageArtifacts::Raw(file("vendor_image")?))
    } else if has("boot_directory") {
        let kernel = if has("kernel") { Some(file("kernel")?) } else { None };
        vendor(ImageArtifacts::BootDirectory { root: file("boot_directory")?, kernel })
    } else if has("flash_image") {
        vendor(ImageArtifacts::FlashImage(file("flash_image")?))
    } else if has("register_library") {
        SlotImage::RegisterLibrary { path: file("register_library")? }
    } else if has("firmware_library") {
        SlotImage::FirmwareLibrary { path: file("firmware_library")? }
    } else {
        return Err(format!("slot {slot} has no file this engine knows"));
    })
}

fn pace(value: &Value) -> Result<Pace, String> {
    match (value.as_str(), value.as_f64()) {
        (Some("real_time"), _) => Ok(Pace::RealTime),
        (Some("maximum"), _) => Ok(Pace::Maximum),
        (None, Some(factor)) if factor >= 0.001 && factor.is_finite() => match (factor * 1000.0).round() as u64 {
            1000 => Ok(Pace::RealTime),
            thousandths => Ok(Pace::Factor(NonZeroU64::new(thousandths).ok_or("no such pace")?)),
        },
        _ => Err("no such pace".into()),
    }
}

/// The caller's file named by `key` of the configuration, where one is given.
fn descriptor(config: &Value, key: &str) -> Result<Option<File>, String> {
    let Some(descriptor) = config[key].as_i64() else { return Ok(None) };
    #[cfg(unix)]
    {
        use std::os::fd::BorrowedFd;
        let descriptor = i32::try_from(descriptor).ok().filter(|d| *d >= 0).ok_or("no such file")?;
        // SAFETY: the caller lends an open descriptor for this call.
        let file = unsafe { BorrowedFd::borrow_raw(descriptor) }.try_clone_to_owned().map_err(|e| e.to_string())?;
        Ok(Some(file.into()))
    }
    #[cfg(not(unix))]
    {
        let _ = descriptor;
        Err("this system takes no descriptor to record into".into())
    }
}

/// The telemetry file, where one is given.
fn recording(config: &Value, board: bool) -> Result<Option<Recording>, String> {
    // Power is recorded from an emulated board when asked for: by `record_power`,
    // the way in for a program that writes the configuration, or by the variable,
    // for whoever starts the macOS app from a shell (docs/telemetry.md).
    let asked = config["record_power"] == true || std::env::var_os("SWEEPERSIM_TELEMETRY_POWER").is_some_and(|v| v == "1");
    let power = board && asked;
    Ok(descriptor(config, "record_descriptor")?.map(|file| Recording { file, power }))
}

fn open(config: &Value) -> Result<AppSession, String> {
    let robot = config["robot"].as_str().filter(|v| !v.is_empty()).ok_or("no robot is chosen")?;
    let filled = config["slots"].as_object().ok_or("no processor slot is filled")?;
    let slots = filled
        .iter()
        .map(|(slot, filled)| Ok((SlotId(slot.clone()), image(slot, filled)?)))
        .collect::<Result<BTreeMap<_, _>, String>>()?;
    let mut session = AppSession::config(robot, path(&config["scene"], "scene")?, slots)?;
    session.recording.signal_interval = config["signal_interval_ms"].as_u64().map(|ms| VirtualDuration(ms * 1_000_000));
    if !config["pace"].is_null() {
        session.pace = pace(&config["pace"])?;
    }
    session.board.map_saving = config["map_saving"] == true;
    session.end = config["end_ns"].as_u64().map(VirtualTime);
    let optional = |key: &str| config["host"][key].as_str().map(PathBuf::from);
    let host = HostSettings {
        unicorn_library: optional("unicorn_library"),
        shim_dir: optional("shim_dir"),
        unicorn_worker: optional("unicorn_worker"),
    };
    let record = recording(config, session.mode() != Some(RunMode::Native))?;
    let events = descriptor(config, "events_descriptor")?;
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

fn command(session: &AppSession, command: &Value) -> Result<Value, String> {
    // The reply of the stop that ended the run answers every later command.
    if let Some(ended) = session.ended() {
        return Ok(reply(session, &ended));
    }
    let (name, value) = match command {
        Value::String(name) => (name.as_str(), &Value::Null),
        Value::Object(map) if map.len() == 1 => {
            let (name, value) = map.iter().next().expect("one");
            (name.as_str(), value)
        }
        _ => return Err("one command at a time".into()),
    };
    match name {
        "info" => session.wake(),
        "start" => session.start()?,
        "resume" => session.resume()?,
        "pause" => session.pause()?,
        "stop" => return Ok(reply(session, &session.stop()?)),
        "run_until" => session.run_until(match value.as_str() {
            Some("mcu_reply") => Milestone::McuReply,
            Some("imu_read") => Milestone::ImuRead,
            _ => return Err("a run waits for mcu_reply or imu_read".into()),
        })?,
        "step" => session.step(VirtualDuration(value.as_u64().ok_or("a step lasts nanoseconds")?))?,
        "pace" => session.set_pace(pace(value)?)?,
        "trace" => session.set_trace(value.as_bool().ok_or("trace is on or off")?)?,
        "robot_map" => session.tell_robot_map(value.as_f64()),
        "input" => input(session, value)?,
        _ => return Err(format!("no such command: {name}")),
    }
    Ok(reply(session, &session.state()?))
}

fn input(session: &AppSession, value: &Value) -> Result<(), String> {
    let numbers = |value: &Value| -> Option<Vec<f64>> { value.as_array()?.iter().map(Value::as_f64).collect() };
    if let Some(button) = value.get("button") {
        let id = button["id"].as_str().ok_or("a button has a name")?.into();
        let hold = button["hold_ms"].as_u64().unwrap_or(250);
        return session.input(Input::Button { id, hold: VirtualDuration(hold * 1_000_000) });
    }
    if let Some(command) = value.get("command") {
        let id: String = command["id"].as_str().ok_or("a command has a name")?.into();
        if command.get("values").is_some_and(|values| *values != json!({})) {
            return Err(format!("the command {id} takes no values"));
        }
        return session.input(Input::Command { id });
    }
    if let Some(&[forward_m_s, yaw_rad_s]) = value.get("drive").and_then(numbers).as_deref() {
        return session.input(Input::Drive { forward_m_s, yaw_rad_s });
    }
    if let Some(&[x, y, yaw]) = value.get("place").and_then(numbers).as_deref() {
        return session.input(Input::place(x, y, yaw));
    }
    if let Some(part) = value.get("part") {
        let part_of = |id| Removable::ALL.into_iter().find(|part| part.id() == id);
        let id = part["id"].as_str().and_then(part_of).ok_or("no such part")?;
        let fitted = part["fitted"].as_bool().ok_or("a part is fitted or not")?;
        return session.input(Input::fit(id, fitted));
    }
    if let Some(hex) = value.get("console").and_then(Value::as_str) {
        let bytes = (0..hex.len())
            .step_by(2)
            .map(|i| hex.get(i..i + 2).and_then(|pair| u8::from_str_radix(pair, 16).ok()))
            .collect::<Option<Vec<u8>>>()
            .ok_or("console bytes are pairs of hexadecimal digits")?;
        return session.type_console(bytes);
    }
    Err("no such input".into())
}

/// Give `write` the outcome and return its status.
///
/// # Safety
/// `write` is callable with `user`.
unsafe fn answer(write: Option<WriteFn>, user: *mut c_void, run: impl FnOnce() -> Result<String, String>) -> c_int {
    let (status, text) = match catch_unwind(AssertUnwindSafe(run)) {
        Ok(Ok(text)) => (OK, text),
        Ok(Err(why)) => (FAILED, why),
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
            return Err("nowhere to put the session".into());
        }
        // SAFETY: the caller's promises.
        unsafe { session.write(ptr::null_mut()) };
        let opened = open(&unsafe { parse(config_json) }?)?;
        unsafe { session.write(Box::into_raw(Box::new(opened)).cast()) };
        Ok(String::new())
    };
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
        let open = unsafe { session.cast::<AppSession>().as_ref() }.ok_or("no session")?;
        Ok(command(open, &unsafe { parse(command_json) }?)?.to_string())
    };
    unsafe { answer(reply, user, run) }
}

/// Rows of a kind, into the caller's buffer.
///
/// # Safety
/// `rows` holds `capacity` rows of `T`.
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
        // SAFETY (each): `capacity` rows of `kind`, by the caller's promise.
        let read = match kind {
            READ_POSES => unsafe { typed(rows, capacity, |out| open.poses(after, out)) },
            READ_TRAIL => unsafe { typed(rows, capacity, |out| open.trail(after, out)) },
            READ_SIGNALS => unsafe { typed(rows, capacity, |out| open.signals(after, out)) },
            READ_MARKS => unsafe { typed(rows, capacity, |out| open.marks(after, out)) },
            READ_PINS => unsafe { typed(rows, capacity, |out| open.pins(after, out)) },
            READ_CONSOLE => unsafe { typed(rows, capacity, |out| open.console(after, out)) },
            READ_NAMES => unsafe { typed(rows, capacity, |out| open.names(after, out)) },
            READ_TRUTH => unsafe { typed(rows, capacity, |out| open.truth(after, out)) },
            READ_LIVE => unsafe { typed(rows, capacity, |out| open.live(after, out)) },
            READ_PHYSICS => unsafe { typed(rows, capacity, |out| open.physics(after, out)) },
            READ_SOFT_SKIN => unsafe { typed(rows, capacity, |out| open.soft_skin(after, out)) },
            READ_SCAN => unsafe { typed(rows, capacity, |out| open.scan(after, out)) },
            READ_ROBOT_MAP => unsafe { typed(rows, capacity, |out| open.robot_map(after, out)) },
            READ_ROBOT_PATH => unsafe { typed(rows, capacity, |out| open.robot_path(after, out)) },
            READ_PROGRESS => unsafe { typed(rows, capacity, |out| open.progress(after, out)) },
            READ_COUNTERS => unsafe { typed(rows, capacity, |out| open.counters(after, out)) },
            READ_MCU => unsafe { typed(rows, capacity, |out| open.mcu(after, out)) },
            READ_REGISTERS => unsafe { typed(rows, capacity, |out| open.registers(after, out)) },
            READ_REPORTS => unsafe { typed(rows, capacity, |out| open.reports(after, out)) },
            READ_DERIVED => unsafe { typed(rows, capacity, |out| open.derived(after, out)) },
            READ_CLOUD => unsafe { typed(rows, capacity, |out| open.cloud(after, out)) },
            _ => None,
        };
        let Some((count, after)) = read else { return -1 };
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
