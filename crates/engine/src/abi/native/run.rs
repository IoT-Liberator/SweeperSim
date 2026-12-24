// SPDX-License-Identifier: Apache-2.0
//! The exports that run a session on the caller's thread.

use super::*;
use crate::{robot::ImageKind, robot_classes::roborock_s50::Options as BoardOptions, session::{ImageArtifacts, SlotImage}};

// All native modes share the same one-shot session. A busy attempt does
// not consume the session or its queued commands.
pub(super) fn run_session(
    session: Option<&Session>,
    output: Option<OutputFn>,
    user: *mut c_void,
    error_prefix: &str,
    run: impl FnOnce(&Session, &mut Output) -> Result<(), String>,
) -> c_int {
    let Some(callback) = output else {
        return ERROR;
    };
    let mut out = Output { callback, user };
    let result = catch_unwind(AssertUnwindSafe(|| -> Result<c_int, String> {
        let session = session.ok_or("missing session")?;
        {
            let mut inbox = session.lock();
            if inbox.closed {
                return Ok(CLOSED);
            }
            if inbox.started {
                return Ok(BUSY);
            }
            inbox.started = true;
        }
        let _running = Running(session);
        run(session, &mut out)?;
        Ok(OK)
    }));
    match result {
        Ok(Ok(status)) => status,
        Ok(Err(err)) => {
            let _ = catch_unwind(AssertUnwindSafe(|| {
                let _ = writeln!(out, "{error_prefix} {err}");
            }));
            ERROR
        }
        Err(_) => {
            let _ = catch_unwind(AssertUnwindSafe(|| {
                let _ = writeln!(out, "{error_prefix} Rust runtime panicked");
            }));
            PANIC
        }
    }
}

/// All strings are NUL-terminated UTF-8. The kernel and arguments replaced
/// by processor settings may be null (see native-options.h). A seconds
/// value of zero means no time limit. The user pointer is opaque and may be
/// null. The callback and its user storage must survive the entire run.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_run_oem_v1(
    ctx: *mut c_void,
    root: *const c_char,
    kernel: *const c_char,
    firmware: *const c_char,
    scene_command_ptr: *const c_char,
    unicorn_lib: *const c_char,
    shim_dir: *const c_char,
    seconds: f64,
    auto_clean: c_int,
    output: Option<OutputFn>,
    user: *mut c_void,
) -> c_int {
    let session = unsafe { ctx.cast::<Session>().as_ref() };
    run_session(session, output, user, "R16_NATIVE_ERROR", |session, out| {
        if !matches!(auto_clean, 0 | 1) {
            return Err("autoClean must be 0 or 1".into());
        }
        let (options, processors, robot, map_saving, flash) = {
            let inbox = session.lock();
            (inbox.options.clone(), inbox.processors.clone(), inbox.board_robot.clone(), inbox.map_saving,
                inbox.board_flash.clone())
        };
        // A board without its own selection takes the first of the registry.
        let robot = match robot {
            Some(robot) => robot,
            None => crate::robot::first()?,
        };
        check_board(&robot, &processors)?;
        let power = options.board_power();
        let [ap_slot, mcu_slot] = crate::host::board_slots(&robot);
        // Linux and the MCU each run on their own thread at the same time, and
        // the AP at the default speed: the C ABI v1 has no such parameters.
        let mut board = BoardOptions { parallel: true, map_saving, ..Default::default() };
        let ap = match processors.ap {
            Processor::Library(path) => SlotImage::RegisterLibrary { path },
            ap => {
                let kernel = match ap {
                    Processor::Image(image) => Some(image),
                    _ if kernel.is_null() => None,
                    _ => Some(unsafe { path(kernel, "kernel")? }),
                };
                let artifacts = match (flash, kernel) {
                    (Some(_), Some(_)) => {
                        return Err("another kernel goes with a boot directory, not with a flash image".into())
                    }
                    (Some(image), None) => ImageArtifacts::FlashImage(image),
                    (None, kernel) => ImageArtifacts::BootDirectory { root: unsafe { path(root, "root")? }, kernel },
                };
                board.unicorn = unsafe { path(unicorn_lib, "unicornLib")? };
                board.shim = unsafe { path(shim_dir, "shimDir")? };
                board.worker = options.worker;
                SlotImage::Vendor { artifacts }
            }
        };
        let raw = |image| ImageArtifacts::Raw(image);
        let mcu = match processors.mcu {
            Processor::Library(path) => SlotImage::RegisterLibrary { path },
            // Named by the caller's own selection: the owner's firmware.
            Processor::Image(image) => SlotImage::Custom { artifacts: raw(image) },
            Processor::Inherit => SlotImage::Vendor { artifacts: raw(unsafe { path(firmware, "firmware")? }) },
        };
        board.scene = scene_command(unsafe { text(scene_command_ptr, "sceneCommand", MAX_SCENE)? })?;
        let run = BoardRun {
            robot,
            images: [(ap_slot, ap), (mcu_slot, mcu)].into(),
            options: board,
            seconds: duration(seconds)?,
            unattended: auto_clean != 0,
            // The desktop shows the robot at its own speed, never faster.
            realtime: true,
            // The app asks with the `trace on` command when it wants the events.
            trace: false,
        };
        let out = *out;
        session.record(power, |recorder| {
            let mut run = run;
            run.options.telemetry = recorder;
            run.run(|| session.next(), out)
        })
    })
}

/// The engine's rules for the processors an app selected for the board.
fn check_board(robot: &crate::robot::Robot, selected: &BoardOverrides) -> Result<(), String> {
    let kind = |processor: &Processor| match processor {
        Processor::Library(_) => ImageKind::RegisterLibrary,
        _ => ImageKind::Image,
    };
    let names = crate::robot::lanes(&robot.processors);
    let filled = names.iter().map(String::as_str).zip([kind(&selected.ap), kind(&selected.mcu)]).collect();
    crate::robot::check(robot, &filled).map_err(|refused| format!("{} [{}]", refused.detail, refused.code))
}

/// Boot this session's emulated Linux processor from a flash image in place
/// of the boot directory; NULL restores the directory. Same lifetime and status
/// conventions as sweepersim_native_processor_v1. See native-options.h.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_board_flash_v1(ctx: *mut c_void, image: *const c_char) -> c_int {
    let Some(session) = (unsafe { ctx.cast::<Session>().as_ref() }) else { return ERROR };
    catch_unwind(AssertUnwindSafe(|| {
        let mut inbox = session.lock();
        if inbox.started { return BUSY; }
        if inbox.closed { return CLOSED; }
        inbox.board_flash = if image.is_null() {
            None
        } else {
            let Ok(image) = (unsafe { path(image, "flash image") }) else { return ERROR };
            Some(image)
        };
        OK
    })).unwrap_or(PANIC)
}

/// "Map saving" for this session's board run: 0 off (the default), 1 on. Same
/// lifetime and status conventions as sweepersim_native_processor_v1.
/// See native-options.h.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_board_map_saving_v1(ctx: *mut c_void, on: u32) -> c_int {
    let Some(session) = (unsafe { ctx.cast::<Session>().as_ref() }) else { return ERROR };
    catch_unwind(AssertUnwindSafe(|| {
        if on > 1 {
            return ERROR;
        }
        let mut inbox = session.lock();
        if inbox.started {
            return BUSY;
        }
        if inbox.closed {
            return CLOSED;
        }
        inbox.map_saving = on == 1;
        OK
    })).unwrap_or(PANIC)
}

/// Select the SDF for this board or bench launch only. Same lifetime and status
/// conventions as sweepersim_native_processor_v1. See native-options.h.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_board_robot_v1(ctx: *mut c_void, name: *const c_char) -> c_int {
    let Some(session) = (unsafe { ctx.cast::<Session>().as_ref() }) else { return ERROR };
    catch_unwind(AssertUnwindSafe(|| {
        let mut inbox = session.lock();
        if inbox.closed { return CLOSED; }
        if inbox.started { return BUSY; }
        let choice = if name.is_null() {
            None
        } else {
            let Ok(name) = (unsafe { text(name, "robot", MAX_PATH) }) else { return ERROR };
            let Ok(robot) = library_runner::engine::Graph::resolve(Some(name)) else { return ERROR };
            if !crate::robot::board_wired(&robot) { return ERROR; }
            Some(robot)
        };
        inbox.board_robot = choice;
        OK
    })).unwrap_or(PANIC)
}

/// Select the SDF for this native firmware session, before starting it.
/// A NULL name restores the first robot of the registry for this context.
/// The chosen SDF is resolved and owned by the session before this returns.
///
/// # Safety
/// ctx must be a live create result. A non-null name is a NUL-terminated
/// UTF-8 robot ID or SDF file path borrowed for this call.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_firmware_robot_v1(ctx: *mut c_void, name: *const c_char) -> c_int {
    let Some(session) = (unsafe { ctx.cast::<Session>().as_ref() }) else { return ERROR };
    catch_unwind(AssertUnwindSafe(|| {
        let mut inbox = session.lock();
        if inbox.closed { return CLOSED; }
        if inbox.started { return BUSY; }
        let choice = if name.is_null() {
            None
        } else {
            let Ok(name) = (unsafe { text(name, "robot", MAX_PATH) }) else { return ERROR };
            let Ok(robot) = library_runner::engine::Graph::resolve(Some(name)) else { return ERROR };
            Some(robot)
        };
        inbox.firmware_robot = choice;
        OK
    })).unwrap_or(ERROR)
}

/// Run firmware libraries until quit, in the caller's thread. `slots` and
/// `libraries` are `count` strings each: a processor slot of the robot, or
/// `all`, and the file that fills it. All strings, the lidar command among
/// them, are NUL-terminated UTF-8. Zero seconds runs continuously. The caller
/// owns all pointers.
///
/// # Safety
/// ctx is live; `slots` and `libraries` hold `count` strings; output is not
/// null.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_run_firmware_v1(
    ctx: *mut c_void,
    slots: *const *const c_char,
    libraries: *const *const c_char,
    count: u32,
    scene: *const c_char,
    seconds: f64,
    output: Option<OutputFn>,
    user: *mut c_void,
) -> c_int {
    let session = unsafe { ctx.cast::<Session>().as_ref() };
    run_session(session, output, user, "FIRMWARE_ERROR", |session, out| {
        session.lock().processors.require_unset()?;
        if slots.is_null() || libraries.is_null() || !(1..=8).contains(&count) {
            return Err("processors: 1 to 8 slots with their libraries".into());
        }
        let filled = (0..count as usize)
            .map(|i| {
                // SAFETY: both arrays hold `count` pointers.
                let (slot, library) = unsafe { (*slots.add(i), *libraries.add(i)) };
                let slot = unsafe { text(slot, "slot", MAX_PATH) }?.to_owned();
                Ok((slot, unsafe { path(library, "library") }?))
            })
            .collect::<Result<Vec<_>, String>>()?;
        let scene = scene_command(unsafe { text(scene, "sceneCommand", MAX_SCENE)? })?;
        let seconds = duration(seconds)?;
        if seconds.is_some_and(|n| n > 86400.0) {
            return Err("seconds must be in 0..86400".into());
        }
        let mut control = || session.next();
        let robot = match session.lock().firmware_robot.take() {
            Some(robot) => robot,
            None => library_runner::engine::Graph::resolve(None)?,
        };
        let graph = library_runner::engine::Graph::of(robot, &filled)?;
        session.record(false, |recorder| library_runner::run_in_process(&graph, &scene, seconds, recorder, out, &mut control))
    })
}

/// Run the command-driven live bench until quit. The caller supplies a raw
/// STM32 image readable for `len` bytes (8..=256 KiB) and 48 or 64 KiB SRAM.
/// Firmware is copied before boot; no caller-owned storage is retained.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_run_bench_v1(
    ctx: *mut c_void,
    image: *const u8,
    len: usize,
    ram_kib: u32,
    output: Option<OutputFn>,
    user: *mut c_void,
) -> c_int {
    let session = unsafe { ctx.cast::<Session>().as_ref() };
    run_session(session, output, user, "BENCH_ERROR", |session, out| {
        let robot = {
            let inbox = session.lock();
            inbox.processors.require_unset()?;
            inbox.board_robot.clone()
        };
        let robot = match robot {
            Some(robot) => robot,
            None => crate::robot::first()?,
        };
        crate::robot::bench(&robot).map_err(|refused| format!("{} [{}]", refused.detail, refused.code))?;
        if image.is_null() || !(8..=FLASH_SIZE as usize).contains(&len) {
            return Err("expected STM32 flash image with reset vectors (8..=262144 bytes)".into());
        }
        if !matches!(ram_kib, 48 | 64) {
            return Err("ram_kib must be 48 or 64".into());
        }
        let firmware = unsafe { std::slice::from_raw_parts(image, len) }.to_vec();
        let opts = Options {
            external: false,
            image: PathBuf::new(),
            ram_kib,
            end: 180_000_000,
            imu: true,
            trace: false,
            trace_duty: false,
            live: true,
        };
        let commands = std::iter::from_fn(|| session.wait_next().map(Ok));
        line_protocol::serve_stream(&opts, robot, Some(&firmware), commands, out).map_err(|e| e.to_string())?;
        Ok(())
    })
}
