// SPDX-License-Identifier: Apache-2.0
//! Create, configure, send and free.

use super::*;

/// Set a single board processor before starting its session. An image or
/// trusted library path is copied on success. See native-options.h.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_processor_v1(
    ctx: *mut c_void, role: u32, kind: u32, value: *const c_char,
) -> c_int {
    let Some(session) = (unsafe { ctx.cast::<Session>().as_ref() }) else { return ERROR };
    catch_unwind(AssertUnwindSafe(|| {
        let mut inbox = session.lock();
        if inbox.closed { return CLOSED; }
        if inbox.started { return BUSY; }
        let slot = match role {
            crate::library_runner::register_library::MCU => &mut inbox.processors.mcu,
            crate::library_runner::register_library::AP => &mut inbox.processors.ap,
            _ => return ERROR,
        };
        *slot = match kind {
            0 if value.is_null() => Processor::Inherit,
            1 | 2 => {
                let Ok(path) = (unsafe { path(value, "processor") }) else { return ERROR };
                if kind == 1 { Processor::Image(path) } else { Processor::Library(path) }
            }
            _ => return ERROR,
        };
        OK
    })).unwrap_or(PANIC)
}

/// Configure one live, unstarted session. See native-options.h. A non-null
/// worker is a readable, NUL-terminated UTF-8 path for the duration of this call.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_run_options_v1(
    ctx: *mut c_void, power: u32, worker: *const c_char,
) -> c_int {
    let Some(session) = (unsafe { ctx.cast::<Session>().as_ref() }) else { return ERROR };
    catch_unwind(AssertUnwindSafe(|| {
        let mut inbox = session.lock();
        if inbox.closed { return CLOSED; }
        if inbox.started { return BUSY; }
        let power = match power {
            0 => Some(false),
            1 => Some(true),
            2 => None,
            _ => return ERROR,
        };
        let worker = if worker.is_null() {
            None
        } else {
            let Ok(path) = (unsafe { path(worker, "worker") }) else { return ERROR };
            Some(path)
        };
        inbox.options = RunOptions { power, worker };
        OK
    })).unwrap_or(PANIC)
}

#[no_mangle]
pub extern "C" fn sweepersim_native_create_v1() -> *mut c_void {
    catch_unwind(|| Box::into_raw(Box::new(Session::default())).cast::<c_void>())
        .unwrap_or(ptr::null_mut())
}

/// Attach a fresh writable capture to this session before the worker starts.
/// The caller keeps its descriptor. It must remain valid during this call.
#[cfg(unix)]
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_record_v1(ctx: *mut c_void, fd: c_int) -> c_int {
    use std::os::fd::BorrowedFd;
    let Some(session) = (unsafe { ctx.cast::<Session>().as_ref() }) else { return ERROR };
    if fd < 0 { return ERROR; }
    let mut inbox = session.lock();
    if inbox.closed { return CLOSED; }
    if inbox.started || inbox.recording.is_some() { return BUSY; }
    let Ok(copy) = (unsafe { BorrowedFd::borrow_raw(fd) }).try_clone_to_owned() else { return ERROR };
    inbox.recording = Some(File::from(copy));
    OK
}

/// Windows counterpart of record_v1. Duplicate the borrowed file HANDLE
/// before returning so callers may immediately close their copy.
#[cfg(windows)]
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_record_handle_v1(ctx: *mut c_void, handle: *mut c_void) -> c_int {
    use std::os::windows::io::BorrowedHandle;
    let Some(session) = (unsafe { ctx.cast::<Session>().as_ref() }) else { return ERROR };
    if handle.is_null() || handle as isize == -1 { return ERROR; }
    let mut inbox = session.lock();
    if inbox.closed { return CLOSED; }
    if inbox.started || inbox.recording.is_some() { return BUSY; }
    let Ok(copy) = (unsafe { BorrowedHandle::borrow_raw(handle) }).try_clone_to_owned() else { return ERROR };
    inbox.recording = Some(File::from(copy));
    OK
}

/// `ctx` must be a live create result and `bytes` readable for `len` bytes.
/// A successful send copies one UTF-8 command, with an optional line ending.
/// Commands are at most 4096 bytes, except a `lidar` scene command, which
/// may be as long as a scene.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_send_v1(
    ctx: *mut c_void,
    bytes: *const u8,
    len: usize,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        if ctx.is_null() || bytes.is_null() || !(1..=MAX_SCENE).contains(&len) {
            return ERROR;
        }
        let raw = unsafe { std::slice::from_raw_parts(bytes, len) };
        // Only the bench's scene command carries a whole occupancy grid.
        if len > MAX_COMMAND && !raw.starts_with(b"lidar ") {
            return ERROR;
        }
        let Ok(value) = std::str::from_utf8(raw) else {
            return ERROR;
        };
        let Ok(command) = command_line(value) else {
            return ERROR;
        };
        let session = unsafe { &*ctx.cast::<Session>() };
        session.send(command)
    }))
    .unwrap_or(PANIC)
}

/// The consumer must join run and finish all sends before this call. No
/// further calls using this handle are allowed. A null handle is a no-op.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_free_v1(ctx: *mut c_void) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !ctx.is_null() {
            unsafe { drop(Box::from_raw(ctx.cast::<Session>())) };
        }
    }));
}

/// Write the `lidar …` command for the scene file at `path` (see
/// [`scene_file`]) through `output`, as one call without a line ending.
/// On failure the reason goes through `output` instead, and the status is
/// 1. The app builds the command with this rather than reading the scene
/// itself, so that a scene's geometry reaches the engine as it does from
/// the command line.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_scene_command_v1(
    path: *const c_char,
    output: Option<OutputFn>,
    user: *mut c_void,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(callback) = output else { return ERROR };
        let mut out = Output { callback, user };
        let result = unsafe { self::path(path, "scenePath") }.and_then(|p| scene_file(&p));
        let (status, text) = match result {
            Ok(command) => (OK, command),
            Err(e) => (ERROR, e),
        };
        let _ = out.write_all(text.as_bytes());
        status
    }))
    .unwrap_or(PANIC)
}
