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
use crate::{live, r16, sil, Options, FLASH_SIZE};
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

const MAX_SCENE: usize = 16 * 1024 * 1024;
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

struct Output {
    callback: OutputFn,
    user: *mut c_void,
}

impl Write for Output {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        if !bytes.is_empty() {
            unsafe { (self.callback)(self.user, bytes.as_ptr(), bytes.len()) };
        }
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[derive(Default)]
struct Inbox {
    options: RunOptions,
    processors: BoardOverrides,
    board_robot: crate::robot::BoardRobot,
    map_saving: bool,
    sil_robot: Option<std::sync::Arc<crate::robot::Robot>>,
    recording: Option<File>,
    commands: VecDeque<String>,
    started: bool,
    closed: bool,
}

#[derive(Default)]
struct Session {
    inbox: Mutex<Inbox>,
    available: Condvar,
}

impl Session {
    fn lock(&self) -> std::sync::MutexGuard<'_, Inbox> {
        self.inbox.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn send(&self, command: &str) -> c_int {
        let mut inbox = self.lock();
        if inbox.closed {
            return CLOSED;
        }
        // Never evict or coalesce an accepted control. Reserve one additional
        // slot for shutdown even when ordinary commands have filled the FIFO.
        let limit = QUEUE_CAPACITY + usize::from(command == "quit");
        if inbox.commands.len() >= limit {
            return BUSY;
        }
        inbox.commands.push_back(command.to_owned());
        self.available.notify_one();
        OK
    }

    fn next(&self) -> Option<String> {
        self.lock().commands.pop_front()
    }

    // Unlike the autonomous runtimes, the bench advances only on commands.
    fn wait_next(&self) -> Option<String> {
        let mut inbox = self
            .available
            .wait_while(self.lock(), |inbox| !inbox.closed && inbox.commands.is_empty())
            .unwrap_or_else(|e| e.into_inner());
        inbox.commands.pop_front()
    }
}

struct Running<'a>(&'a Session);

impl Drop for Running<'_> {
    fn drop(&mut self) {
        let mut inbox = self.0.lock();
        inbox.closed = true;
        inbox.commands.clear();
        self.0.available.notify_all();
    }
}

fn command_line(value: &str) -> Result<&str, String> {
    let line = value.trim_end_matches(['\r', '\n']);
    if line.trim().is_empty() || line.contains(['\r', '\n', '\0']) {
        return Err("expected a single nonempty command".into());
    }
    Ok(line)
}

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

fn duration(seconds: f64) -> Result<Option<f64>, String> {
    if !seconds.is_finite() || seconds < 0.0 {
        return Err("seconds must be finite and nonnegative".into());
    }
    Ok((seconds > 0.0).then_some(seconds))
}

// The caller supplies a valid NUL-terminated C string. Check its length and
// encoding before making an owned copy; null is handled explicitly by callers.
unsafe fn text<'a>(p: *const c_char, name: &str, limit: usize) -> Result<&'a str, String> {
    if p.is_null() {
        return Err(format!("missing {name}"));
    }
    let bytes = unsafe { CStr::from_ptr(p) }.to_bytes();
    if bytes.is_empty() || bytes.len() > limit {
        return Err(format!("invalid {name} length (expected 1..={limit} bytes)"));
    }
    std::str::from_utf8(bytes).map_err(|_| format!("{name} is not UTF-8"))
}

unsafe fn path(p: *const c_char, name: &str) -> Result<PathBuf, String> {
    unsafe { text(p, name, MAX_PATH) }.map(PathBuf::from)
}

/// Per-session AP options. None explicitly inherits the launch defaults.
/// The record descriptor remains an independent, caller-supplied resource.
#[derive(Clone, Default)]
struct RunOptions {
    power: Option<bool>,
    worker: Option<PathBuf>,
}

impl RunOptions {
    fn board_power(&self) -> bool {
        self.power.unwrap_or_else(|| std::env::var_os("S50_TELEMETRY_POWER").is_some_and(|v| v == "1"))
    }
}

/// Inheriting preserves the launch argument for this processor alone.
#[derive(Clone, Default)]
enum Processor {
    #[default]
    Inherit,
    Image(PathBuf),
    Library(PathBuf),
}

#[derive(Clone, Default)]
struct BoardOverrides {
    ap: Processor,
    mcu: Processor,
}

impl BoardOverrides {
    fn require_unset(&self) -> Result<(), String> {
        match (&self.ap, &self.mcu) {
            (Processor::Inherit, Processor::Inherit) => Ok(()),
            _ => Err("per-processor selections require a board session".into()),
        }
    }

    fn nodes(&self) -> crate::nodes::Selection {
        let local = |slot: &Processor| match slot {
            Processor::Library(path) => Some(path.clone()),
            _ => None,
        };
        let ap = local(&self.ap);
        let custom_serial = ap.is_some() && matches!(self.mcu, Processor::Image(_));
        crate::nodes::Selection { ap, mcu: local(&self.mcu), custom_serial }
    }
}

/// Set a single board processor before starting its session. An image or
/// trusted library path is copied on success. See native-options.h.
#[no_mangle]
pub unsafe extern "C" fn s50_native_processor_v1(
    ctx: *mut c_void, role: u32, kind: u32, value: *const c_char,
) -> c_int {
    let Some(session) = (unsafe { ctx.cast::<Session>().as_ref() }) else { return ERROR };
    catch_unwind(AssertUnwindSafe(|| {
        let mut inbox = session.lock();
        if inbox.closed { return CLOSED; }
        if inbox.started { return BUSY; }
        let slot = match role {
            crate::nodes::MCU => &mut inbox.processors.mcu,
            crate::nodes::AP => &mut inbox.processors.ap,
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
pub unsafe extern "C" fn s50_native_run_options_v1(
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
pub extern "C" fn s50_native_create_v1() -> *mut c_void {
    catch_unwind(|| Box::into_raw(Box::new(Session::default())).cast::<c_void>())
        .unwrap_or(ptr::null_mut())
}

/// Attach a fresh writable capture to this session before the worker starts.
/// The caller keeps its descriptor. It must remain valid during this call.
#[cfg(unix)]
#[no_mangle]
pub unsafe extern "C" fn s50_native_record_v1(ctx: *mut c_void, fd: c_int) -> c_int {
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
pub unsafe extern "C" fn s50_native_record_handle_v1(ctx: *mut c_void, handle: *mut c_void) -> c_int {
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

impl Session {
    fn record(&self, power: bool, run: impl FnOnce(Option<crate::telemetry::Recorder>) -> Result<(), String>) -> Result<(), String> {
        let file = self.lock().recording.take();
        let Some(file) = file else { return run(None) };
        let (recorder, writer) = crate::telemetry::start(file, power)?;
        // The host may unload the runtime immediately after the ABI returns.
        // Join the file thread even if the producer unwinds.
        let result = catch_unwind(AssertUnwindSafe(|| run(Some(recorder))));
        let flushed = writer.finish();
        match result {
            Ok(status) => status.and(flushed),
            Err(payload) => std::panic::resume_unwind(payload),
        }
    }
}

/// `ctx` must be a live create result and `bytes` readable for `len` bytes.
/// A successful send copies one UTF-8 command, with an optional line ending.
/// Commands are at most 4096 bytes, except a `lidar` scene command, which
/// may be as long as a scene.
#[no_mangle]
pub unsafe extern "C" fn s50_native_send_v1(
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

// All native modes share the same one-shot session. A busy attempt does
// not consume the session or its queued commands.
fn run_session(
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
pub unsafe extern "C" fn s50_native_run_oem_v1(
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
        let (options, processors, robot, map_saving) = {
            let inbox = session.lock();
            (inbox.options.clone(), inbox.processors.clone(), inbox.board_robot.clone(), inbox.map_saving)
        };
        // A board without its own selection takes the launcher's default.
        // A bad default is this caller's error, not the host process's end.
        if robot.0.is_none() {
            crate::robot::try_selected()?;
        }
        let power = options.board_power();
        let nodes = processors.nodes();
        let (root, kernel, unicorn_lib, shim_dir, worker) = if nodes.ap.is_some() {
            Default::default()
        } else {
            let kernel = match processors.ap {
                Processor::Image(image) => Some(image),
                _ if kernel.is_null() => None,
                _ => Some(unsafe { path(kernel, "kernel")? }),
            };
            (unsafe { path(root, "root")? }, kernel, unsafe { path(unicorn_lib, "unicornLib")? },
                unsafe { path(shim_dir, "shimDir")? }, options.worker)
        };
        let firmware = match processors.mcu {
            Processor::Library(_) => PathBuf::new(),
            Processor::Image(image) => image,
            Processor::Inherit => unsafe { path(firmware, "firmware")? },
        };
        let config = r16::Config {
            robot, nodes, root, kernel, firmware, unicorn_lib, shim_dir, worker,
            scene: scene_command(unsafe { text(scene_command_ptr, "sceneCommand", MAX_SCENE)? })?,
            magnetic_field_ut: None,
            seconds: duration(seconds)?,
            auto_clean: auto_clean != 0,
            // The desktop shows the robot at its own speed, never faster.
            realtime: true,
            // Linux and the MCU each run on their own thread at the same time.
            parallel: true,
            // The app asks with the `trace on` command when it wants the events.
            trace: false,
            trace_duty: false,
            // The C ABI v1 has no such parameter: the default speed (N = 4).
            ap_speed: r16::ApSpeed::default(),
            map_saving,
        };
        let mut next = || session.next();
        session.record(power, |recorder| r16::run_publishing(config, r16::Publish::default(), recorder, out, &mut next))
    })
}

/// "Map saving" for this session's board run: 0 off (the default), 1 on. Same
/// lifetime and status conventions as s50_native_processor_v1.
/// See native-options.h.
#[no_mangle]
pub unsafe extern "C" fn s50_native_board_map_saving_v1(ctx: *mut c_void, on: u32) -> c_int {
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

/// Select the SDF for this S50 board launch only. Same lifetime and status
/// conventions as s50_native_processor_v1. See native-options.h.
#[no_mangle]
pub unsafe extern "C" fn s50_native_board_robot_v1(ctx: *mut c_void, name: *const c_char) -> c_int {
    let Some(session) = (unsafe { ctx.cast::<Session>().as_ref() }) else { return ERROR };
    catch_unwind(AssertUnwindSafe(|| {
        let mut inbox = session.lock();
        if inbox.closed { return CLOSED; }
        if inbox.started { return BUSY; }
        let choice = if name.is_null() {
            None
        } else {
            let Ok(name) = (unsafe { text(name, "robot", MAX_PATH) }) else { return ERROR };
            let Ok(robot) = sil::native::Graph::resolve(Some(name)) else { return ERROR };
            if robot.name != "roborock_s50" { return ERROR; }
            Some(robot)
        };
        inbox.board_robot = crate::robot::BoardRobot(choice);
        OK
    })).unwrap_or(PANIC)
}

/// Select the SDF for this native firmware session, before starting it.
/// A NULL name restores --robot / S50_ROBOT / S50 precedence for this context.
/// The chosen SDF is resolved and owned by the session before this returns.
///
/// # Safety
/// ctx must be a live create result. A non-null name is a NUL-terminated
/// UTF-8 robot ID or SDF file path borrowed for this call.
#[no_mangle]
pub unsafe extern "C" fn s50_native_sil_robot_v1(ctx: *mut c_void, name: *const c_char) -> c_int {
    let Some(session) = (unsafe { ctx.cast::<Session>().as_ref() }) else { return ERROR };
    catch_unwind(AssertUnwindSafe(|| {
        let mut inbox = session.lock();
        if inbox.closed { return CLOSED; }
        if inbox.started { return BUSY; }
        let choice = if name.is_null() {
            None
        } else {
            let Ok(name) = (unsafe { text(name, "robot", MAX_PATH) }) else { return ERROR };
            let Ok(robot) = sil::native::Graph::resolve(Some(name)) else { return ERROR };
            Some(robot)
        };
        inbox.sil_robot = choice;
        OK
    })).unwrap_or(ERROR)
}

/// Run trusted native plugins synchronously. A direct AP uses a NULL or empty
/// MCU path. All other paths and the lidar command are NUL-terminated UTF-8.
/// Zero seconds runs continuously until quit. The caller owns all pointers.
#[no_mangle]
pub unsafe extern "C" fn s50_native_run_sil_v1(
    ctx: *mut c_void,
    mcu: *const c_char,
    nav: *const c_char,
    scene: *const c_char,
    seconds: f64,
    output: Option<OutputFn>,
    user: *mut c_void,
) -> c_int {
    let session = unsafe { ctx.cast::<Session>().as_ref() };
    run_session(session, output, user, "SIL_ERROR", |session, out| {
        session.lock().processors.require_unset()?;
        let mcu = if mcu.is_null() || unsafe { *mcu == 0 } { None } else {
            Some(unsafe { path(mcu, "mcuLibrary")? })
        };
        let nav = unsafe { path(nav, "navigationLibrary")? };
        let scene = scene_command(unsafe { text(scene, "sceneCommand", MAX_SCENE)? })?;
        let seconds = duration(seconds)?;
        if seconds.is_some_and(|n| n > 86400.0) {
            return Err("seconds must be in 0..86400".into());
        }
        let mut control = || session.next();
        let robot = match session.lock().sil_robot.take() {
            Some(robot) => robot,
            None => sil::native::Graph::resolve(None)?,
        };
        let graph = sil::native::Graph::new(robot, mcu, nav)?;
        session.record(false, |recorder| sil::run_in_process(&graph, &scene, seconds, recorder, out, &mut control))
    })
}

/// Run the command-driven live bench until quit. The caller supplies a raw
/// STM32 image readable for `len` bytes (8..=256 KiB) and 48 or 64 KiB SRAM.
/// Firmware is copied before boot; no caller-owned storage is retained.
#[no_mangle]
pub unsafe extern "C" fn s50_native_run_bench_v1(
    ctx: *mut c_void,
    image: *const u8,
    len: usize,
    ram_kib: u32,
    output: Option<OutputFn>,
    user: *mut c_void,
) -> c_int {
    let session = unsafe { ctx.cast::<Session>().as_ref() };
    run_session(session, output, user, "BENCH_ERROR", |session, out| {
        session.lock().processors.require_unset()?;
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
        live::serve_stream(&opts, Some(&firmware), commands, out).map_err(|e| e.to_string())?;
        Ok(())
    })
}

/// The simulation's true state, as the physics worker last published it
/// (see `truth.rs`): a read-only side channel that nothing in the simulation
/// waits for or depends on. `out` points to an `S50TruthV1` whose `size`
/// field the caller has set to its `sizeof` (144). Returns 0 with the
/// snapshot stored; `NO_SNAPSHOT` (4), storing nothing, when the newest run
/// has not published yet or the call lost a race with the writer (ask again);
/// 1 for invalid input; -1 on panic. A copy is never torn. Process-wide, with
/// no session handle: the snapshot is the newest physics worker's, so one run
/// at a time is meaningful. Callable from any thread at any rate.
#[no_mangle]
pub unsafe extern "C" fn s50_native_truth_v1(out: *mut crate::truth::TruthV1) -> c_int {
    catch_unwind(|| {
        let Some(out) = (unsafe { out.as_mut() }) else { return ERROR };
        if out.size != crate::truth::SIZE {
            return ERROR;
        }
        match crate::truth::latest() {
            Some(t) => {
                *out = t;
                OK
            }
            None => NO_SNAPSHOT,
        }
    })
    .unwrap_or(PANIC)
}

/// Latest Robot · live inspector row. Same status codes as truth. The caller
/// supplies the size of its RobotLiveV1. Leave the buffer untouched on failure.
///
/// # Safety
/// A non-null, aligned out must point to a writable RobotLiveV1 buffer
/// with its size field initialized, exclusively held for this call.
#[no_mangle]
pub unsafe extern "C" fn s50_native_robot_live_v1(out: *mut crate::robot_live::RobotLiveV1) -> c_int {
    use crate::robot_live::{ROBOT, SIZE};
    catch_unwind(|| {
        if out.is_null() || !out.is_aligned() || unsafe { ptr::addr_of!((*out).size).read() } != SIZE {
            return ERROR;
        }
        let Some(row) = ROBOT.read() else { return NO_SNAPSHOT };
        unsafe { out.write(row) };
        OK
    })
    .unwrap_or(PANIC)
}

// Both exports take a capacity in whole triangles. Reject a bad pointer
// before constructing a Rust slice, including for a zero-length buffer.
unsafe fn soft_output(out: *mut f32, capacity: u32, write: impl FnOnce(&mut [f32]) -> c_int) -> c_int {
    if out.is_null() || !out.is_aligned() {
        return -1;
    }
    if capacity as usize > crate::soft::MAX_TRIANGLES {
        return -2;
    }
    catch_unwind(AssertUnwindSafe(|| {
        let len = capacity as usize * crate::soft_view::STRIDE;
        write(unsafe { std::slice::from_raw_parts_mut(out, len) })
    }))
    .unwrap_or(-1)
}

/// Latest soft geometry for this truth/physics (run, epoch), sampled at
/// 50 Hz of virtual time. Returns the triangle count (0 for an empty
/// scene), -1 for no complete matching sample, null or misaligned output
/// or panic, -2 for insufficient capacity or a capacity above 32768.
/// Ignore the buffer after any negative result. One triangle is ten native
/// floats: kind (1 sack, 2 upholstery), then three xyz vertices in scene
/// metres. Reading has no effect on a run and can never block physics.
///
/// # Safety
/// Supply separate, aligned, initialized and exclusively writable storage
/// for capacity * 10 floats. Capacity is in triangles.
#[no_mangle]
pub unsafe extern "C" fn s50_native_soft_v1(run: u32, epoch: u32, out: *mut f32, capacity: u32) -> c_int {
    unsafe { soft_output(out, capacity, |dst| crate::soft_view::read(run, epoch, dst)) }
}

/// Undeformed geometry of a soft XML file before a run. Same format and
/// result as s50_native_soft_v1. Path and load errors return -1 and send
/// the reason once as UTF-8 to the optional error callback.
/// Does not start a worker, change the scene, or access the live slot.
///
/// # Safety
/// As above. path is a separate, readable NUL-terminated UTF-8 string.
/// The callback and user pointer obey the module's output rules.
#[no_mangle]
pub unsafe extern "C" fn s50_native_soft_preview_v1(
    path: *const c_char,
    out: *mut f32,
    capacity: u32,
    error: Option<OutputFn>,
    user: *mut c_void,
) -> c_int {
    let preview = |dst: &mut [f32]| {
        let result = unsafe { text(path, "soft", MAX_PATH) }.and_then(|p| crate::soft::load(Path::new(p)));
        match result {
            Ok(specs) => {
                let skins: Vec<_> = specs.iter().map(crate::soft::Skin::rest).collect();
                crate::soft_view::preview(&skins, dst)
            }
            Err(reason) => {
                if let Some(callback) = error {
                    let _ = Output { callback, user }.write_all(reason.as_bytes());
                }
                -1
            }
        }
    };
    unsafe { soft_output(out, capacity, preview) }
}

/// Read-only physics history, one S50PhysicsV1 (physics_history.rs) per
/// 2.5 ms of virtual time. Source 0 is the robot run (Linux or native), 1
/// the standalone MCU bench. Each retains 8192 steps (20.48 s) independently.
/// Pass (run, after) = (0, 0) initially, then the last returned run and
/// sequence. A new run starts at sequence 1. Oldest rows are overwritten:
/// *dropped reports how many were missed before the first row of this batch.
/// With after = UINT64_MAX read just the newest row, setting *dropped to 0.
///
/// Returns a count (only that prefix is valid), 0 when empty, caught up or
/// raced by the producer (keep the cursor), -1 for invalid arguments, -2
/// on panic. Any number of threads can read concurrently. The worker never
/// waits for, or consumes data from, a reader.
///
/// # Safety
/// Supply separate, aligned, writable storage for *dropped and capacity
/// rows, with out[0].size initialized to sizeof(S50PhysicsV1) (232).
#[no_mangle]
pub unsafe extern "C" fn s50_native_physics_v1(
    source: u32,
    run: u32,
    after: u64,
    out: *mut crate::physics_history::PhysicsV1,
    capacity: u32,
    dropped: *mut u64,
) -> c_int {
    use crate::physics_history as history;
    catch_unwind(|| {
        let ring = match source {
            0 => &history::ROBOT_HISTORY,
            1 => &history::BENCH_HISTORY,
            _ => return -1,
        };
        if out.is_null() || dropped.is_null() || capacity == 0 || unsafe { (*out).size } != history::SIZE {
            return -1;
        }
        let (count, lost) = ring.read(run, after, capacity as usize, |i, row| unsafe { out.add(i).write(row) });
        unsafe { dropped.write(lost) };
        count as c_int
    })
    .unwrap_or(-2)
}

/// The consumer must join run and finish all sends before this call. No
/// further calls using this handle are allowed. A null handle is a no-op.
#[no_mangle]
pub unsafe extern "C" fn s50_native_free_v1(ctx: *mut c_void) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !ctx.is_null() {
            unsafe { drop(Box::from_raw(ctx.cast::<Session>())) };
        }
    }));
}

pub(crate) fn read_bounded(path: &PathBuf) -> Result<String, String> {
    let file = File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut text = String::new();
    file.take(MAX_SCENE as u64 + 1)
        .read_to_string(&mut text)
        .map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(text)
}

/// Raw text of each member of a JSON object, without interpreting values.
fn json_members(text: &str) -> Result<Vec<(&str, &str)>, String> {
    let bytes = text.as_bytes();
    let invalid = || "invalid scene JSON".to_string();
    let skip = |mut i: usize| {
        while bytes.get(i).is_some_and(u8::is_ascii_whitespace) {
            i += 1;
        }
        i
    };
    // Index just past the closing quote of the string that starts at `i`.
    let string_end = |mut i: usize| -> Result<usize, String> {
        i += 1;
        loop {
            match bytes.get(i).ok_or_else(invalid)? {
                b'"' => return Ok(i + 1),
                b'\\' => i += 2,
                _ => i += 1,
            }
        }
    };
    let mut i = skip(0);
    if bytes.get(i) != Some(&b'{') {
        return Err(invalid());
    }
    let mut members = Vec::new();
    i = skip(i + 1);
    if bytes.get(i) == Some(&b'}') {
        return Ok(members);
    }
    loop {
        if bytes.get(i) != Some(&b'"') {
            return Err(invalid());
        }
        let key_end = string_end(i)?;
        let key = &text[i + 1..key_end - 1];
        i = skip(key_end);
        if bytes.get(i) != Some(&b':') {
            return Err(invalid());
        }
        let start = skip(i + 1);
        let mut depth = 0usize;
        i = start;
        loop {
            match bytes.get(i).ok_or_else(invalid)? {
                b'"' => {
                    i = string_end(i)?;
                    continue;
                }
                b'[' | b'{' => depth += 1,
                b']' | b'}' if depth > 0 => depth -= 1,
                b',' | b'}' if depth == 0 => break,
                b']' => return Err(invalid()),
                _ => {}
            }
            i += 1;
        }
        members.push((key, text[start..i].trim_end()));
        if bytes[i] == b'}' {
            return Ok(members);
        }
        i = skip(i + 1);
    }
}

/// The decoded text of a JSON string value, quotes included in `raw`.
fn json_string(raw: &str) -> Option<String> {
    let inner = raw.strip_prefix('"')?.strip_suffix('"')?;
    let mut out = String::with_capacity(inner.len());
    let mut chars = inner.chars();
    let hex = |chars: &mut std::str::Chars| -> Option<u32> {
        let digits: String = chars.by_ref().take(4).collect();
        (digits.len() == 4).then(|| u32::from_str_radix(&digits, 16).ok()).flatten()
    };
    while let Some(c) = chars.next() {
        if c != '\\' {
            out.push(c);
            continue;
        }
        out.push(match chars.next()? {
            '"' => '"',
            '\\' => '\\',
            '/' => '/',
            'b' => '\u{8}',
            'f' => '\u{c}',
            'n' => '\n',
            'r' => '\r',
            't' => '\t',
            'u' => {
                let high = hex(&mut chars)?;
                let code = if (0xD800..0xDC00).contains(&high) {
                    if chars.next()? != '\\' || chars.next()? != 'u' {
                        return None;
                    }
                    let low = hex(&mut chars)?;
                    if !(0xDC00..0xE000).contains(&low) {
                        return None;
                    }
                    0x10000 + ((high - 0xD800) << 10) + (low - 0xDC00)
                } else {
                    high
                };
                char::from_u32(code)?
            }
            _ => return None,
        });
    }
    Some(out)
}

/// [`scene_from_json_in`] with geometry paths left as the file has them.
#[cfg(test)]
pub(crate) fn scene_from_json(text: &str) -> Result<String, String> {
    scene_from_json_in(text, Path::new(""))
}

/// The `lidar …` command for a grid scene file:
/// grid size and resolution, the dock approach pose and the step edge, and
/// the optional mesh, surface, soft body and dock geometry (see
/// `ground`), relative paths taken from `base`, the scene file's directory.
pub(crate) fn scene_from_json_in(text: &str, base: &Path) -> Result<String, String> {
    let members = json_members(text)?;
    let raw = |key: &str| members.iter().find(|(k, _)| *k == key).map(|(_, v)| *v);
    let number = |key: &str| -> Result<&str, String> {
        let value = raw(key).ok_or_else(|| format!("scene has no {key}"))?;
        value.parse::<f64>().map(|_| value).map_err(|_| format!("scene {key} is not a number"))
    };
    let list = |key: &str| -> Result<Option<Vec<&str>>, String> {
        let Some(value) = raw(key) else { return Ok(None) };
        let inner = value
            .strip_prefix('[')
            .and_then(|v| v.strip_suffix(']'))
            .ok_or_else(|| format!("scene {key} is not a list"))?;
        let items: Vec<&str> = inner.split(',').map(str::trim).collect();
        if items.iter().any(|item| item.parse::<f64>().is_err()) {
            return Err(format!("scene {key} is not a list of numbers"));
        }
        Ok(Some(items))
    };
    let grid = raw("grid")
        .and_then(|v| v.strip_prefix('"'))
        .and_then(|v| v.strip_suffix('"'))
        .filter(|v| !v.contains(['\\', ' ']))
        .ok_or("scene has no grid")?;
    let dock = list("dockApproach")?.unwrap_or_else(|| vec!["0"; 3]);
    let drop = list("drop")?.unwrap_or_else(|| vec!["0"; 4]);
    if dock.len() != 3 || !matches!(drop.len(), 2 | 4) {
        return Err("scene dock approach or step edge has the wrong length".into());
    }
    let (bx, by) = if drop.len() == 4 { (drop[2], drop[3]) } else { (drop[0], drop[1]) };
    let path = |key: &str| -> Result<Option<PathBuf>, String> {
        let Some(value) = raw(key) else { return Ok(None) };
        let text = json_string(value).filter(|t| !t.is_empty()).ok_or_else(|| format!("scene {key} is not a path"))?;
        Ok(Some(PathBuf::from(text)))
    };
    // A legacy dock marker alone remains inert. Only a file opts in.
    let station = if let Some(file) = path("dockFile")? {
        let coords = list("dock")?.ok_or("dockFile requires a dock pose")?;
        let [x, y, yaw] = coords.as_slice() else { return Err("expected dock [x,y,yaw]".into()) };
        let at = [x, y, yaw].map(|v| v.parse::<f64>().expect("validated by list"));
        if !at.into_iter().all(f64::is_finite) { return Err("invalid dock pose".into()); }
        Some(crate::dock::Placement { file, at })
    } else { None };
    if members.iter().filter(|(k, _)| *k == "magneticFieldUt").count() > 1 {
        return Err("the scene names its magneticFieldUt twice".into());
    }
    let extras = crate::ground::SceneExtras {
        ground: crate::ground::GroundSpec { mesh: path("mesh")?, surface: path("surface")?, soft: path("soft")?, dock: station },
        magnetic_field_ut: list("magneticFieldUt")?.map(|items| items.join(",").parse()).transpose()?,
    };
    scene_command(&format!(
        "lidar {} {} {} {} {} {} {grid} {} {} {bx} {by}{}",
        number("width")?,
        number("height")?,
        number("cell")?,
        dock[0],
        dock[1],
        dock[2],
        drop[0],
        drop[1],
        extras.words_in(base)?,
    ))
}

/// The `lidar …` command for a scene file: the JSON scene format, or a file
/// that already holds the command. Relative geometry paths are taken from
/// the file's directory.
pub(crate) fn scene_file(path: &Path) -> Result<String, String> {
    let text = read_bounded(&path.to_path_buf())?;
    let base = path.parent().unwrap_or(Path::new(""));
    let at = |e: String| format!("{}: {e}", path.display());
    if text.trim_start().starts_with("lidar ") {
        let line = scene_command(text.trim()).map_err(at)?;
        let (line, extras) = crate::ground::SceneExtras::split(&line).map_err(at)?;
        Ok(format!("{line}{}", extras.words_in(base).map_err(at)?))
    } else {
        scene_from_json_in(&text, base).map_err(at)
    }
}

/// Write the `lidar …` command for the scene file at `path` (see
/// [`scene_file`]) through `output`, as one call without a line ending.
/// On failure the reason goes through `output` instead, and the status is
/// 1. The app builds the command with this rather than reading the scene
/// itself, so that a scene's geometry reaches the engine as it does from
/// the command line.
#[no_mangle]
pub unsafe extern "C" fn s50_native_scene_command_v1(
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

fn cli_config() -> Result<(r16::Config, r16::Publish), String> {
    config_from(std::env::args_os().skip(1))
}

fn config_from(
    args: impl Iterator<Item = std::ffi::OsString>,
) -> Result<(r16::Config, r16::Publish), String> {
    let mut args = args.peekable();
    let mut root = None;
    let mut kernel = None;
    let mut firmware = None;
    let mut scene_file = None;
    let mut scene_json = None;
    let mut magnetic_field_ut = None;
    let mut unicorn_lib = None;
    let mut shim_dir = None;
    let mut worker = None;
    let mut seconds = None;
    let mut auto_clean = false;
    let mut realtime = false;
    let mut parallel = true;
    let mut trace = false;
    let mut trace_duty = false;
    let mut record_slam: Option<PathBuf> = None;
    let mut ap_speed = r16::ApSpeed::default();
    let mut map_saving = false;
    let mut publish = r16::Publish::default();
    while let Some(arg) = args.next() {
        let flag = arg.to_str().ok_or("invalid option encoding")?;
        match flag {
            "--r16-native" => {}
            // The model is chosen once per process by robot::active(); check
            // the value here so a bad one fails before the worker starts.
            "--robot" => {
                let value = args.next().and_then(|v| v.into_string().ok()).filter(|v| !v.is_empty());
                crate::robot::resolve_value(&value.ok_or("--robot ID|FILE")?)?;
            }
            // The legacy runner accepts a worker executable. The native peer
            // is in-process, so accept the compatibility argument but never
            // execute it. Also accept --worker as a standalone mode switch.
            "--worker" => {
                if args.peek().is_some_and(|v| !v.to_string_lossy().starts_with("--")) {
                    args.next();
                }
            }
            "--auto-clean" => auto_clean = true,
            "--magnetic-field-ut" => {
                let value = args.next().and_then(|v| v.into_string().ok())
                    .ok_or("--magnetic-field-ut needs UTF-8 X,Y,Z")?;
                magnetic_field_ut = Some(value.parse()?);
            }
            "--trace-mcu" => trace = true,
            // The phone app's "Map saving" on the fresh data partition.
            "--map-saving" => map_saving = true,
            // Write what the AP receives, with the true pose, to FILE (slam_record.rs).
            "--record-slam" => {
                record_slam = Some(PathBuf::from(args.next().filter(|v| !v.is_empty()).ok_or("--record-slam FILE")?));
            }
            // Per physics span: the duty applied, the pose after it, and
            // whether the duty changed inside it, on stderr (see motion.rs).
            "--trace-duty" => trace_duty = true,
            // The robot's own map every SECONDS of virtual time (r16::RobotMap).
            "--robot-map" => {
                let value = args.next().and_then(|v| v.into_string().ok()).unwrap_or_default();
                publish.robot_map = r16::robot_map_period(&value).map_err(|e| format!("--{e}"))?;
            }
            // Unattended runs go as fast as the host allows unless asked.
            "--pace" => {
                realtime = match args.next().as_deref().and_then(|v| v.to_str()) {
                    Some("realtime") => true,
                    Some("legacy") => false,
                    _ => return Err("--pace legacy|realtime".into()),
                }
            }
            // Parallel runs the MCU beside the AP and delivers AP bytes one
            // slice later. Serial is the timeline of the reference run.
            "--sync" => {
                parallel = match args.next().as_deref().and_then(|v| v.to_str()) {
                    Some("parallel") => true,
                    Some("serial") => false,
                    _ => return Err("--sync serial|parallel".into()),
                }
            }
            // Experimental: guest code per 0.5 ms slice, as a multiple of the
            // model's 400,000 bytes.
            "--ap-speed" => {
                let value = args.next().and_then(|v| v.into_string().ok()).ok_or("--ap-speed N")?;
                ap_speed = r16::ApSpeed::parse(&value)?;
            }
            "--seconds" => {
                let value = args.next().ok_or("--seconds N")?;
                let n = value.to_str().and_then(|s| s.parse::<f64>().ok()).ok_or("--seconds N")?;
                seconds = duration(n)?;
            }
            "--root" | "--linux-image" | "--firmware" | "--scene" | "--scene-command"
            | "--unicorn-library" | "--shim-dir" | "--unicorn-worker" => {
                let value = args.next().ok_or_else(|| format!("{flag} requires a path"))?;
                if value.is_empty() || value.to_string_lossy().starts_with("--") {
                    return Err(format!("{flag} requires a path"));
                }
                let slot = match flag {
                    "--root" => &mut root,
                    "--linux-image" => &mut kernel,
                    "--firmware" => &mut firmware,
                    "--scene" => &mut scene_json,
                    "--scene-command" => &mut scene_file,
                    "--unicorn-library" => &mut unicorn_lib,
                    // The worker executable; by default the one beside s50.
                    "--unicorn-worker" => &mut worker,
                    _ => &mut shim_dir,
                };
                *slot = Some(PathBuf::from(value));
            }
            _ => return Err(format!("unknown native option {flag}")),
        }
    }
    if let Some(path) = record_slam {
        let from = scene_json.as_ref().or(scene_file.as_ref()).ok_or("--record-slam needs a scene file")?;
        let name = from.file_name().map_or_else(String::new, |n| n.to_string_lossy().into_owned());
        publish.record_slam = Some((path, name));
    }
    let scene = match (scene_json, scene_file) {
        (Some(file), None) | (None, Some(file)) => self::scene_file(&file)?,
        _ => return Err("--scene SCENE.json or --scene-command FILE required".into()),
    };
    let config = r16::Config {
        robot: Default::default(),
        nodes: Default::default(),
        root: root.ok_or("--root DIR required")?,
        kernel,
        firmware: firmware.ok_or("--firmware FILE required")?,
        scene,
        magnetic_field_ut,
        unicorn_lib: unicorn_lib.ok_or("--unicorn-library FILE required")?,
        shim_dir: shim_dir.ok_or("--shim-dir DIR required")?,
        worker,
        seconds,
        auto_clean,
        realtime,
        parallel,
        trace,
        trace_duty,
        ap_speed,
        map_saving,
    };
    Ok((config, publish))
}

pub(crate) fn cli() -> Result<(), String> {
    let (config, publish) = cli_config()?;
    let (tx, rx) = mpsc::sync_channel(QUEUE_CAPACITY);
    std::thread::Builder::new()
        .name("s50-r16-input".into())
        .spawn(move || {
            let mut input = io::stdin().lock();
            loop {
                let mut line = String::new();
                match (&mut input).take(MAX_COMMAND as u64 + 1).read_line(&mut line) {
                    Ok(0) => break,
                    Ok(n) if n <= MAX_COMMAND => {}
                    Ok(_) => {
                        eprintln!("R16_NATIVE_ERROR control command too long");
                        let _ = tx.send(String::from("quit"));
                        break;
                    }
                    Err(err) => {
                        eprintln!("R16_NATIVE_ERROR stdin: {err}");
                        let _ = tx.send(String::from("quit"));
                        break;
                    }
                }
                let Ok(command) = command_line(&line) else {
                    eprintln!("R16_NATIVE_ERROR invalid control command");
                    continue;
                };
                if tx.send(command.to_owned()).is_err() || command == "quit" {
                    break;
                }
            }
        })
        .map_err(|e| format!("cannot start control reader: {e}"))?;
    // EOF is not quit: unattended boot tests commonly use /dev/null.
    let mut next = || rx.try_recv().ok();
    let mut stdout = io::stdout().lock();
    r16::run_publishing(config, publish, None, &mut stdout, &mut next).map_err(|e| e.to_string())?;
    stdout.flush().map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn soft_exports_reject_invalid_buffers_before_writing() {
        let mut storage = [17_f32; 11];
        let aligned = storage.as_mut_ptr();
        let misaligned = aligned.cast::<u8>().wrapping_add(1).cast::<f32>();
        let excess = crate::soft::MAX_TRIANGLES as u32 + 1;
        for (out, capacity, result) in [(ptr::null_mut(), 1, -1), (misaligned, 1, -1), (aligned, excess, -2)] {
            unsafe {
                assert_eq!(s50_native_soft_v1(0, 0, out, capacity), result);
                assert_eq!(s50_native_soft_preview_v1(ptr::null(), out, capacity, None, ptr::null_mut()), result);
            }
        }
        assert_eq!(storage, [17.; 11]);
    }

    #[test]
    fn soft_preview_reports_oversize_file_and_short_buffer() {
        unsafe extern "C" fn collect(user: *mut c_void, bytes: *const u8, len: usize) {
            let out = unsafe { &mut *user.cast::<Vec<u8>>() };
            out.extend_from_slice(unsafe { std::slice::from_raw_parts(bytes, len) });
        }
        let file = std::env::temp_dir().join(format!("preview-{}.xml", std::process::id()));
        let path = std::ffi::CString::new(file.to_str().unwrap()).unwrap();
        let mut xml = br#"<soft><sack center="1 1 0.25" size="1 1 0.64"/></soft>"#.to_vec();
        let mut out = vec![0.; crate::soft::MAX_TRIANGLES * crate::soft_view::STRIDE];
        let mut message = Vec::<u8>::new();
        let mut preview = |capacity| unsafe {
            s50_native_soft_preview_v1(
                path.as_ptr(), out.as_mut_ptr(), capacity, Some(collect), (&mut message as *mut Vec<u8>).cast(),
            )
        };
        std::fs::write(&file, &xml).unwrap();
        assert_eq!(preview(1), -2);
        let capacity = crate::soft::MAX_TRIANGLES as u32;
        assert!(preview(capacity) > 0);
        // Keep the XML valid right up to and beyond the byte limit.
        xml.resize(crate::soft::MAX_FILE as usize + 1, b' ');
        std::fs::write(&file, xml).unwrap();
        assert_eq!(preview(capacity), -1);
        std::fs::remove_file(&file).unwrap();
        let text = String::from_utf8(message).unwrap();
        assert!(text.contains(file.to_str().unwrap()) && text.contains("<soft>"), "{text}");
    }

    #[test]
    fn robot_live_rejects_bad_buffers_without_writing() {
        use crate::robot_live::RobotLiveV1;
        let mut row = RobotLiveV1 { size: 144, sequence: 17, ..Default::default() };
        let original = row;
        unsafe {
            assert_eq!(s50_native_robot_live_v1(ptr::null_mut()), ERROR);
            assert_eq!(s50_native_robot_live_v1(&mut row), ERROR);
            assert_eq!(s50_native_robot_live_v1(ptr::addr_of_mut!(row).byte_add(1)), ERROR);
        }
        assert_eq!(row, original);
    }

    #[test]
    fn physics_history_rejects_bad_buffers_and_sources() {
        use crate::physics_history::{PhysicsV1, SIZE};
        let mut row = PhysicsV1::default();
        let mut dropped = 99;
        unsafe {
            assert_eq!(s50_native_physics_v1(0, 0, 0, &mut row, 1, &mut dropped), -1);
            row.size = SIZE;
            assert_eq!(s50_native_physics_v1(0, 0, 0, ptr::null_mut(), 1, &mut dropped), -1);
            assert_eq!(s50_native_physics_v1(0, 0, 0, &mut row, 0, &mut dropped), -1);
            assert_eq!(s50_native_physics_v1(0, 0, 0, &mut row, 1, ptr::null_mut()), -1);
            assert_eq!(s50_native_physics_v1(2, 0, 0, &mut row, 1, &mut dropped), -1);
            assert_eq!(dropped, 99);
        }
    }

    fn native_args(extra: &[&str]) -> Result<(), String> {
        let base = ["--r16-native", "--root", "r", "--firmware", "f", "--scene-command", "s", "--unicorn-library", "u", "--shim-dir", "d"];
        config_from(base.iter().chain(extra).map(std::ffi::OsString::from)).map(drop)
    }

    #[test]
    fn the_native_parser_accepts_robot_by_id_or_file_and_rejects_bad_values() {
        // The scene file does not exist, so a parse that gets through the
        // options stops with that error, never with an option error.
        let scene_error = native_args(&[]).unwrap_err();
        let missing = std::fs::read_to_string("s").unwrap_err();
        assert_eq!(missing.kind(), std::io::ErrorKind::NotFound);
        assert_eq!(scene_error, format!("s: {missing}"));
        let file = format!("{}/../../robots/roborock-s6-pure.sdf", env!("CARGO_MANIFEST_DIR"));
        for value in ["roborock-s6-pure", "ROBOROCK_S50", file.as_str()] {
            assert_eq!(native_args(&["--robot", value]).unwrap_err(), scene_error, "{value}");
        }
        let e = native_args(&["--robot", "nonsense"]).unwrap_err();
        assert!(e.contains("not a built-in model") && e.contains("not an existing file"), "{e}");
        assert_eq!(native_args(&["--robot"]).unwrap_err(), "--robot ID|FILE");
        assert_eq!(native_args(&["--robot", "roborock-s50", "--bogus"]).unwrap_err(), "unknown native option --bogus");
    }

    #[test]
    fn the_native_parser_takes_a_robot_map_period() {
        let scene_error = native_args(&[]).unwrap_err();
        for value in ["2", "0.1", "3600", "off"] {
            assert_eq!(native_args(&["--robot-map", value]).unwrap_err(), scene_error, "{value}");
        }
        for bad in [&["--robot-map", "0"][..], &["--robot-map", "0.05"], &["--robot-map", "nan"], &["--robot-map"]] {
            assert_eq!(native_args(bad).unwrap_err(), "--robot-map SECONDS (0.1 to 3600) or off", "{bad:?}");
        }
        assert_eq!(r16::robot_map_period("2.5"), Ok(Some(2.5)));
        assert_eq!(r16::robot_map_period("off"), Ok(None));
    }

    #[test]
    fn bounded_fifo_preserves_controls_and_reserves_shutdown() {
        let session = Session::default();
        for i in 0..QUEUE_CAPACITY {
            assert_eq!(session.send(&format!("button {i}")), OK);
        }
        assert_eq!(session.send("pause"), BUSY);
        assert_eq!(session.send("quit"), OK);
        assert_eq!(session.send("quit"), BUSY);
        for i in 0..QUEUE_CAPACITY {
            assert_eq!(session.next(), Some(format!("button {i}")));
        }
        assert_eq!(session.next().as_deref(), Some("quit"));
        assert_eq!(session.next(), None);
        drop(Running(&session));
        assert_eq!(session.send("resume"), CLOSED);
    }

    #[test]
    fn blocking_inbox_preserves_fifo_and_wakes_on_close() {
        let session = Session::default();
        std::thread::scope(|scope| {
            let reader = scope.spawn(|| session.wait_next());
            assert_eq!(session.send("state"), OK);
            assert_eq!(session.send("quit"), OK);
            assert_eq!(reader.join().unwrap().as_deref(), Some("state"));
            assert_eq!(session.wait_next().as_deref(), Some("quit"));
            let reader = scope.spawn(|| session.wait_next());
            drop(Running(&session));
            assert_eq!(reader.join().unwrap(), None);
        });
    }

    #[cfg(unix)]
    #[test]
    fn telemetry_closes_the_descriptor_before_returning_even_on_panic() {
        use std::os::{fd::AsRawFd, unix::net::UnixStream};
        for crash in [true, false] {
            let session = Session::default();
            let ctx = std::ptr::from_ref(&session).cast_mut().cast();
            let (mut reader, writer) = UnixStream::pair().unwrap();
            unsafe {
                assert_eq!(s50_native_record_v1(ctx, writer.as_raw_fd()), OK);
                assert_eq!(s50_native_record_v1(ctx, writer.as_raw_fd()), BUSY);
            }
            drop(writer);
            let result = catch_unwind(AssertUnwindSafe(|| {
                session.record(false, |mut rec| {
                    rec.as_mut().unwrap().digital(1, 0);
                    if crash { panic!("synthetic producer failure"); }
                    Ok(())
                })
            }));
            assert_eq!(result.is_err(), crash);
            if let Ok(status) = result { status.unwrap(); }
            // No writer may survive a call into the dynamically loaded library.
            reader.set_nonblocking(true).unwrap();
            let mut data = Vec::new();
            reader.read_to_end(&mut data).unwrap();
            assert!(data.starts_with(b"RSimTLM1"));
            assert_eq!(data.ends_with(b"RSimIDX1"), !crash);
        }
    }

    #[test]
    fn processor_choices_are_per_role_atomic_and_prestart_only() {
        use super::{Processor, s50_native_processor_v1 as select};
        use crate::nodes::{AP, MCU};
        use std::{ffi::CString, ptr::null};
        let s = Session::default();
        let ctx = (&s as *const Session).cast_mut().cast();
        let name = CString::new("demo").unwrap();
        unsafe {
            assert_eq!(select(ctx, AP, 2, name.as_ptr()), OK);
            assert_eq!(select(ctx, MCU, 1, name.as_ptr()), OK);
            assert!(s.lock().processors.nodes().custom_serial);
            assert_eq!(select(ctx, MCU, 0, name.as_ptr()), ERROR);
            assert_eq!(select(ctx, AP, 9, name.as_ptr()), ERROR);
            assert_eq!(select(ctx, 3, 1, name.as_ptr()), ERROR);
            assert_eq!(select(ctx, MCU, 1, null()), ERROR);
            assert_eq!(select(ctx, MCU, 2, null()), ERROR);
            drop(name);
            assert!(matches!(s.lock().processors.mcu, Processor::Image(ref path) if path == Path::new("demo")));
            assert!(s.lock().processors.require_unset().is_err());
            assert_eq!(select(ctx, MCU, 0, null()), OK);
            let nodes = s.lock().processors.nodes();
            assert_eq!(nodes.ap.as_deref(), Some(Path::new("demo")));
            assert!(!nodes.custom_serial && nodes.mcu.is_none());
            assert_eq!(select(ctx, AP, 0, null()), OK);
            assert!(s.lock().processors.require_unset().is_ok());
            s.lock().started = true;
            assert_eq!(select(ctx, AP, 0, null()), BUSY);
            s.lock().closed = true;
            assert_eq!(select(ctx, AP, 0, null()), CLOSED);
        }
    }

    #[test]
    fn run_options_are_atomic_owned_and_prestart_only() {
        let ctx = s50_native_create_v1();
        assert!(!ctx.is_null());
        unsafe {
            let session = &*ctx.cast::<Session>();
            assert_eq!(session.lock().options.power, None);
            assert_eq!(s50_native_run_options_v1(ptr::null_mut(), 0, ptr::null()), ERROR);
            let mut worker = b"example/worker\0".to_vec();
            assert_eq!(s50_native_run_options_v1(ctx, 1, worker.as_ptr().cast()), OK);
            worker.fill(0);
            assert_eq!(s50_native_run_options_v1(ctx, 3, ptr::null()), ERROR);
            assert_eq!(s50_native_run_options_v1(ctx, 0, c"".as_ptr()), ERROR);
            assert_eq!(s50_native_run_options_v1(ctx, 0, c"\xff".as_ptr()), ERROR);
            let options = session.lock().options.clone();
            assert_eq!(options.power, Some(true));
            assert_eq!(options.worker, Some(PathBuf::from("example/worker")));
            assert_eq!(s50_native_run_options_v1(ctx, 2, ptr::null()), OK);
            let options = session.lock().options.clone();
            assert_eq!(options.power, None);
            assert!(options.worker.is_none());
            assert_eq!(options.board_power(), std::env::var_os("S50_TELEMETRY_POWER").is_some_and(|v| v == "1"));
            session.lock().started = true;
            assert_eq!(s50_native_run_options_v1(ctx, 0, ptr::null()), BUSY);
            session.lock().closed = true;
            assert_eq!(s50_native_run_options_v1(ctx, 0, ptr::null()), CLOSED);
            s50_native_free_v1(ctx);
        }
    }

    #[test]
    fn run_options_separate_simultaneous_recorders_and_worker_paths() {
        // This exercises the same file attachment and recorder as a board run.
        // No firmware is loaded and no worker process is started.
        let barrier = std::sync::Barrier::new(2);
        let fixture = |extended: bool| {
            let path = std::env::temp_dir().join(format!(
                "sim-options-{}-{}-{extended}.tlm", std::process::id(),
                std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_nanos()
            ));
            let file = std::fs::OpenOptions::new().create_new(true).write(true).open(&path).unwrap();
            let ctx = s50_native_create_v1();
            let worker = if extended { c"custom-worker" } else { c"other-worker" };
            unsafe {
                assert_eq!(s50_native_run_options_v1(ctx, extended.into(), worker.as_ptr()), OK);
                #[cfg(unix)] {
                    use std::os::fd::AsRawFd;
                    assert_eq!(s50_native_record_v1(ctx, file.as_raw_fd()), OK);
                }
                #[cfg(windows)] {
                    use std::os::windows::io::AsRawHandle;
                    assert_eq!(s50_native_record_handle_v1(ctx, file.as_raw_handle()), OK);
                }
            }
            drop(file);
            let s = unsafe { &*ctx.cast::<Session>() };
            barrier.wait();
            let options = s.lock().options.clone();
            assert_eq!(options.worker, Some(PathBuf::from(worker.to_str().unwrap())));
            s.record(options.board_power(), |mut r| {
                let r = r.as_mut().unwrap();
                // Both writers are live at this barrier, with independent files.
                barrier.wait();
                assert_eq!(r.extended(), extended);
                let mut bench = crate::Bench::default();
                bench.mcu.init();
                r.digital(0, u32::from(extended));
                r.power(0, [0.; 2], &crate::motors::Feedback::default(), None, &bench.mcu);
                Ok(())
            }).unwrap();
            unsafe { s50_native_free_v1(ctx) };
            let data = std::fs::read(&path).unwrap();
            std::fs::remove_file(path).unwrap();
            assert_eq!(&data[..8], if extended { b"RSimTLM2" } else { b"RSimTLM1" });
            assert_eq!(data[16], 3);
            assert_eq!(data[36], u8::from(extended));
            assert_eq!(data[40], if extended { 5 } else { 255 });
            if extended { assert_eq!(data[132], 255); }
            assert!(data.ends_with(b"RSimIDX1"));
        };
        std::thread::scope(|scope| {
            scope.spawn(|| fixture(false));
            scope.spawn(|| fixture(true));
        });
    }

    #[test]
    fn rejects_invalid_abi_shapes() {
        let ctx = s50_native_create_v1();
        assert!(!ctx.is_null());
        unsafe {
            assert_eq!(s50_native_send_v1(ctx, ptr::null(), 1), ERROR);
            assert_eq!(s50_native_send_v1(ctx, b"x".as_ptr(), usize::MAX), ERROR);
            assert_eq!(s50_native_send_v1(ctx, b"x".as_ptr(), 0), ERROR);
            assert_eq!(s50_native_send_v1(ctx, b"\xff".as_ptr(), 1), ERROR);
            assert_eq!(s50_native_send_v1(ctx, b"a\nb".as_ptr(), 3), ERROR);
            assert_eq!(s50_native_send_v1(ctx, b"quit\n".as_ptr(), 5), OK);
            s50_native_free_v1(ctx);
            s50_native_free_v1(ptr::null_mut());
        }
    }

    #[test]
    fn dock_file_is_relative_and_requires_a_pose_but_legacy_markers_are_inert() {
        let scene = r#"{"width":1,"height":1,"cell":4,"grid":".","dockApproach":[1,2,3],"dock":[0,1.5,0]}"#;
        let old = scene_from_json(scene).unwrap();
        let file = scene.replace('}', r#","dockFile":"base 1.sdf"}"#);
        let new = scene_from_json_in(&file, Path::new("/model")).unwrap();
        let (grid, spec) = crate::ground::GroundSpec::split(&new).unwrap();
        assert_eq!(grid, old);
        let dock = spec.dock.unwrap();
        assert_eq!(dock.file, Path::new("/model/base 1.sdf"));
        assert_eq!(dock.at, [0.,1.5,0.]);
        assert!(scene_from_json(&file.replace(r#","dock":[0,1.5,0]"#, "")).is_err());
    }

    #[test]
    fn supplied_dock_scene_starts_seated_with_both_inner_beams() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/dock-s50.json");
        let command = scene_file(&path).unwrap();
        let (grid, spec) = crate::ground::GroundSpec::split(&command).unwrap();
        let words: Vec<_> = grid.split_ascii_whitespace().collect();
        let at = [4, 5, 6].map(|i| words[i].parse().unwrap());
        let robot = crate::robot::active();
        let scan = crate::lidar::Lidar::new(
            words[1].parse().unwrap(), words[2].parse().unwrap(), words[3].parse().unwrap(),
            words[7], at, 0, [0.; 3],
        ).unwrap().with_sensor(robot.scanner()).with_ground(&spec).unwrap();
        let body = crate::physics::Body::default();
        assert!(scan.can_place(robot.shell(body.pose), robot.radius));
        let dock = scan.dock.as_ref().unwrap();
        assert!(dock.seated(&body));
        let rx = &robot.charging.as_ref().unwrap().receivers;
        assert_eq!(dock.beacon.visible(0, rx, &body, &scan), [1, 3, 2]);
    }

    #[test]
    fn magnetic_scene_reaches_the_command() {
        let json = r#"{"width":1,"height":1,"cell":1,"grid":".","magneticFieldUt":[12.5, 0, -42]}"#;
        assert_eq!(scene_from_json(json).unwrap(), "lidar 1 1 1 0 0 0 . 0 0 0 0 magneticFieldUt=12.5,0,-42");
        for bad in ["null", "[1,2]", "[1,2,3,4]", "[1,2,1e999]", "[1,2,3],\"magneticFieldUt\":[4,5,6]"] {
            assert!(scene_from_json(&json.replace("[12.5, 0, -42]", bad)).is_err(), "{bad}");
        }
    }

    #[test]
    fn magnetic_command_round_trips_with_all_geometry_and_accepts_a_headless_override() {
        use std::ffi::OsString;
        #[cfg(unix)]
        let invalid = <OsString as std::os::unix::ffi::OsStringExt>::from_vec(vec![0xff]);
        #[cfg(windows)]
        let invalid = <OsString as std::os::windows::ffi::OsStringExt>::from_wide(&[0xd800]);
        let file = std::env::temp_dir().join(format!("magnetic-{}.cmd", std::process::id()));
        std::fs::write(&file, "lidar 1 1 1 0 0 0 . mesh=m magneticFieldUt=1.0000000000000002,-0,-3 soft=b surface=s\n").unwrap();
        let args = ["--root", "r", "--firmware", "f", "--unicorn-library", "u", "--shim-dir", "d", "--scene-command"];
        let parse = |extra: Vec<OsString>| config_from(args.iter().map(OsString::from)
            .chain([file.clone().into_os_string()]).chain(extra)).map(|(config, _)| config);
        let scene = parse(vec![]).unwrap();
        assert!(scene.magnetic_field_ut.is_none());
        let (grid, extras) = crate::ground::SceneExtras::split(&scene.scene).unwrap();
        assert_eq!(grid, "lidar 1 1 1 0 0 0 .");
        assert_eq!(extras.magnetic_field_ut.unwrap().to_string(), "1.0000000000000002,-0,-3");
        let ground = &extras.ground;
        let dir = file.parent().unwrap();
        assert_eq!(ground.mesh, Some(dir.join("m")));
        assert_eq!(ground.surface, Some(dir.join("s")));
        assert_eq!(ground.soft, Some(dir.join("b")));
        assert_eq!(crate::sil::native::SceneSpec::parse(&scene.scene).unwrap().ground, *ground);
        let override_config = parse(vec!["--magnetic-field-ut".into(), "0,1,-2".into()]).unwrap();
        assert_eq!(override_config.scene, scene.scene);
        assert_eq!(override_config.magnetic_field_ut.unwrap().to_string(), "0,1,-2");
        for bad in [invalid, "1,2".into(), "0,NaN,0".into()] {
            assert!(parse(vec!["--magnetic-field-ut".into(), bad]).is_err());
        }
        std::fs::remove_file(file).unwrap();
    }

    #[test]
    fn scene_file_becomes_the_lidar_command() {
        // A member name inside another string must not be taken for a member.
        let json = r##" { "width": 3, "height":2, "cell": 0.05,
            "grid": "#.?A.J", "segments": [{"name": "a \"width\": 9, ]"}],
            "drop": [2.45, 9.85, 2.45, 8.95], "dock": [1, 2, 3],
            "dockApproach": [11.43, 3.32, 1.339706] } "##;
        assert_eq!(
            scene_from_json(json).unwrap(),
            "lidar 3 2 0.05 11.43 3.32 1.339706 #.?A.J 2.45 9.85 2.45 8.95"
        );
        let short = r#"{"width":1,"height":1,"cell":1,"grid":".","drop":[0.5,1]}"#;
        assert_eq!(scene_from_json(short).unwrap(), "lidar 1 1 1 0 0 0 . 0.5 1 0.5 1");
        let bare = r#"{"width":1,"height":1,"cell":1,"grid":"."}"#;
        assert_eq!(scene_from_json(bare).unwrap(), "lidar 1 1 1 0 0 0 . 0 0 0 0");
        for bad in [
            "", "[]", r#"{"width":1"#, r#"{"width":1,"height":1,"cell":1}"#,
            r#"{"width":"1","height":1,"cell":1,"grid":"."}"#,
            r#"{"width":1,"height":1,"cell":1,"grid":".","drop":[1,2,3]}"#,
            r#"{"width":1,"height":1,"cell":1,"grid":". quit"}"#,
        ] {
            assert!(scene_from_json(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn a_scene_file_names_its_geometry_relative_to_itself() {
        let dir = std::env::temp_dir().join(format!("s50 scene geometry {}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let json = dir.join("scene.json");
        std::fs::write(&json, r#"{"width":1,"height":1,"cell":1,"grid":".","mesh":"../m\u00e9sh/room.mesh","surface":"\/abs\/s.xml"}"#).unwrap();
        let sep = if cfg!(windows) { "%5C" } else { "/" };
        let base = crate::ground::encode(&dir).unwrap() + sep;
        let surface = crate::ground::encode(&dir.join("/abs/s.xml")).unwrap();
        let command = scene_file(&json).unwrap();
        assert_eq!(command, format!("lidar 1 1 1 0 0 0 . 0 0 0 0 mesh={base}../m%C3%A9sh/room.mesh surface={surface}"));
        // The engine gets the paths back from the words.
        let (grid, ground) = crate::ground::GroundSpec::split(&command).unwrap();
        assert_eq!(grid, "lidar 1 1 1 0 0 0 . 0 0 0 0");
        assert_eq!(ground.mesh.unwrap(), dir.join("../m\u{e9}sh/room.mesh"));
        // A command file's relative words resolve against its directory too.
        let file = dir.join("scene.cmd");
        std::fs::write(&file, "lidar 1 1 1 0 0 0 . mesh=a%20b.mesh\n").unwrap();
        assert_eq!(scene_file(&file).unwrap(), format!("lidar 1 1 1 0 0 0 . mesh={base}a%20b.mesh"));
        // Without geometry the command is what it always was.
        std::fs::write(&json, r#"{"width":1,"height":1,"cell":1,"grid":"."}"#).unwrap();
        assert_eq!(scene_file(&json).unwrap(), "lidar 1 1 1 0 0 0 . 0 0 0 0");
        // Members for people and for the app (a name, the display file) do
        // not reach the engine's command.
        std::fs::write(&json, r#"{"width":1,"height":1,"cell":1,"grid":".","name":"A house","view":"v/house.view","mesh":"h.mesh"}"#)
            .unwrap();
        assert_eq!(scene_file(&json).unwrap(), format!("lidar 1 1 1 0 0 0 . 0 0 0 0 mesh={base}h.mesh"));
        for bad in [r#""mesh":3"#, r#""mesh":"""#, r#""surface":["a"]"#, r#""mesh":"a\q""#] {
            std::fs::write(&json, format!(r#"{{"width":1,"height":1,"cell":1,"grid":".",{bad}}}"#)).unwrap();
            assert!(scene_file(&json).unwrap_err().contains("is not a path"), "{bad}");
        }
        // The app asks the same through the C ABI.
        unsafe extern "C" fn collect(user: *mut c_void, bytes: *const u8, len: usize) {
            let out = unsafe { &mut *user.cast::<Vec<u8>>() };
            out.extend_from_slice(unsafe { std::slice::from_raw_parts(bytes, len) });
        }
        let path = std::ffi::CString::new(json.to_str().unwrap()).unwrap();
        for (member, suffix) in [
            ("", ""),
            (r#","magneticFieldUt":[12.5,0,-42]"#, " magneticFieldUt=12.5,0,-42"),
        ] {
            std::fs::write(&json, format!(r#"{{"width":1,"height":1,"cell":1,"grid":".","mesh":"h.mesh"{member}}}"#)).unwrap();
            let mut out = Vec::new();
            let status = unsafe { s50_native_scene_command_v1(path.as_ptr(), Some(collect), (&mut out as *mut Vec<u8>).cast()) };
            assert_eq!((status, String::from_utf8(out).unwrap()), (OK, format!("lidar 1 1 1 0 0 0 . 0 0 0 0 mesh={base}h.mesh{suffix}")));
        }
        let missing = std::ffi::CString::new(dir.join("none.json").to_str().unwrap()).unwrap();
        let mut out = Vec::new();
        let status = unsafe { s50_native_scene_command_v1(missing.as_ptr(), Some(collect), (&mut out as *mut Vec<u8>).cast()) };
        assert_eq!(status, ERROR);
        assert!(String::from_utf8(out).unwrap().contains("none.json"));
        let mut out = Vec::new();
        let status = unsafe { s50_native_scene_command_v1(ptr::null(), Some(collect), (&mut out as *mut Vec<u8>).cast()) };
        assert_eq!((status, String::from_utf8(out).unwrap()), (ERROR, "missing scenePath".to_string()));
        assert_eq!(unsafe { s50_native_scene_command_v1(path.as_ptr(), None, ptr::null_mut()) }, ERROR);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn validates_scene_and_duration() {
        assert!(scene_command("").is_err());
        assert!(scene_command("lidar 1 1 1 0 0 0 0\nquit").is_err());
        assert_eq!(scene_command("lidar 1 1 1 0 0 0 0\r\n").unwrap(), "lidar 1 1 1 0 0 0 0");
        assert_eq!(duration(0.0).unwrap(), None);
        assert_eq!(duration(0.5).unwrap(), Some(0.5));
        assert!(duration(-1.0).is_err());
        assert!(duration(f64::NAN).is_err());
        assert!(duration(f64::INFINITY).is_err());
    }
}
