// SPDX-License-Identifier: Apache-2.0
//! Open, command, read and close: a session as an app drives it through C,
//! documented in `session.h`. The catalog is in `catalog.rs`.

use crate::{
    host::{Attach, EngineHost, HostSettings},
    observe::telemetry,
    robot_classes::roborock_s50::linux::{self, Report},
    session::*,
    tick,
};
use serde_json::{json, Value};
use std::{
    collections::{BTreeMap, VecDeque},
    ffi::{c_char, c_int, c_void, CStr},
    io::{self, Write},
    num::NonZeroU64,
    panic::{catch_unwind, AssertUnwindSafe},
    path::PathBuf,
    ptr,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Condvar, Mutex, MutexGuard,
    },
    time::{Duration, Instant},
};

const OK: c_int = 0;
const FAILED: c_int = 1;
const PANIC: c_int = -1;
const READ_TEXT: u32 = 1;
/// Text held for a reader that lags, before the run waits for it.
const TEXT_HELD: usize = 1 << 18;
/// How long an input may take to be taken before its command returns.
const ANSWER: Duration = Duration::from_secs(5);
const PANICKED: &str = "the engine panicked";

type WriteFn = unsafe extern "C" fn(*mut c_void, *const u8, usize);

/// The run's text on its way to the reader.
#[derive(Default)]
struct Text {
    state: Mutex<Held>,
    changed: Condvar,
}

#[derive(Default)]
struct Held {
    bytes: VecDeque<u8>,
    /// How many bytes the reader has taken.
    taken: u64,
    ended: bool,
    /// Nobody will read: what is written is dropped.
    abandoned: bool,
}

impl Text {
    fn lock(&self) -> MutexGuard<'_, Held> {
        lock(&self.state)
    }

    fn set(&self, change: impl FnOnce(&mut Held)) {
        change(&mut self.lock());
        self.changed.notify_all();
    }

    /// `None` for a cursor that is not the reader's.
    fn read(&self, after: u64, out: &mut [u8]) -> Option<usize> {
        let mut held = self.lock();
        if after != held.taken {
            return None;
        }
        while held.bytes.is_empty() && !held.ended {
            held = self.changed.wait(held).unwrap_or_else(|e| e.into_inner());
        }
        let count = held.bytes.len().min(out.len());
        for (to, from) in out.iter_mut().zip(held.bytes.drain(..count)) {
            *to = from;
        }
        held.taken += count as u64;
        self.changed.notify_all();
        Some(count)
    }
}

/// An end that writes into the text, a whole line at a time, so that lines of
/// two writers never mix.
struct TextWriter {
    text: Arc<Text>,
    part: Vec<u8>,
}

impl TextWriter {
    fn new(text: Arc<Text>) -> Self {
        Self { text, part: Vec::new() }
    }

    fn write_line(&self, bytes: &[u8]) {
        let mut held = self.text.lock();
        while held.bytes.len() >= TEXT_HELD && !held.abandoned {
            held = self.text.changed.wait(held).unwrap_or_else(|e| e.into_inner());
        }
        if !held.abandoned {
            held.bytes.extend(bytes);
        }
        drop(held);
        self.text.changed.notify_all();
    }
}

impl Write for TextWriter {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.part.extend_from_slice(bytes);
        if let Some(end) = self.part.iter().rposition(|&b| b == b'\n') {
            self.write_line(&self.part[..=end]);
            self.part.drain(..=end);
        }
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// The run's own end of the text, which ends with it.
struct RunText(TextWriter);

impl Write for RunText {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.0.write(bytes)
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl Drop for RunText {
    fn drop(&mut self) {
        self.0.write_line(&self.0.part);
        self.0.text.set(|held| held.ended = true);
    }
}

struct Open {
    host: EngineHost,
    session: Arc<dyn Session>,
    robot: String,
    text: Arc<Text>,
    map: crate::host::MapRequest,
    telemetry: Mutex<Option<telemetry::Writer>>,
    /// The reply of the stop that ended the run.
    ended: Mutex<Option<Value>>,
    /// The run was paused on request, which its text says.
    paused: AtomicBool,
    /// The text is an MCU's state, which holds no other lines.
    states: bool,
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|e| e.into_inner())
}

/// The sentence an app shows for `error`.
fn sentence(error: &SessionError) -> String {
    match error {
        SessionError::Refused { code, detail } => format!("{detail} [{code}]"),
        SessionError::Unsupported { detail, .. }
        | SessionError::InvalidState { detail, .. }
        | SessionError::InvalidArgument { detail }
        | SessionError::BackendFailure { detail, .. } => detail.clone(),
    }
}

trait Sentence<T> {
    fn sentence(self) -> Result<T, String>;
}

impl<T> Sentence<T> for SessionResult<T> {
    fn sentence(self) -> Result<T, String> {
        self.map_err(|error| sentence(&error))
    }
}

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

/// A recorder into the caller's file, where one is given.
fn recording(config: &Value, board: bool) -> Result<Option<(telemetry::Recorder, telemetry::Writer)>, String> {
    let Some(descriptor) = config["record_descriptor"].as_i64() else { return Ok(None) };
    #[cfg(unix)]
    {
        use std::os::fd::BorrowedFd;
        let descriptor = i32::try_from(descriptor).ok().filter(|d| *d >= 0).ok_or("no such file")?;
        // SAFETY: the caller lends an open descriptor for this call.
        let file = unsafe { BorrowedFd::borrow_raw(descriptor) }.try_clone_to_owned().map_err(|e| e.to_string())?;
        // Power is recorded from an emulated board, where the launch asks.
        let power = board && std::env::var_os("SWEEPERSIM_TELEMETRY_POWER").is_some_and(|v| v == "1");
        telemetry::start(file.into(), power).map(Some)
    }
    #[cfg(not(unix))]
    {
        let _ = (descriptor, board);
        Err("this system takes no descriptor to record into".into())
    }
}

fn open(config: &Value) -> Result<Open, String> {
    let value = config["robot"].as_str().filter(|v| !v.is_empty()).ok_or("no robot is chosen")?;
    let robot = crate::host::robot_model(Some(value))?;
    let filled = config["slots"].as_object().ok_or("no processor slot is filled")?;
    let slots = filled
        .iter()
        .map(|(slot, filled)| Ok((SlotId(slot.clone()), image(slot, filled)?)))
        .collect::<Result<BTreeMap<_, _>, String>>()?;
    let signal_interval = config["signal_interval_ms"].as_u64().map(|ms| VirtualDuration(ms * 1_000_000));
    let session = SessionConfig {
        robot: robot.clone(),
        scene: SceneConfig { asset: path(&config["scene"], "scene")?, start: StartPose::Dock },
        slots,
        seed: 0,
        pace: match &config["pace"] {
            Value::Null => Pace::RealTime,
            value => pace(value)?,
        },
        coupling: Coupling::Parallel,
        recording: RecordingConfig { max_trace_bytes: NonZeroU64::new(1 << 24).unwrap(), signal_interval },
        battery_soc: None,
        board: BoardOptions { map_saving: config["map_saving"] == true, ..Default::default() },
        libraries: Default::default(),
        end: config["end_ns"].as_u64().map(VirtualTime),
    };
    let optional = |key: &str| config["host"][key].as_str().map(PathBuf::from);
    let host = EngineHost::new(HostSettings {
        unicorn_library: optional("unicorn_library"),
        shim_dir: optional("shim_dir"),
        unicorn_worker: optional("unicorn_worker"),
    });
    let text = Arc::new(Text::default());
    let map = crate::host::MapRequest::default();
    let (recorder, writer) = recording(config, session.mode() != Some(RunMode::Native))?.unzip();
    let attach = Attach {
        observer: Some(Box::new(RunText(TextWriter::new(text.clone())))),
        telemetry: recorder,
        robot_map: map.clone(),
        state_lines: true,
    };
    let session = host.create_attached(SessionRole::Application, session, attach).sentence()?;
    let states = session.info().sentence()?.capabilities.drive;
    Ok(Open {
        states,
        host,
        session,
        robot: robot.id,
        text,
        map,
        telemetry: Mutex::new(writer),
        ended: Mutex::new(None),
        paused: AtomicBool::new(false),
    })
}

impl Open {
    fn info(&self) -> Result<SessionInfo, String> {
        self.session.info().sentence()
    }

    fn reply(&self, info: &SessionInfo) -> Value {
        let state = match info.state {
            SessionState::Created => "created",
            SessionState::Running => "running",
            SessionState::Paused => "paused",
            SessionState::Stopped => "stopped",
            SessionState::Failed => "failed",
        };
        let error = match &info.last_stop {
            Some(StopReport { reason: StopReason::Failed(error), .. }) => Some(sentence(error)),
            _ => None,
        };
        json!({"state": state, "robot": self.robot, "ns": info.clock.committed.0, "error": error})
    }

    /// Give `input` and wait for its outcome, where one comes without a run
    /// that has yet to be resumed.
    fn input(&self, input: Input) -> Result<(), String> {
        let info = self.info()?;
        let request = Injection { when: Landing::NextBoundary, input };
        let ticket = self.session.inject(info.key, request).sentence()?;
        let begun = Instant::now();
        loop {
            match self.session.poll_injection(ticket).sentence()? {
                InjectionStatus::Rejected(error) => return Err(sentence(&error)),
                InjectionStatus::Pending => {}
                InjectionStatus::Applied { .. } | InjectionStatus::Cancelled { .. } => return Ok(()),
            }
            // Libraries take an input at their next tick.
            let state = self.info()?.state;
            let waits = state == SessionState::Running || (state == SessionState::Paused && info.mode != RunMode::Native);
            if !waits || begun.elapsed() > ANSWER {
                return Ok(());
            }
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    /// Put a line of the run's text that answers a command.
    fn say(&self, report: Report) {
        if self.states {
            return;
        }
        let mut line = linux::apps_line(&report);
        line.push('\n');
        // Never refused: the text takes what is written or drops it.
        let _ = TextWriter::new(self.text.clone()).write_line(line.as_bytes());
    }

    fn pause(&self) -> Result<(), String> {
        let info = self.info()?;
        if info.state == SessionState::Running {
            self.session.pause(info.key, PauseCause::Requested).sentence()?;
            self.paused.store(true, Ordering::Relaxed);
            self.say(Report::Paused(true));
        }
        Ok(())
    }

    fn resume(&self) -> Result<(), String> {
        let info = self.info()?;
        if info.state != SessionState::Running {
            if self.paused.swap(false, Ordering::Relaxed) {
                self.say(Report::Paused(false));
            }
            self.session.resume(info.key).sentence()?;
        }
        Ok(())
    }

    fn run_until(&self, milestone: Milestone) -> Result<(), String> {
        self.pause()?;
        let key = self.info()?.key;
        let request = RunUntil { reaching: Some(milestone), ..RunUntil::default() };
        self.session.run_until(key, request).sentence().map(drop)
    }

    fn step(&self, ns: u64) -> Result<(), String> {
        let info = self.info()?;
        // To the tick: that many after where the run stands.
        let deadline = VirtualTime(tick::ns(tick::from_ns(info.clock.committed.0.saturating_add(ns))));
        let request = RunUntil { deadline: Some(deadline), ..RunUntil::default() };
        let ticket = self.session.run_until(info.key, request).sentence()?;
        while let RunProgress::Running(_) = self.session.poll_run(ticket).sentence()? {
            std::thread::sleep(Duration::from_millis(1));
        }
        Ok(())
    }

    /// End the run, its text and its recording. The reply stays the answer
    /// to every later command.
    fn stop(&self) -> Result<Value, String> {
        let info = self.info()?;
        self.session.stop(info.key).sentence()?;
        let ended = self.info()?;
        let reply = self.reply(&ended);
        *lock(&self.ended) = Some(reply.clone());
        self.finish(ended.key)?;
        Ok(reply)
    }

    /// Destroy the session and close the recording it was writing.
    fn finish(&self, key: SessionKey) -> Result<(), String> {
        self.host.destroy(key).sentence()?;
        let writer = lock(&self.telemetry).take();
        writer.map_or(Ok(()), telemetry::Writer::finish)
    }

    fn command(&self, command: &Value) -> Result<Value, String> {
        if let Some(reply) = lock(&self.ended).clone() {
            return Ok(reply);
        }
        let info = self.info()?;
        {
            let (name, value) = match command {
                Value::String(name) => (name.as_str(), &Value::Null),
                Value::Object(map) if map.len() == 1 => {
                    let (name, value) = map.iter().next().expect("one");
                    (name.as_str(), value)
                }
                _ => return Err("one command at a time".into()),
            };
            match name {
                "info" => {}
                "start" => drop(self.session.start(info.key).sentence()?),
                "resume" => self.resume()?,
                "pause" => self.pause()?,
                "stop" => return self.stop(),
                "run_until" => self.run_until(match value.as_str() {
                    Some("mcu_reply") => Milestone::McuReply,
                    Some("imu_read") => Milestone::ImuRead,
                    _ => return Err("a run waits for mcu_reply or imu_read".into()),
                })?,
                "step" => self.step(value.as_u64().ok_or("a step lasts nanoseconds")?)?,
                "pace" => self.session.set_pace(info.key, pace(value)?).sentence()?,
                "trace" => {
                    let on = value.as_bool().ok_or("trace is on or off")?;
                    self.session.configure_trace(info.key, on).sentence()?;
                    if info.mode != RunMode::Native {
                        self.say(Report::Tracing(on));
                    }
                }
                "robot_map" => {
                    let period = value.as_f64();
                    self.map.ask(period);
                    self.say(Report::RobotMapEvery(period));
                }
                "input" => self.input(input(value, &info.capabilities)?)?,
                _ => return Err(format!("no such command: {name}")),
            }
        }
        Ok(self.reply(&self.info()?))
    }
}

fn input(value: &Value, capabilities: &Capabilities) -> Result<Input, String> {
    let numbers = |value: &Value| -> Option<Vec<f64>> { value.as_array()?.iter().map(Value::as_f64).collect() };
    if let Some(button) = value.get("button") {
        let id = button["id"].as_str().ok_or("a button has a name")?.into();
        let hold = button["hold_ms"].as_u64().unwrap_or(250);
        return Ok(Input::Button { id, hold: VirtualDuration(hold * 1_000_000) });
    }
    if let Some(&[forward_m_s, yaw_rad_s]) = value.get("drive").and_then(numbers).as_deref() {
        return Ok(Input::Drive { forward_m_s, yaw_rad_s });
    }
    if let Some(&[x, y, yaw]) = value.get("place").and_then(numbers).as_deref() {
        let parameters = [("x", x), ("y", y), ("yaw", yaw)];
        return Ok(Input::Fault(FaultSpec {
            kind: "place".into(),
            target: FaultTarget::ModelPart("robot".into()),
            parameters: parameters.map(|(name, value)| (name.into(), FaultValue::Number(value))).into(),
            duration: None,
        }));
    }
    if let Some(hex) = value.get("console").and_then(Value::as_str) {
        let bytes = (0..hex.len())
            .step_by(2)
            .map(|i| hex.get(i..i + 2).and_then(|pair| u8::from_str_radix(pair, 16).ok()))
            .collect::<Option<Vec<u8>>>()
            .ok_or("console bytes are pairs of hexadecimal digits")?;
        let channel = capabilities.channels.iter().find(|c| c.can_inject).ok_or("this robot has no console to type into")?;
        return Ok(Input::Bus { channel: channel.id.clone(), bytes, spacing: None });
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
        let open = unsafe { session.cast::<Open>().as_ref() }.ok_or("no session")?;
        Ok(open.command(&unsafe { parse(command_json) }?)?.to_string())
    };
    unsafe { answer(reply, user, run) }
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
        let Some(open) = (unsafe { session.cast::<Open>().as_ref() }) else { return -1 };
        if kind != READ_TEXT || rows.is_null() || next.is_null() || capacity == 0 || capacity > i32::MAX as u32 {
            return -1;
        }
        // SAFETY: `capacity` bytes, by the caller's promise.
        let out = unsafe { std::slice::from_raw_parts_mut(rows.cast::<u8>(), capacity as usize) };
        let Some(count) = open.text.read(after, out) else { return -1 };
        unsafe { next.write(after + count as u64) };
        count as c_int
    }))
    .unwrap_or(-2)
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
        let open = unsafe { Box::from_raw(session.cast::<Open>()) };
        // A run that waits for a reader must go on to end.
        open.text.set(|held| held.abandoned = true);
        if let Ok(info) = open.session.info() {
            if open.host.session(info.key.id).is_ok() {
                let _ = open.finish(info.key);
            }
        }
    }));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn text_that_is_not_read_holds_its_writer_until_it_is_read_or_abandoned() {
        let text = Arc::new(Text::default());
        let writer = TextWriter::new(text.clone());
        writer.write_line(&vec![b'x'; TEXT_HELD]);
        let held = std::thread::spawn(move || writer.write_line(b"more\n"));
        std::thread::sleep(Duration::from_millis(50));
        assert!(!held.is_finished(), "the writer waits for the reader");
        let mut out = vec![0; TEXT_HELD];
        assert_eq!(text.read(0, &mut out), Some(TEXT_HELD));
        held.join().unwrap();
        assert_eq!(text.read(TEXT_HELD as u64, &mut out), Some(5));
        // A cursor that is not the reader's is refused.
        assert_eq!(text.read(0, &mut out), None);
        let writer = TextWriter::new(text.clone());
        writer.write_line(&vec![b'x'; TEXT_HELD]);
        text.set(|held| held.abandoned = true);
        writer.write_line(b"dropped\n");
    }
}
