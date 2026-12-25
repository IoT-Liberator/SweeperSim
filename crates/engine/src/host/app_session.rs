// SPDX-License-Identifier: Apache-2.0
//! A run as a desktop app drives it: one session, and what the app draws from,
//! as typed rows and as text. Opening and commanding may wait for the run, and
//! `read` waits for text, so an app calls none of them on the thread that draws.

use crate::{
    host::{rows::Rows, Attach, EngineHost, HostSettings, PoseRow},
    observe::telemetry,
    robot_classes::roborock_s50::linux::{self, Report},
    session::*,
    tick,
};
use std::{
    collections::{BTreeMap, VecDeque},
    fs::File,
    io::{self, Write},
    num::NonZeroU64,
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Condvar, Mutex, MutexGuard,
    },
    time::{Duration, Instant},
};

/// Text held for a reader that lags, before the run waits for it.
const TEXT_HELD: usize = 1 << 18;
/// How long an input may take to be taken before its call returns.
const ANSWER: Duration = Duration::from_secs(5);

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

/// The file a run's telemetry is written into.
pub struct Recording {
    pub file: File,
    /// The emulated board's power too.
    pub power: bool,
}

/// Where a run stands.
#[derive(Clone, Debug, PartialEq)]
pub struct RunState {
    pub state: SessionState,
    /// Virtual time reached, in nanoseconds.
    pub ns: u64,
    /// Why the run failed, or why its recording did not close.
    pub error: Option<String>,
}

pub struct AppSession {
    host: EngineHost,
    session: Arc<dyn Session>,
    robot: String,
    text: Arc<Text>,
    rows: Mutex<Rows>,
    map: crate::host::MapRequest,
    telemetry: Mutex<Option<telemetry::Writer>>,
    /// Where the run stood when it was stopped.
    ended: Mutex<Option<RunState>>,
    /// The run towards a [`Milestone`], while one may be under way.
    awaited: Mutex<Option<RunTicket>>,
    /// Tracing was asked for before the start.
    trace_from_start: AtomicBool,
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

impl AppSession {
    /// The configuration of an app's run of `robot` (what `--robot` takes):
    /// from its dock, at real time. An app changes what it asks otherwise.
    pub fn config(
        robot: &str,
        scene: PathBuf,
        slots: BTreeMap<SlotId, SlotImage>,
    ) -> Result<SessionConfig, String> {
        Ok(SessionConfig {
            robot: crate::host::robot_model(Some(robot))?,
            scene: SceneConfig { asset: scene, start: StartPose::Dock },
            slots,
            seed: 0,
            pace: Pace::RealTime,
            coupling: Coupling::Parallel,
            recording: RecordingConfig { max_trace_bytes: NonZeroU64::new(1 << 24).unwrap(), signal_interval: None },
            battery_soc: None,
            board: BoardOptions::default(),
            libraries: Default::default(),
            end: None,
        })
    }

    /// Make and validate a session, without starting it.
    pub fn open(config: SessionConfig, host: HostSettings, record: Option<Recording>) -> Result<Self, String> {
        let robot = config.robot.id.clone();
        let host = EngineHost::new(host);
        let text = Arc::new(Text::default());
        let map = crate::host::MapRequest::default();
        let (recorder, writer) = record.map(|r| telemetry::start(r.file, r.power)).transpose()?.unzip();
        let attach = Attach {
            observer: Some(Box::new(RunText(TextWriter::new(text.clone())))),
            telemetry: recorder,
            robot_map: map.clone(),
            state_lines: true,
        };
        let (session, states) = host.create_attached(SessionRole::Application, config, attach).sentence()?;
        Ok(Self {
            states,
            host,
            session,
            robot,
            text,
            rows: Mutex::default(),
            map,
            telemetry: Mutex::new(writer),
            ended: Mutex::new(None),
            awaited: Mutex::new(None),
            trace_from_start: AtomicBool::new(false),
            paused: AtomicBool::new(false),
        })
    }

    /// The robot's name.
    pub fn robot(&self) -> &str {
        &self.robot
    }

    /// The next part of the run's text after the cursor `after`, which is 0 at
    /// first and then grows by what each call returned. Waits until there is
    /// some; 0 once the run has ended and all of it was read. `None` for a
    /// cursor that is not the reader's.
    pub fn read(&self, after: u64, out: &mut [u8]) -> Option<usize> {
        self.text.read(after, out)
    }

    /// The poses after the cursor `after`, which is 0 at first and then grows
    /// by what each call returned; as many as there are, up to `out`. Never
    /// waits for the run. `None` for a cursor that is not the reader's.
    pub fn poses(&self, after: u64, out: &mut [PoseRow]) -> Option<usize> {
        let mut rows = lock(&self.rows);
        rows.pull(self.session.as_ref());
        rows.poses(after, out)
    }

    /// Give `copy` the whole trail of the poses and its revision, if it has
    /// changed since the revision `after` (0 at first). Never waits for the run.
    pub fn trail<T>(&self, after: u64, copy: impl FnOnce(&[[f64; 2]]) -> T) -> Option<(u64, T)> {
        let mut rows = lock(&self.rows);
        rows.pull(self.session.as_ref());
        rows.trail(after).map(|(revision, points)| (revision, copy(points)))
    }

    /// Where the run stood when [`stop`](Self::stop) ended it.
    pub fn ended(&self) -> Option<RunState> {
        lock(&self.ended).clone()
    }

    fn info(&self) -> Result<SessionInfo, String> {
        self.session.info().sentence()
    }

    pub fn state(&self) -> Result<RunState, String> {
        if let Some(ended) = self.ended() {
            return Ok(ended);
        }
        let info = self.info()?;
        let error = match &info.last_stop {
            Some(StopReport { reason: StopReason::Failed(error), .. }) => Some(sentence(error)),
            _ => None,
        };
        Ok(RunState { state: info.state, ns: info.clock.committed.0, error })
    }

    /// Load the robot and stand paused at time zero.
    pub fn start(&self) -> Result<(), String> {
        let key = self.info()?.key;
        self.session.start(key).sentence()?;
        if self.trace_from_start.swap(false, Ordering::Relaxed) {
            self.set_trace(true)?;
        }
        Ok(())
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

    pub fn pause(&self) -> Result<(), String> {
        let info = self.info()?;
        if info.state == SessionState::Running {
            self.session.pause(info.key, PauseCause::Requested).sentence()?;
            self.paused.store(true, Ordering::Relaxed);
            self.say(Report::Paused(true));
        }
        Ok(())
    }

    pub fn resume(&self) -> Result<(), String> {
        let info = self.info()?;
        if info.state != SessionState::Running {
            if self.paused.swap(false, Ordering::Relaxed) {
                self.say(Report::Paused(false));
            }
            self.session.resume(info.key).sentence()?;
        }
        Ok(())
    }

    /// Run until `milestone` comes, and pause there.
    pub fn run_until(&self, milestone: Milestone) -> Result<(), String> {
        self.pause()?;
        let key = self.info()?.key;
        let request = RunUntil { reaching: Some(milestone), ..RunUntil::default() };
        *lock(&self.awaited) = Some(self.session.run_until(key, request).sentence()?);
        Ok(())
    }

    /// Let a run that waits for a [`Milestone`] go on without waiting.
    fn stop_waiting(&self) -> Result<(), String> {
        let Some(ticket) = lock(&self.awaited).take() else { return Ok(()) };
        if let RunProgress::Running(_) = self.session.poll_run(ticket).sentence()? {
            self.session.pause(ticket.session, PauseCause::Requested).sentence()?;
            self.session.resume(ticket.session).sentence()?;
        }
        Ok(())
    }

    /// Run `length` of virtual time and return when paused.
    pub fn step(&self, length: VirtualDuration) -> Result<(), String> {
        let info = self.info()?;
        // To the tick: that many after where the run stands.
        let deadline = VirtualTime(tick::ns(tick::from_ns(info.clock.committed.0.saturating_add(length.0))));
        let request = RunUntil { deadline: Some(deadline), ..RunUntil::default() };
        let ticket = self.session.run_until(info.key, request).sentence()?;
        while let RunProgress::Running(_) = self.session.poll_run(ticket).sentence()? {
            std::thread::sleep(Duration::from_millis(1));
        }
        Ok(())
    }

    pub fn set_pace(&self, pace: Pace) -> Result<(), String> {
        let key = self.info()?.key;
        self.session.set_pace(key, pace).sentence()
    }

    /// Tell the MCU's transfers, or stop telling them. Before the start it is
    /// kept and asked of the run once that stands: a session started as traced
    /// tells nothing of what an emulated Linux does.
    pub fn set_trace(&self, on: bool) -> Result<(), String> {
        let info = self.info()?;
        if info.state == SessionState::Created {
            self.trace_from_start.store(on, Ordering::Relaxed);
            return Ok(());
        }
        self.session.configure_trace(info.key, on).sentence()?;
        if info.mode != RunMode::Native {
            self.say(Report::Tracing(on));
        }
        Ok(())
    }

    /// Tell the robot's own map every `period` seconds, or not at all.
    pub fn tell_robot_map(&self, period: Option<f64>) {
        self.map.ask(period);
        self.say(Report::RobotMapEvery(period));
    }

    /// Give `input` and wait for its outcome, where one comes without a run
    /// that has yet to be resumed. Driving ends a wait for a [`Milestone`].
    pub fn input(&self, input: Input) -> Result<(), String> {
        if matches!(input, Input::Drive { .. }) {
            self.stop_waiting()?;
        }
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

    /// Type `bytes` into the console that takes them.
    pub fn type_console(&self, bytes: Vec<u8>) -> Result<(), String> {
        let info = self.info()?;
        let channel = info.capabilities.channels.iter().find(|c| c.can_inject).ok_or("this robot has no console to type into")?;
        self.input(Input::Bus { channel: channel.id.clone(), bytes, spacing: None })
    }

    /// End the run, its text and its recording; where it stood. A recording
    /// that does not close is the error of what is returned.
    pub fn stop(&self) -> Result<RunState, String> {
        if let Some(ended) = self.ended() {
            return Ok(ended);
        }
        let info = self.info()?;
        self.session.stop(info.key).sentence()?;
        let mut ended = self.state()?;
        // What the run has told is kept before the session goes.
        lock(&self.rows).pull(self.session.as_ref());
        let key = self.info()?.key;
        // Held while the session goes, so that nobody asks it where it stands.
        let mut cache = lock(&self.ended);
        if let Err(why) = self.finish(key) {
            ended.error.get_or_insert(why);
        }
        *cache = Some(ended.clone());
        Ok(ended)
    }

    /// Destroy the session and close the recording it was writing.
    fn finish(&self, key: SessionKey) -> Result<(), String> {
        self.host.destroy(key).sentence()?;
        let writer = lock(&self.telemetry).take();
        writer.map_or(Ok(()), telemetry::Writer::finish)
    }
}

impl Drop for AppSession {
    fn drop(&mut self) {
        // A run that waits for a reader must go on to end.
        self.text.set(|held| held.abandoned = true);
        if let Ok(info) = self.session.info() {
            if self.host.session(info.key.id).is_ok() {
                let _ = self.finish(info.key);
            }
        }
    }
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
