// SPDX-License-Identifier: Apache-2.0
//! A run as a desktop app drives it: one session, and what the app draws from,
//! as typed rows and as text. Opening and commanding may wait for the run, and
//! `wait` and `read` wait for something new, so an app calls none of them on the
//! thread that draws.
//!
//! What is drawn comes in two shapes: histories, rows in order of time that a
//! reader takes with a cursor, and latest states, one row or block with a
//! revision that says whether it changed. Reading them never waits for the run,
//! and a run waits for none of them.

use crate::{
    host::{rows::*, verdict, Closing, EventFile},
    host::{board_slots, derived_state::Derived, feed::Feed, handle::Handle, latest::Latest, Attach, EngineHost, HostSettings, Taken},
    observe::readouts::Readouts,
    observe::{telemetry, true_pose},
    robot_classes::roborock_s50::{
        linux::{self, Report},
        PIN_CHANNELS,
    },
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
        atomic::{AtomicBool, AtomicU32, Ordering},
        Arc, Condvar, Mutex, MutexGuard,
    },
    thread::JoinHandle,
    time::{Duration, Instant},
};

/// Text held before the run waits for its reader, if it has one, or drops
/// lines, if nobody has read.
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
    /// Somebody has read, so the run waits for the reader.
    read: bool,
    /// Commands that wait for the run, which then waits for no reader.
    commands: u32,
    /// Lines dropped because nobody read them.
    lost: u64,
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
        held.read = true;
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

    /// Append a line the run tells, waiting for a reader that lags unless a
    /// command waits for the run.
    fn tell(&self, line: &[u8]) {
        let mut held = self.lock();
        while held.bytes.len() >= TEXT_HELD && held.read && held.commands == 0 && !held.abandoned {
            held = self.changed.wait(held).unwrap_or_else(|e| e.into_inner());
        }
        if held.abandoned {
        } else if held.bytes.len() >= TEXT_HELD && !held.read && held.commands == 0 {
            held.lost += 1;
        } else {
            if held.lost > 0 {
                let lost = format!("TEXT_LOST lines={}\n", std::mem::take(&mut held.lost));
                held.bytes.extend(lost.bytes());
            }
            held.bytes.extend(line);
        }
        drop(held);
        self.changed.notify_all();
    }

    /// Append the line that answers a command, which waits for nobody.
    fn answer(&self, line: &[u8]) {
        self.set(|held| {
            if !held.abandoned {
                held.bytes.extend(line);
            }
        });
    }

    /// Until the value goes, the run waits for no reader.
    fn let_run(&self) -> LetRun<'_> {
        self.set(|held| held.commands += 1);
        LetRun(self)
    }
}

struct LetRun<'a>(&'a Text);

impl Drop for LetRun<'_> {
    fn drop(&mut self) {
        self.0.set(|held| held.commands -= 1);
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

}

impl Write for TextWriter {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.part.extend_from_slice(bytes);
        if let Some(end) = self.part.iter().rposition(|&b| b == b'\n') {
            self.text.tell(&self.part[..=end]);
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
        self.0.text.tell(&self.0.part);
        self.0.text.set(|held| held.ended = true);
    }
}

/// Write the run's events into `file` as they come, and its end.
fn record(
    mut file: EventFile<Box<dyn Write + Send>>,
    session: &Handle,
    key: SessionKey,
    end: Option<VirtualTime>,
) -> Result<(), String> {
    let mut news = 0;
    while let Some(now) = session.shared().pulse.wait(news) {
        news = now;
        file.take(session, key, |_| {})?;
    }
    file.take(session, key, |_| {})?;
    let closing = Closing::of(session, key);
    let report = closing.info.as_ref().and_then(|info| info.last_stop.clone()).ok_or("the run ended without a report")?;
    let lost = file.counts().1;
    let (code, message) = verdict(&report, end, lost);
    file.end(key, &closing, Some(&report), (code, &message)).map_err(|e| format!("writing events: {e}"))?;
    match lost {
        0 => Ok(()),
        _ => Err(format!("{lost} events were lost before the recording took them")),
    }
}

/// The latest states that the session makes when they are read.
#[derive(Default)]
struct States {
    truth: Latest<TruthRow>,
    live: Latest<LiveRow>,
    progress: Latest<ProgressRow>,
    counters: Latest<Vec<ValueRow>>,
    derived: Latest<DerivedRow>,
    /// What the derived values need of the scene, made on their first read.
    sums: Option<Derived>,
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
    session: Arc<Handle>,
    robot: String,
    text: Arc<Text>,
    feed: Mutex<Feed>,
    readouts: Arc<Readouts>,
    /// The processor slots, by which channels are named.
    slots: [String; 2],
    latest: Mutex<States>,
    /// The physics worker whose steps were last read.
    physics_run: AtomicU32,
    /// The configuration's scene and robot, which derived values are made of.
    config: SessionConfig,
    map: crate::host::MapRequest,
    telemetry: Mutex<Option<telemetry::Writer>>,
    /// Writes the recording of the run's events.
    events: Mutex<Option<JoinHandle<Result<(), String>>>>,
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
        crate::ahead::turn_on();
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
        let source = config.robot.sdf.to_string_lossy().into_owned();
        let model = crate::host::chosen(Some(source.strip_prefix("builtin:").unwrap_or(&source)));
        let kept = config.clone();
        let (session, states) = host.create_attached(SessionRole::Application, config, attach).sentence()?;
        let slots = board_slots(&model?.robot);
        let capabilities = session.info().sentence()?.capabilities;
        let feed = Feed::new(
            capabilities.signals.iter().map(|signal| signal.id.0.as_str()),
            capabilities.channels.iter().map(|channel| channel.id.0.as_str()),
        );
        let readouts = session.published();
        readouts.posted.keep();
        Ok(Self {
            readouts,
            slots,
            latest: Mutex::default(),
            physics_run: AtomicU32::new(0),
            config: kept,
            states,
            host,
            session,
            robot,
            text,
            feed: Mutex::new(feed),
            map,
            telemetry: Mutex::new(writer),
            events: Mutex::new(None),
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

    /// Wait until the run may have something new since `after` (0 at first) and
    /// give the number to wait after next; `None` once the run has ended and
    /// nothing has come since `after`. One thread that waits here and then reads
    /// needs no polling.
    pub fn wait(&self, after: u64) -> Option<u64> {
        self.session.shared().pulse.wait(after)
    }

    /// Where the robot has truly been: a history. `None` for a cursor no read
    /// has given.
    pub fn poses(&self, after: u64, out: &mut [PoseRow]) -> Option<Taken> {
        let placed = self.readouts.posted.placed_at();
        lock(&self.feed).poses(&self.session.shared().store, placed, after, out)
    }

    /// The whole trail of the poses, thinned where it is old: a latest state of
    /// at most [`TRAIL_POINTS`](crate::host::TRAIL_POINTS) points.
    pub fn trail(&self, after: u64, out: &mut [[f64; 2]]) -> Option<Taken> {
        let placed = self.readouts.posted.placed_at();
        lock(&self.feed).trail(&self.session.shared().store, placed, after, out)
    }

    /// New values of the signals: a history.
    pub fn signals(&self, after: u64, out: &mut [SignalRow]) -> Option<Taken> {
        lock(&self.feed).signals(&self.session.shared().store, after, out)
    }

    /// Pauses, keys, faults and the like: a history.
    pub fn marks(&self, after: u64, out: &mut [MarkRow]) -> Option<Taken> {
        lock(&self.feed).marks(&self.session.shared().store, after, out)
    }

    /// Transfers on the buses and edges of the pins, told while the run is
    /// traced and by an MCU alone at all times: a history.
    pub fn pins(&self, after: u64, out: &mut [PinRow]) -> Option<Taken> {
        let taken = self.readouts.posted.read_pins(after, out)?;
        let mut feed = lock(&self.feed);
        let mut ids = [None; PIN_CHANNELS.len()];
        for row in &mut out[..taken.count] {
            let number = (row.channel as usize).saturating_sub(1).min(PIN_CHANNELS.len() - 1);
            row.channel = *ids[number].get_or_insert_with(|| {
                feed.names.id(CHANNEL_NAMES, &crate::host::on_slots(PIN_CHANNELS[number], &self.slots))
            });
        }
        Some(taken)
    }

    /// What the consoles and the engine wrote: a history.
    pub fn console(&self, after: u64, out: &mut [ConsoleRow]) -> Option<Taken> {
        lock(&self.feed).console(&self.session.shared().store, after, out)
    }

    /// The names that rows give by number: a history, which holds every id a
    /// row read before has used.
    pub fn names(&self, after: u64, out: &mut [NameRow]) -> Option<Taken> {
        lock(&self.feed).names(after, out)
    }

    /// Where the robot truly is and where its scanner points: a latest state.
    pub fn truth(&self, after: u64, out: &mut [TruthRow]) -> Option<Taken> {
        let mut states = lock(&self.latest);
        if let Some(row) = self.readouts.truth() {
            states.truth.set(row.into());
        }
        states.truth.read(after, out, std::slice::from_ref)
    }

    /// What the firmware is given and what it commands: a latest state.
    pub fn live(&self, after: u64, out: &mut [LiveRow]) -> Option<Taken> {
        let mut states = lock(&self.latest);
        if let Some(row) = self.readouts.live() {
            states.live.set(row.into());
        }
        states.live.read(after, out, std::slice::from_ref)
    }

    /// The steps of the physics, each with its contact forces: a history.
    pub fn physics(&self, after: u64, out: &mut [PhysicsRow]) -> Option<Taken> {
        let mut run = self.physics_run.load(Ordering::Relaxed);
        let (count, lost) = self.readouts.forces(run, after, out.len(), |i, row| {
            run = row.run;
            out[i] = row.into();
        });
        self.physics_run.store(run, Ordering::Relaxed);
        Some(Taken { count, next: after + lost + count as u64 })
    }

    /// The triangles of the soft bodies, each a kind and three corners: a
    /// latest state.
    pub fn soft_skin(&self, after: u64, out: &mut [[f32; 10]]) -> Option<Taken> {
        self.readouts.soft_skin_since(after, out)
    }

    /// The newest sample of every bearing of the scanner: a latest state.
    pub fn scan(&self, after: u64, out: &mut [RayRow]) -> Option<Taken> {
        // A scanner that stands sees nothing, whoever sampled it last.
        let stands = |flags| flags & (true_pose::FLAG_HEAD | true_pose::FLAG_SPINNING) == true_pose::FLAG_HEAD;
        if self.readouts.truth().is_some_and(|truth| stands(truth.flags)) {
            self.readouts.posted.no_scan();
        }
        self.readouts.posted.read_scan(after, out)
    }

    /// The robot's own map, a [`MapHead`] and its cells as bytes: a latest
    /// state, told while [`tell_robot_map`](Self::tell_robot_map) asks for it.
    pub fn robot_map(&self, after: u64, out: &mut [u8]) -> Option<Taken> {
        self.readouts.posted.read_map(after, out)
    }

    /// The path the robot believes it has driven, in its map's metres: a latest
    /// state.
    pub fn robot_path(&self, after: u64, out: &mut [[f64; 2]]) -> Option<Taken> {
        self.readouts.posted.read_path(after, out)
    }

    /// Take in where the run stands. A session that is gone keeps what it had.
    fn look(&self, states: &mut States) {
        let Ok(info) = self.info() else { return };
        let metrics = |query| self.session.metrics(info.key, query).ok();
        let (Some(run), Some(latest)) = (metrics(MetricsQuery::Run), metrics(MetricsQuery::Latest)) else { return };
        let speed = latest.real_time_ratio.filter(|_| info.state == SessionState::Running);
        let gap = self.readouts.posted.read_gap();
        let flags = u32::from(speed.is_some()) * PROGRESS_SPEED
            | u32::from(gap.is_some()) * PROGRESS_GAP
            | u32::from(gap.is_some_and(|(_, lagging)| lagging)) * PROGRESS_LAGGING;
        states.progress.set(ProgressRow {
            ns: info.clock.committed.0,
            wall_s: run.wall_ns as f64 / 1e9,
            speed: speed.unwrap_or_default(),
            gap_ms: gap.map_or(0.0, |(gap, _)| gap),
            flags,
            reserved: 0,
        });
        states.counters.set(run.counters.iter().map(|(name, value)| ValueRow::new(name, *value)).collect());
    }

    /// The virtual and the wall clock: a latest state.
    pub fn progress(&self, after: u64, out: &mut [ProgressRow]) -> Option<Taken> {
        let mut states = lock(&self.latest);
        self.look(&mut states);
        states.progress.read(after, out, std::slice::from_ref)
    }

    /// What the engine and the chips count, by name: a latest state.
    pub fn counters(&self, after: u64, out: &mut [ValueRow]) -> Option<Taken> {
        let mut states = lock(&self.latest);
        self.look(&mut states);
        states.counters.read(after, out, Vec::as_slice)
    }

    /// An MCU alone, its chip and the link: a latest state.
    pub fn mcu(&self, after: u64, out: &mut [McuRow]) -> Option<Taken> {
        self.readouts.posted.read_mcu(after, out)
    }

    /// The registers of an MCU alone, by name: a latest state.
    pub fn registers(&self, after: u64, out: &mut [ValueRow]) -> Option<Taken> {
        self.readouts.posted.read_registers(after, out)
    }

    /// The motion reports of an MCU alone: a history.
    pub fn reports(&self, after: u64, out: &mut [ReportRow]) -> Option<Taken> {
        self.readouts.posted.read_reports(after, out)
    }

    /// Distance, speed, slip, swept floor and the way to the station: a latest
    /// state, summed as the run goes. The first call reads the scene.
    pub fn derived(&self, after: u64, out: &mut [DerivedRow]) -> Option<Taken> {
        let mut states = lock(&self.latest);
        if states.sums.is_none() {
            let source = self.config.robot.sdf.to_string_lossy();
            states.sums = Derived::new(&self.config, source.strip_prefix("builtin:").unwrap_or(&source)).ok();
        }
        let States { sums, derived, .. } = &mut *states;
        if let Some(sums) = sums {
            let slipped = self.readouts.history.slipped();
            if let Some(row) = self.readouts.posted.driven(|driven| sums.row(driven, slipped)) {
                derived.set(row);
            }
        }
        derived.read(after, out, std::slice::from_ref)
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

    /// Record the run into `out`, as the command line writes its output of an
    /// untraced run, whether this one is traced or not. It is asked before the
    /// start, and closed by [`stop`](Self::stop).
    pub fn record_events(&self, out: Box<dyn Write + Send>) -> Result<(), String> {
        let info = self.info()?;
        if info.state != SessionState::Created {
            return Err("a run is recorded from its start".into());
        }
        let file = EventFile::begin(out, &info).map_err(|e| format!("writing events: {e}"))?.untraced();
        let (session, key, end) = (self.session.clone(), info.key, info.config.end);
        let writer = std::thread::Builder::new()
            .name("sweepersim-events".into())
            .spawn(move || record(file, &session, key, end))
            .map_err(|e| e.to_string())?;
        *lock(&self.events) = Some(writer);
        Ok(())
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
        self.text.answer(line.as_bytes());
    }

    pub fn pause(&self) -> Result<(), String> {
        let _run = self.text.let_run();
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
        let _run = self.text.let_run();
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
        let _run = self.text.let_run();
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
        let _run = self.text.let_run();
        let info = self.info()?;
        self.session.stop(info.key).sentence()?;
        let mut ended = self.state()?;
        // Where the run stands can be asked only while the session is there.
        self.look(&mut lock(&self.latest));
        let key = self.info()?.key;
        // Held while the session goes, so that nobody asks it where it stands.
        let mut cache = lock(&self.ended);
        if let Err(why) = self.finish(key) {
            ended.error.get_or_insert(why);
        }
        *cache = Some(ended.clone());
        Ok(ended)
    }

    /// Destroy the session, which has stopped, and close the recordings it was
    /// writing.
    fn finish(&self, key: SessionKey) -> Result<(), String> {
        // Nothing follows: the recording takes what there is and ends.
        self.session.shared().pulse.end();
        let writer = lock(&self.events).take();
        let events = writer.map_or(Ok(()), |writer| {
            writer.join().unwrap_or_else(|_| Err("the events' writer panicked".into()))
        });
        self.host.destroy(key).sentence()?;
        let writer = lock(&self.telemetry).take();
        writer.map_or(Ok(()), telemetry::Writer::finish).and(events)
    }
}

impl Drop for AppSession {
    fn drop(&mut self) {
        // A run that waits for a reader must go on to end.
        self.text.set(|held| held.abandoned = true);
        if let Ok(info) = self.session.info() {
            if self.host.session(info.key.id).is_ok() {
                let _ = self.session.stop(info.key);
                let _ = self.finish(info.key);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_text_that_lags_holds_its_writer_but_no_command() {
        let text = Arc::new(Text::default());
        let full = vec![b'x'; TEXT_HELD];
        // Nobody reads: what does not fit is dropped.
        text.tell(&full);
        text.tell(b"dropped\n");
        let mut out = vec![0; TEXT_HELD];
        assert_eq!(text.read(0, &mut out), Some(TEXT_HELD));
        // The reader hears how much is missing.
        text.tell(&full);
        let mut after = TEXT_HELD as u64;
        let lost = b"TEXT_LOST lines=1\n".len();
        assert_eq!(text.read(after, &mut out), Some(TEXT_HELD));
        assert_eq!(&out[..lost], b"TEXT_LOST lines=1\n");
        after += TEXT_HELD as u64;
        assert_eq!(text.read(after, &mut out), Some(lost));
        after += lost as u64;
        // Somebody reads now: the writer waits for the reader.
        text.tell(&full);
        let writer = text.clone();
        let held = std::thread::spawn(move || writer.tell(b"more\n"));
        std::thread::sleep(Duration::from_millis(50));
        assert!(!held.is_finished(), "the writer waits for the reader");
        // A command lets it go on.
        let run = text.let_run();
        held.join().unwrap();
        drop(run);
        assert_eq!(text.read(after, &mut out), Some(TEXT_HELD));
        // A cursor that is not the reader's is refused.
        assert_eq!(text.read(0, &mut out), None);
        text.set(|held| held.abandoned = true);
        text.tell(&full);
        text.tell(b"dropped\n");
    }
}
