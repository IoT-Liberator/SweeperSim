// SPDX-License-Identifier: Apache-2.0
//! A run as a desktop app drives it: one session, and what the app draws from,
//! as typed rows. Opening and commanding may wait for the run, and `wait` waits
//! for something new, so an app calls none of them on the thread that draws.
//!
//! What is drawn comes in two shapes: histories, rows in order of time that a
//! reader takes with a cursor, and latest states, one row or block with a
//! revision that says whether it changed. Reading them never waits for the run,
//! and a run waits for none of them.

use crate::{
    host::{
        derived_state::Derived, feed::Feed, handle::Handle, latest::Latest, Attach, EngineHost,
        HostSettings, Taken,
    },
    host::{rows::*, verdict, Closing, EventFile},
    library_runner::stuck_library,
    observe::readouts::Readouts,
    observe::{telemetry, true_pose},
    robot_classes::class_of,
    session::*,
    tick,
};
use std::{
    collections::BTreeMap,
    fs::File,
    io::Write,
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex, MutexGuard,
    },
    thread::JoinHandle,
    time::{Duration, Instant},
};
use sweepersim_error::{Context, Error};

/// How long an input may take to be taken before its call returns.
const ANSWER: Duration = Duration::from_secs(5);

/// Write the run's events into `file` as they come, and its end.
fn record(
    mut file: EventFile<Box<dyn Write + Send>>,
    session: &Handle,
    key: SessionKey,
    end: Option<VirtualTime>,
) -> Result<(), Error> {
    let mut news = 0;
    while let Some(now) = session.shared().pulse.wait(news) {
        news = now;
        file.take(session, key, |_| {})?;
    }
    file.take(session, key, |_| {})?;
    let closing = Closing::of(session, key);
    let report = closing
        .info
        .as_ref()
        .and_then(|info| info.last_stop.clone())
        .ok_or_else(|| Error::fault("the run ended without a report"))?;
    let lost = file.counts().1;
    let (code, message) = verdict(&report, end, lost);
    file.end(key, &closing, Some(&report), (code, &message))
        .context("writing events")?;
    match lost {
        0 => Ok(()),
        _ => Err(Error::fault(format!(
            "{lost} events were lost before the recording took them"
        ))),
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
    /// None before the first read, `Some(None)` where it could not be made.
    sums: Option<Option<Derived>>,
}

#[derive(Default)]
struct PhysicsRead {
    /// The physics worker whose steps were last read.
    run: u32,
    /// Steps from before the run, which no row tells: a row's cursor counts
    /// without them.
    before_start: u64,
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
    commands: &'static [RobotCommand],
    controls: Controls,
    mcu_console: Option<String>,
    feed: Mutex<Feed>,
    readouts: Arc<Readouts>,
    /// The names of the channels the robot's pin rows number from 1.
    pin_channels: Vec<String>,
    latest: Mutex<States>,
    /// Where the reading of the physics' history stands.
    physics: Mutex<PhysicsRead>,
    /// The configuration's scene and robot, which derived values are made of.
    config: SessionConfig,
    map: crate::host::MapRequest,
    telemetry: Mutex<Option<telemetry::Writer>>,
    /// Writes the recording of the run's events.
    events: Mutex<Option<JoinHandle<Result<(), Error>>>>,
    /// Where the run stood when it was stopped.
    ended: Mutex<Option<RunState>>,
    /// The run towards a [`Milestone`], while one may be under way.
    awaited: Mutex<Option<RunTicket>>,
    /// Tracing was asked for before the start.
    trace_from_start: AtomicBool,
    /// Stop was asked for: what a start under way still says does nothing.
    stop_asked: AtomicBool,
    /// Held while the run is being stopped, which two threads may ask.
    stopping: Mutex<()>,
}

/// Whether an input's outcome arrives while the run is left in `state`: a run
/// that stands still takes it only where it applies inputs at once, and else
/// with its next step.
fn outcome_comes(state: SessionState, applies_while_still: bool) -> bool {
    state == SessionState::Running || (state == SessionState::Paused && applies_while_still)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_paused_run_that_takes_inputs_at_its_next_step_is_not_waited_for() {
        assert!(!outcome_comes(SessionState::Paused, false));
        assert!(outcome_comes(SessionState::Paused, true));
        assert!(outcome_comes(SessionState::Running, false));
    }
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
        | SessionError::NotAnswering { detail }
        | SessionError::BackendFailure { detail, .. } => detail.clone(),
    }
}

trait Sentence<T> {
    fn sentence(self) -> Result<T, Error>;
}

impl<T> Sentence<T> for SessionResult<T> {
    fn sentence(self) -> Result<T, Error> {
        self.map_err(|error| Error::refused(sentence(&error)).caused_by(error))
    }
}

impl AppSession {
    /// The configuration of an app's run of `robot` (what `--robot` takes):
    /// from its dock, at real time. An app changes what it asks otherwise.
    pub fn config(
        robot: &str,
        scene: PathBuf,
        slots: BTreeMap<SlotId, SlotImage>,
    ) -> Result<SessionConfig, Error> {
        Ok(SessionConfig {
            robot: crate::host::robot_model(Some(robot))?,
            scene: SceneConfig {
                asset: scene,
                start: StartPose::Dock,
            },
            slots,
            seed: 0,
            pace: Pace::RealTime,
            coupling: Coupling::Parallel,
            recording: RecordingConfig {
                max_trace_bytes: super::WRITTEN_EVENT_BYTES,
                signal_interval: None,
            },
            battery_soc: None,
            board: BoardOptions::default(),
            libraries: Default::default(),
            end: None,
        })
    }

    /// Make and validate a session, without starting it.
    pub fn open(
        config: SessionConfig,
        host: HostSettings,
        record: Option<Recording>,
    ) -> Result<Self, Error> {
        stuck_library::check()?;
        crate::warmup::enable();
        let robot = config.robot.id.clone();
        let host = EngineHost::new(host);
        let map = crate::host::MapRequest::default();
        let (recorder, writer) = record
            .map(|r| telemetry::start(r.file, r.power))
            .transpose()?
            .unzip();
        let attach = Attach {
            telemetry: recorder,
            robot_map: map.clone(),
        };
        let source = config.robot.sdf.to_string_lossy().into_owned();
        let model = crate::host::chosen(Some(&source));
        let kept = config.clone();
        let session = host
            .create_attached(SessionRole::Application, config, attach)
            .sentence()?;
        let robot_description = model?.robot;
        let pin_channels =
            (class_of(robot_description.board.as_deref()).pin_channels)(&robot_description);
        let capabilities = session.info().sentence()?.capabilities;
        let feed = Feed::new(
            capabilities
                .signals
                .iter()
                .map(|signal| signal.id.0.as_str()),
            capabilities
                .channels
                .iter()
                .map(|channel| channel.id.0.as_str()),
            crate::description::lanes(&robot_description.processors),
        );
        let readouts = session.published();
        readouts.posted.keep();
        let commands = capabilities.commands;
        let controls = capabilities.controls();
        let mcu_console = capabilities
            .mcu_console
            .as_ref()
            .map(|channel| channel.0.clone());
        Ok(Self {
            readouts,
            pin_channels,
            latest: Mutex::default(),
            physics: Mutex::default(),
            config: kept,
            host,
            session,
            robot,
            commands,
            controls,
            mcu_console,
            feed: Mutex::new(feed),
            map,
            telemetry: Mutex::new(writer),
            events: Mutex::new(None),
            ended: Mutex::new(None),
            awaited: Mutex::new(None),
            trace_from_start: AtomicBool::new(false),
            stop_asked: AtomicBool::new(false),
            stopping: Mutex::default(),
        })
    }

    /// The robot's name.
    pub fn robot(&self) -> &str {
        &self.robot
    }

    /// The commands the run takes.
    pub fn commands(&self) -> &'static [RobotCommand] {
        self.commands
    }

    /// Whether the run takes a speed and can be stepped.
    pub fn controls(&self) -> Controls {
        self.controls
    }

    /// The channel of the run's MCU console, if it has one.
    pub fn mcu_console(&self) -> Option<&str> {
        self.mcu_console.as_deref()
    }

    /// Wait until the run may have something new since `after` (0 at first) and
    /// give the number to wait after next; `None` once the run has ended and
    /// nothing has come since `after`. One thread that waits here and then reads
    /// needs no polling.
    pub fn wait(&self, after: u64) -> Option<u64> {
        self.session.shared().pulse.wait(after)
    }

    /// Let a [`wait`](Self::wait) return though the run has nothing new: a
    /// reader has something else to take, and a paused run tells nothing.
    pub fn wake(&self) {
        self.session.shared().pulse.beat();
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
        let mut ids = vec![None; self.pin_channels.len()];
        for row in &mut out[..taken.count] {
            let number = (row.channel as usize)
                .saturating_sub(1)
                .min(self.pin_channels.len() - 1);
            row.channel = *ids[number]
                .get_or_insert_with(|| feed.names.id(CHANNEL_NAMES, &self.pin_channels[number]));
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
            let ns = self.readouts.posted.run_ns(row.ticks);
            states.truth.set(TruthRow { ns, ..row.into() });
        }
        states.truth.read(after, out, std::slice::from_ref)
    }

    /// What the firmware is given and what it commands: a latest state.
    pub fn live(&self, after: u64, out: &mut [LiveRow]) -> Option<Taken> {
        let mut states = lock(&self.latest);
        if let Some(row) = self.readouts.live() {
            let ns = self.readouts.posted.run_ns(row.ticks);
            states.live.set(LiveRow { ns, ..row.into() });
        }
        states.live.read(after, out, std::slice::from_ref)
    }

    /// The steps of the physics, each with its contact forces: a history.
    pub fn physics(&self, after: u64, out: &mut [PhysicsRow]) -> Option<Taken> {
        let mut read = lock(&self.physics);
        loop {
            let from = after + read.before_start;
            let (mut run, mut kept, mut early) = (read.run, 0, 0);
            let (_, lost) = self.readouts.forces(run, from, out.len(), |_, row| {
                run = row.run;
                match self.readouts.posted.since_start(row.ticks) {
                    Some(ns) => {
                        out[kept] = PhysicsRow { ns, ..row.into() };
                        kept += 1;
                    }
                    None => early += 1,
                }
            });
            read.run = run;
            read.before_start += early;
            // Where all of a batch came before the run, the next may not.
            if kept > 0 || lost > 0 || early == 0 {
                return Some(Taken {
                    count: kept,
                    next: after + lost + kept as u64,
                });
            }
        }
    }

    /// The triangles of the soft bodies, each a kind and three corners: a
    /// latest state.
    pub fn soft_skin(&self, after: u64, out: &mut [[f32; 10]]) -> Option<Taken> {
        self.readouts.soft_skin_since(after, out)
    }

    /// The newest sample of every bearing of the scanner: a latest state.
    pub fn scan(&self, after: u64, out: &mut [RayRow]) -> Option<Taken> {
        // A scanner that stands sees nothing, whoever sampled it last.
        let stands = |flags| {
            flags & (true_pose::FLAG_HEAD | true_pose::FLAG_SPINNING) == true_pose::FLAG_HEAD
        };
        if self
            .readouts
            .truth()
            .is_some_and(|truth| stands(truth.flags))
        {
            self.readouts.posted.no_scan();
        }
        self.readouts.posted.read_scan(after, out)
    }

    /// Every point the scanner's light has come back from in the run, one for
    /// each cell of 5 mm: a history, at most [`CLOUD_BATCH`](crate::host::CLOUD_BATCH)
    /// a read. It began anew where `next - count` is not `after`.
    pub fn cloud(&self, after: u64, out: &mut [CloudRow]) -> Option<Taken> {
        self.readouts.posted.read_cloud(after, out)
    }

    /// The robot's own map, a [`MapHead`] and its cells as bytes: a latest
    /// state. An emulated Linux tells it while
    /// [`tell_robot_map`](Self::tell_robot_map) asks for it, firmware
    /// libraries as they print it.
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
        let (Some(run), Some(latest)) = (metrics(MetricsQuery::Run), metrics(MetricsQuery::Latest))
        else {
            return;
        };
        let speed = latest
            .real_time_ratio
            .filter(|_| info.state == SessionState::Running);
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
        states.counters.set(
            run.counters
                .iter()
                .map(|(name, value)| ValueRow::new(name, *value))
                .collect(),
        );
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
        let States { sums, derived, .. } = &mut *states;
        let sums = sums.get_or_insert_with(|| {
            let made = Derived::new(&self.config, &self.config.robot.sdf.to_string_lossy());
            made.map_err(|error| {
                self.session
                    .say(format!("no distances or coverage: {error}"))
            })
            .ok()
        });
        if let Some(sums) = sums {
            let slipped = self.readouts.history.slipped();
            if let Some(row) = self
                .readouts
                .posted
                .driven(|driven| sums.row(driven, slipped))
            {
                derived.set(row);
            }
        }
        derived.read(after, out, std::slice::from_ref)
    }

    /// Where the run stood when [`stop`](Self::stop) ended it.
    pub fn ended(&self) -> Option<RunState> {
        lock(&self.ended).clone()
    }

    fn info(&self) -> Result<SessionInfo, Error> {
        self.session.info().sentence()
    }

    pub fn state(&self) -> Result<RunState, Error> {
        if let Some(ended) = self.ended() {
            return Ok(ended);
        }
        let info = self.info()?;
        let error = match &info.last_stop {
            Some(StopReport {
                reason: StopReason::Failed(error),
                ..
            }) => Some(sentence(error)),
            _ => None,
        };
        Ok(RunState {
            state: info.state,
            ns: info.clock.committed.0,
            error,
        })
    }

    /// Record the run into `out`, as the command line writes its output of an
    /// untraced run, whether this one is traced or not. It is asked before the
    /// start, and closed by [`stop`](Self::stop).
    pub fn record_events(&self, out: Box<dyn Write + Send>) -> Result<(), Error> {
        // A Stop from another thread closes the writer made here, or nothing is made.
        let _one = lock(&self.stopping);
        if self.stop_asked() {
            return Ok(());
        }
        let info = self.info()?;
        if info.state != SessionState::Created {
            return Err(Error::fault("a run is recorded from its start"));
        }
        let file = EventFile::begin(out, &info)
            .context("writing events")?
            .untraced();
        let (session, key, end) = (self.session.clone(), info.key, info.config.end);
        let builder = std::thread::Builder::new().name("sweepersim-events".into());
        let writer =
            stuck_library::spawn_beside_load(builder, move || record(file, &session, key, end))
                .map_err(|e| Error::fault(e.to_string()).caused_by(e))?;
        *lock(&self.events) = Some(writer);
        Ok(())
    }

    /// Load the robot and stand paused at time zero.
    pub fn start(&self) -> Result<(), Error> {
        let started = self.load();
        // A Stop that came first has ended the session before its load: that is
        // no fault of the start. A load that was given up says why.
        match started {
            Err(_) if self.stop_asked() && !self.session.gave_up() => Ok(()),
            other => other,
        }
    }

    fn load(&self) -> Result<(), Error> {
        let key = self.info()?.key;
        self.session.start(key).sentence()?;
        if self.trace_from_start.swap(false, Ordering::Relaxed) {
            self.set_trace(true)?;
        }
        Ok(())
    }

    fn stop_asked(&self) -> bool {
        self.stop_asked.load(Ordering::Acquire)
    }

    /// Ask the run for something, unless it has been asked to end: what an app
    /// still says to it then is no fault, also when the Stop comes meanwhile.
    fn unless_stopped(&self, ask: impl FnOnce() -> Result<(), Error>) -> Result<(), Error> {
        if self.stop_asked() {
            return Ok(());
        }
        ask().or_else(|why| if self.stop_asked() { Ok(()) } else { Err(why) })
    }

    pub fn pause(&self) -> Result<(), Error> {
        self.unless_stopped(|| {
            let info = self.info()?;
            if info.state == SessionState::Running {
                self.session
                    .pause(info.key, PauseCause::Requested)
                    .sentence()?;
            }
            Ok(())
        })
    }

    pub fn resume(&self) -> Result<(), Error> {
        self.unless_stopped(|| {
            let info = self.info()?;
            if info.state != SessionState::Running {
                self.session.resume(info.key).sentence()?;
            }
            Ok(())
        })
    }

    /// Run until `milestone` comes, and pause there.
    pub fn run_until(&self, milestone: Milestone) -> Result<(), Error> {
        self.pause()?;
        let key = self.info()?.key;
        let request = RunUntil {
            reaching: Some(milestone),
            ..RunUntil::default()
        };
        *lock(&self.awaited) = Some(self.session.run_until(key, request).sentence()?);
        Ok(())
    }

    /// Let a run that waits for a [`Milestone`] go on without waiting.
    fn stop_waiting(&self) -> Result<(), Error> {
        let Some(ticket) = lock(&self.awaited).take() else {
            return Ok(());
        };
        if let RunProgress::Running(_) = self.session.poll_run(ticket).sentence()? {
            self.session
                .pause(ticket.session, PauseCause::Requested)
                .sentence()?;
            self.session.resume(ticket.session).sentence()?;
        }
        Ok(())
    }

    /// Run `length` of virtual time and return when paused.
    pub fn step(&self, length: VirtualDuration) -> Result<(), Error> {
        let info = self.info()?;
        // To the tick: that many after where the run stands.
        let deadline = VirtualTime(tick::ns(tick::from_ns(
            info.clock.committed.0.saturating_add(length.0),
        )));
        let request = RunUntil {
            deadline: Some(deadline),
            ..RunUntil::default()
        };
        let ticket = self.session.run_until(info.key, request).sentence()?;
        while let RunProgress::Running(_) = self.session.poll_run(ticket).sentence()? {
            if let Some(why) = self.session.shared().watch.overdue() {
                return Err(Error::fault(why));
            }
            std::thread::sleep(Duration::from_millis(1));
        }
        Ok(())
    }

    pub fn set_pace(&self, pace: Pace) -> Result<(), Error> {
        self.unless_stopped(|| {
            let key = self.info()?.key;
            self.session.set_pace(key, pace).sentence()
        })
    }

    /// Tell the MCU's transfers, or stop telling them. Before the start it is
    /// kept and asked of the run once that stands: a session started as traced
    /// tells nothing of what an emulated Linux does.
    pub fn set_trace(&self, on: bool) -> Result<(), Error> {
        self.unless_stopped(|| {
            let info = self.info()?;
            if info.state == SessionState::Created {
                self.trace_from_start.store(on, Ordering::Relaxed);
                return Ok(());
            }
            self.session.configure_trace(info.key, on).sentence()?;
            Ok(())
        })
    }

    /// Tell the robot's own map every `period` seconds, or not at all.
    pub fn tell_robot_map(&self, period: Option<f64>) {
        self.map.ask(period);
    }

    /// Give `input` and wait for its outcome, where one comes without a run
    /// that has yet to be resumed. Driving ends a wait for a [`Milestone`].
    pub fn input(&self, input: Input) -> Result<(), Error> {
        if matches!(input, Input::Drive { .. }) {
            self.stop_waiting()?;
        }
        let info = self.info()?;
        let request = Injection {
            when: Landing::NextBoundary,
            input,
        };
        let ticket = self.session.inject(info.key, request).sentence()?;
        let begun = Instant::now();
        loop {
            match self.session.poll_injection(ticket).sentence()? {
                InjectionStatus::Rejected(error) => return Err(Error::fault(sentence(&error))),
                InjectionStatus::Pending => {}
                InjectionStatus::Applied { .. } | InjectionStatus::Cancelled { .. } => {
                    return Ok(())
                }
            }
            let state = self.info()?.state;
            if !outcome_comes(state, self.session.applies_while_still()) || begun.elapsed() > ANSWER
            {
                return Ok(());
            }
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    /// Type `bytes` into the console that takes them.
    pub fn type_console(&self, bytes: Vec<u8>) -> Result<(), Error> {
        let info = self.info()?;
        let channel = info
            .capabilities
            .channels
            .iter()
            .find(|c| c.can_inject)
            .ok_or_else(|| Error::fault("this robot has no console to type into"))?;
        self.input(Input::Bus {
            channel: channel.id.clone(),
            bytes,
            spacing: None,
        })
    }

    /// End the run and its recording; where it stood. A recording
    /// that does not close is the error of what is returned.
    pub fn stop(&self) -> Result<RunState, Error> {
        self.stop_asked.store(true, Ordering::Release);
        let _one = lock(&self.stopping);
        if let Some(ended) = self.ended() {
            return Ok(ended);
        }
        let info = self.info()?;
        self.session.stop(info.key).sentence()?;
        let mut ended = self.state()?;
        // Where the run stands can be asked only while the session is there.
        self.look(&mut lock(&self.latest));
        let key = self.info()?.key;
        // Held while the session goes, so that nobody asks it where it stands.
        let mut cache = lock(&self.ended);
        if let Err(why) = self.finish(key) {
            ended.error.get_or_insert(why.to_string());
        }
        *cache = Some(ended.clone());
        Ok(ended)
    }

    /// Destroy the session, which has stopped, and close the recordings it was
    /// writing.
    fn finish(&self, key: SessionKey) -> Result<(), Error> {
        // Nothing follows: the recording takes what there is and ends.
        self.session.shared().pulse.end();
        let writer = lock(&self.events).take();
        let events = writer.map_or(Ok(()), |writer| {
            let written = stuck_library::join(writer)
                .ok_or_else(|| Error::fault("a library that does not answer leaves it unknown whether the events were written"))?;
            written.unwrap_or_else(|_| Err(Error::fault("the events' writer panicked")))
        });
        self.host.destroy(key).sentence()?;
        let writer = lock(&self.telemetry).take();
        writer.map_or(Ok(()), telemetry::Writer::finish).and(events)
    }
}

impl Drop for AppSession {
    fn drop(&mut self) {
        if let Ok(info) = self.session.info() {
            if self.host.session(info.key.id).is_ok() {
                let _ = self.session.stop(info.key);
                let _ = self.finish(info.key);
            }
        }
    }
}
