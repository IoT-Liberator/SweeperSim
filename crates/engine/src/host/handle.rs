// SPDX-License-Identifier: Apache-2.0
//! One session: the lifecycle state machine every adapter shares, the state
//! its backend owner publishes, and the mailbox to that owner.
//!
//! Client calls validate against the published state and the capabilities,
//! then hand work to the owner thread through the mailbox. The owner alone
//! touches the backend; it publishes clock, state, events and observations
//! into [`Shared`] at its barriers. Lock order: `Handle::control`, then
//! `Shared::status`, then `Shared::store`. The owner never takes `control`.

use sweepersim_error::Error;
use super::{pulse::Pulse, session_loop::RobotPlan, store::EventStore};
use crate::library_runner::stuck_library;
use crate::waits::Watch;
use crate::messages::Message;
use crate::observe::{readouts::Readouts, telemetry::Recorder};
use crate::processor::{Inspect, Inspected};
use crate::robot_classes::Happening;
use crate::session::*;
use std::{
    collections::{BTreeMap, VecDeque},
    num::{NonZeroU32, NonZeroU64},
    sync::{mpsc, Arc, Condvar, Mutex, MutexGuard},
    thread::JoinHandle,
    time::{Duration, Instant},
};

/// Work for the owner thread. The handle has already validated it against
/// the state it saw; the owner re-checks what only it can know.
pub(crate) enum Command {
    Run(RunUntil),
    Pause(PauseCause),
    Stop,
    Step { count: NonZeroU32 },
    Inject { id: u64, injection: Injection },
    SetPace(Pace),
    Trace(bool),
    /// Read an emulated processor while it is paused.
    Inspect { slot: SlotId, query: Inspect, reply: mpsc::Sender<Result<Inspected, Error>> },
}

/// What a backend needs to begin: choices made before `start`.
pub(crate) struct Launch {
    pub pace: Pace,
    pub trace: bool,
    /// Inputs admitted before `start`, in admission order.
    pub injections: Vec<(u64, Injection)>,
    pub telemetry: Option<Recorder>,
    pub readouts: Arc<Readouts>,
}

/// Run-rate bookkeeping. Wall quantities are diagnostics only.
#[derive(Default)]
pub(crate) struct Metrics {
    active: Duration,
    running_since: Option<Instant>,
    pub pace_wait: Duration,
    /// (virtual ns, active wall ns) samples, oldest first.
    samples: VecDeque<(u64, u64)>,
    /// The (virtual ns, active wall ns) at the last start, resume or change of
    /// pace: the latest speed is measured from what the run did after it.
    measured_from: (u64, u64),
    pub counters: Vec<(String, u64)>,
}

impl Metrics {
    fn active_ns(&self) -> u64 {
        let running = self.running_since.map_or(Duration::ZERO, |since| since.elapsed());
        (self.active + running).as_nanos() as u64
    }

    pub(crate) fn running(&mut self, on: bool) {
        match (on, self.running_since) {
            (true, None) => {
                self.measure_anew();
                self.running_since = Some(Instant::now());
            }
            (false, Some(since)) => {
                self.active += since.elapsed();
                self.running_since = None;
            }
            _ => {}
        }
    }

    /// The sample the latest speed is measured from: the newest that is
    /// [`LATEST_WALL_NS`] old, of those in which the run has advanced since
    /// the measure began. Without one there is no figure yet, so that what a
    /// run takes to start is not held against its speed.
    fn latest_base(&self, (virtual_ns, wall_ns): (u64, u64)) -> Option<(u64, u64)> {
        let (from_virtual, from_wall) = self.measured_from;
        let found = self.samples.iter().rev().find(|(v, w)| {
            *v > from_virtual && *w > from_wall && *v < virtual_ns && *w + LATEST_WALL_NS <= wall_ns
        });
        found.copied()
    }

    pub(crate) fn measure_anew(&mut self) {
        let reached = self.samples.back().map_or(0, |(v, _)| *v);
        self.measured_from = (reached, self.active_ns());
    }

    pub(crate) fn sample(&mut self, virtual_ns: u64) {
        let wall = self.active_ns();
        if self.samples.back().is_some_and(|(v, _)| *v > virtual_ns) {
            return;
        }
        self.samples.push_back((virtual_ns, wall));
        if self.samples.len() > 4096 {
            self.samples.pop_front();
        }
    }
}

pub(crate) struct Status {
    pub key: SessionKey,
    pub state: SessionState,
    pub clock: Clock,
    pub last_stop: Option<StopReport>,
    pub run: Option<u64>,
    runs: VecDeque<(u64, StopReport)>,
    next_run: u64,
    pub injections: BTreeMap<u64, InjectionStatus>,
    next_injection: u64,
    pub observation: Arc<Observation>,
    pub metrics: Metrics,
    pub pace: Pace,
    pub trace: bool,
    /// The owner has finished; nothing more will be published.
    pub finished: bool,
    /// A Stop waits for the session.
    pub stop_asked: bool,
    /// Destroyed by its host: every handle is invalid.
    pub destroyed: bool,
}

pub(crate) struct Shared {
    pub status: Mutex<Status>,
    pub changed: Condvar,
    pub store: Mutex<EventStore>,
    /// Beats whenever a reader may find something new.
    pub pulse: Pulse,
    /// The calls of the run into workers and libraries.
    pub(crate) watch: Arc<Watch>,
}

/// Wall span of `MetricsQuery::Latest`.
const LATEST_WALL_NS: u64 = 1_000_000_000;

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|e| e.into_inner())
}

pub(crate) fn stop_report(reason: StopReason, clock: Clock) -> StopReport {
    StopReport {
        reason,
        clock,
        matched: None,
        evidence: None,
        completed_steps: 0,
        perturbed: false,
    }
}

impl Shared {
    fn new(
        key: SessionKey,
        clock: Clock,
        scene: Arc<SceneState>,
        start: Pose,
        pace: Pace,
        processors: &[crate::description::ProcessorSpec],
        event_limit: usize,
    ) -> Self {
        let observation = Arc::new(initial_observation(clock.clone(), scene, start));
        Self {
            status: Mutex::new(Status {
                key,
                state: SessionState::Created,
                clock,
                last_stop: None,
                run: None,
                runs: VecDeque::new(),
                next_run: 1,
                injections: BTreeMap::new(),
                next_injection: 1,
                observation,
                metrics: Metrics::default(),
                pace,
                trace: false,
                finished: false,
                stop_asked: false,
                destroyed: false,
            }),
            changed: Condvar::new(),
            store: Mutex::new(EventStore::new(key, event_limit, processors)),
            pulse: Pulse::default(),
            watch: Arc::default(),
        }
    }

    pub(crate) fn status(&self) -> MutexGuard<'_, Status> {
        lock(&self.status)
    }

    pub(crate) fn store(&self) -> MutexGuard<'_, EventStore> {
        lock(&self.store)
    }

    /// A sentence of the engine's own, at where the run stands.
    pub(crate) fn say(&self, sentence: String) {
        let at = self.status().clock.committed;
        self.emit(at, StampTiming::Exact, None, Event::Log(sentence));
        // Whoever waits for the run looks at the watch again.
        self.changed.notify_all();
        self.pulse.beat();
    }

    pub(crate) fn emit(&self, time: VirtualTime, timing: StampTiming, local: Option<LocalTicks>, event: Event) {
        self.emit_told(Happening { time, timing, local, slot: None, event });
    }

    /// [`emit`](Self::emit), as a robot told it.
    pub(crate) fn emit_told(&self, happening: Happening) {
        self.store().push(happening);
    }

    /// The backend loaded and holds at time zero.
    pub(crate) fn loaded(&self, clock: Clock) {
        let mut status = self.status();
        // The load was given up and has ended after all.
        if status.finished {
            return;
        }
        status.state = SessionState::Paused;
        status.clock = clock.clone();
        status.metrics.sample(clock.committed.0);
        drop(status);
        self.emit(clock.committed, StampTiming::Exact, None, Event::State(SessionState::Paused));
        self.changed.notify_all();
        self.pulse.beat();
    }

    pub(crate) fn set_clock(&self, clock: Clock) {
        let mut status = self.status();
        status.metrics.sample(clock.committed.0);
        status.clock = clock;
    }

    pub(crate) fn publish(&self, observation: Observation) {
        self.status().observation = Arc::new(observation);
    }

    /// End the active run, or record a terminal state, and wake waiters.
    pub(crate) fn land(&self, state: SessionState, report: StopReport, timing: StampTiming) {
        let mut status = self.status();
        // What a run that was ended without a library says later changes nothing.
        let ended = matches!(status.state, SessionState::Stopped | SessionState::Failed);
        if ended && self.watch.given_up().is_some() {
            return;
        }
        status.clock = report.clock.clone();
        status.metrics.running(false);
        status.metrics.sample(report.clock.committed.0);
        if let Some(serial) = status.run.take() {
            status.runs.push_back((serial, report.clone()));
            if status.runs.len() > 64 {
                status.runs.pop_front();
            }
        }
        let changed = status.state != state;
        status.state = state;
        if matches!(state, SessionState::Stopped | SessionState::Failed) {
            for outcome in status.injections.values_mut() {
                if *outcome == InjectionStatus::Pending {
                    *outcome = InjectionStatus::Cancelled { at: report.clock.committed };
                }
            }
        }
        let at = report.clock.committed;
        status.last_stop = Some(report);
        // Written before the state can be read, or a reader that sees it and
        // drains the events misses this one. Lock order: status, store.
        if changed {
            self.emit(at, timing, None, Event::State(state));
        }
        drop(status);
        self.changed.notify_all();
        self.pulse.beat();
    }

    pub(crate) fn fail(&self, backend: &str, detail: String, clock: Clock) {
        // A worker ended on the user's word fails for that reason.
        let detail = self.watch.given_up().unwrap_or(detail);
        let error = SessionError::BackendFailure { backend: backend.into(), detail: detail.clone() };
        self.emit(clock.committed, StampTiming::Exact, None, Event::Log(format!("{backend} failed: {detail}")));
        self.land(SessionState::Failed, stop_report(StopReason::Failed(error), clock), StampTiming::Exact);
    }

    pub(crate) fn injection(&self, id: u64, outcome: InjectionStatus) {
        lock(&self.status).injections.insert(id, outcome);
        self.changed.notify_all();
    }

    /// The owner thread is gone, whatever the reason.
    pub(crate) fn finished(&self) {
        let mut status = self.status();
        status.finished = true;
        status.metrics.running(false);
        drop(status);
        self.changed.notify_all();
        self.pulse.end();
    }

    pub(crate) fn set_counters(&self, counters: Vec<(String, u64)>) {
        self.status().metrics.counters = counters;
    }

    pub(crate) fn add_pace_wait(&self, wait: Duration) {
        self.status().metrics.pace_wait += wait;
    }
}

/// How long a run is given to fail once its worker has been ended.
const LET_GO: Duration = Duration::from_secs(2);

/// Marks the end of an owner thread on every path, a panic included, so
/// that no caller waits for an owner that is gone.
pub(crate) struct OwnerExit<'a> {
    pub shared: &'a Shared,
    pub backend: &'static str,
}

impl Drop for OwnerExit<'_> {
    fn drop(&mut self) {
        if std::thread::panicking() {
            let clock = self.shared.status().clock.clone();
            self.shared.fail(self.backend, Message::RunBroke.text(), clock);
        }
        self.shared.finished();
    }
}

struct Control {
    mailbox: Option<mpsc::Sender<Command>>,
    owner: Option<JoinHandle<()>>,
    /// An owner thread was left to a call that does not return.
    abandoned: bool,
    /// Inputs admitted before `start`.
    early: Vec<(u64, Injection)>,
    telemetry: Option<Recorder>,
}

pub(crate) struct Handle {
    /// What a viewer reads of the runs of this session.
    readouts: Arc<Readouts>,
    id: SessionId,
    role: SessionRole,
    mode: RunMode,
    config: Arc<SessionConfig>,
    capabilities: Arc<Capabilities>,
    plan: RobotPlan,
    shared: Arc<Shared>,
    control: Mutex<Control>,
    initial: Clock,
    start: Pose,
    scene: Arc<SceneState>,
    /// The processor slots, the navigating one first.
    lanes: Vec<String>,
    floors: Vec<String>,
}

pub(crate) fn initial_observation(clock: Clock, scene: Arc<SceneState>, start: Pose) -> Observation {
    Observation {
        clock,
        scene,
        truth: GroundTruth {
            at: VirtualTime(0),
            pose: start,
            linear_velocity_m_s: None,
            angular_velocity_rad_s: None,
            wheels: Vec::new(),
            contacts: Vec::new(),
        },
        sensors: Vec::new(),
        actuators: Vec::new(),
        estimate: EstimateState::Unavailable { detail: "no firmware output yet".into() },
    }
}

fn unsupported<T>(operation: &'static str, detail: impl Into<String>) -> SessionResult<T> {
    Err(SessionError::Unsupported { operation, detail: detail.into() })
}

fn invalid_state<T>(state: SessionState, detail: impl Into<String>) -> SessionResult<T> {
    Err(SessionError::InvalidState { state: Some(state), detail: detail.into() })
}

fn invalid<T>(detail: impl Into<String>) -> SessionResult<T> {
    Err(SessionError::InvalidArgument { detail: detail.into() })
}

pub(crate) struct HandleParts {
    pub id: SessionId,
    pub role: SessionRole,
    pub mode: RunMode,
    pub config: SessionConfig,
    pub capabilities: Capabilities,
    pub plan: RobotPlan,
    pub initial: Clock,
    pub start: Pose,
    pub telemetry: Option<Recorder>,
    pub readouts: Arc<Readouts>,
    pub processors: Vec<crate::description::ProcessorSpec>,
    pub floors: Vec<String>,
}

impl Handle {
    pub(crate) fn new(parts: HandleParts) -> Self {
        let key = SessionKey { id: parts.id, generation: Generation(0) };
        let limit = usize::try_from(parts.config.recording.max_trace_bytes.get()).unwrap_or(usize::MAX);
        let scene = Arc::new(SceneState {
            revision: 0,
            config: parts.config.scene.clone(),
        });
        let (clock, pace) = (parts.initial.clone(), parts.config.pace);
        let shared = Arc::new(Shared::new(key, clock, scene.clone(), parts.start, pace, &parts.processors, limit));
        Self {
            lanes: crate::description::lanes(&parts.processors),
            readouts: parts.readouts,
            floors: parts.floors,
            id: parts.id,
            role: parts.role,
            mode: parts.mode,
            capabilities: Arc::new(parts.capabilities),
            config: Arc::new(parts.config),
            plan: parts.plan,
            shared,
            control: Mutex::new(Control {
                mailbox: None,
                owner: None,
                abandoned: false,
                early: Vec::new(),
                telemetry: parts.telemetry,
            }),
            initial: parts.initial,
            start: parts.start,
            scene,
        }
    }

    pub(crate) fn say(&self, sentence: String) {
        self.shared.say(sentence);
    }

    /// A Stop ended the run without what did not answer.
    pub(crate) fn gave_up(&self) -> bool {
        self.shared.watch.given_up().is_some()
    }

    pub(crate) fn id(&self) -> SessionId {
        self.id
    }

    /// Whether an input given while the run stands still is applied at once.
    pub(crate) fn applies_while_still(&self) -> bool {
        self.plan.manner.live_inputs
    }

    pub(crate) fn shared(&self) -> &Arc<Shared> {
        &self.shared
    }

    /// What the runs of this session publish, also after its end.
    pub(super) fn published(&self) -> Arc<Readouts> {
        self.readouts.clone()
    }

    fn inspect(
        &self, key: SessionKey, slot: &SlotId, operation: SlotOperation, name: &'static str, query: Inspect,
    ) -> SessionResult<Inspected> {
        let control = lock(&self.control);
        let status = self.check(key)?;
        if !self.capabilities.supports_slot(slot, operation) {
            return unsupported(
                name,
                "only an emulated processor running the owner's own image can be read; vendor images are refused",
            );
        }
        if status.state != SessionState::Paused {
            return invalid_state(status.state, "inspection needs a paused session");
        }
        drop(status);
        let (reply, answer) = mpsc::channel();
        self.send(&control, Command::Inspect { slot: slot.clone(), query, reply })?;
        drop(control);
        match answer.recv_timeout(Duration::from_secs(10)) {
            Ok(Ok(inspected)) => Ok(inspected),
            Ok(Err(detail)) => invalid(detail.to_string()),
            Err(_) => Err(SessionError::BackendFailure { backend: "emulated".into(), detail: "the board did not answer".into() }),
        }
    }

    fn supports(&self, operation: SessionOperation, name: &'static str) -> SessionResult<()> {
        if self.capabilities.operations.contains(&operation) {
            Ok(())
        } else {
            unsupported(name, format!("not implemented by the {} backend", self.plan.manner.backend))
        }
    }

    /// Validate a caller's key against the current generation.
    fn check<'a>(&'a self, key: SessionKey) -> SessionResult<MutexGuard<'a, Status>> {
        if key.id != self.id {
            return invalid("key names another session");
        }
        let status = self.shared.status();
        if status.destroyed {
            return Err(SessionError::InvalidState { state: Some(status.state), detail: "destroyed".into() });
        }
        if status.key.generation != key.generation {
            return Err(SessionError::InvalidState {
                state: Some(status.state),
                detail: format!("stale generation {}; current is {}", key.generation.0, status.key.generation.0),
            });
        }
        Ok(status)
    }

    fn send(&self, control: &Control, command: Command) -> SessionResult<()> {
        let mailbox = control.mailbox.as_ref().ok_or(SessionError::InvalidState {
            state: None,
            detail: "the backend is not running".into(),
        })?;
        mailbox.send(command).map_err(|_| SessionError::BackendFailure {
            backend: self.plan.manner.backend.into(),
            detail: "the backend owner exited".into(),
        })
    }

    /// Wait until `done` holds or the owner has finished.
    fn wait<'a>(
        &'a self,
        mut status: MutexGuard<'a, Status>,
        mut done: impl FnMut(&Status) -> bool,
    ) -> MutexGuard<'a, Status> {
        while !done(&status) && !status.finished {
            status = self.shared.changed.wait(status).unwrap_or_else(|e| e.into_inner());
        }
        status
    }

    fn info_locked(&self, status: &Status) -> SessionInfo {
        SessionInfo {
            key: status.key,
            role: self.role,
            state: status.state,
            mode: self.mode,
            config: self.config.clone(),
            clock: status.clock.clone(),
            capabilities: self.capabilities.clone(),
            last_stop: status.last_stop.clone(),
        }
    }

    /// Take `status`, of a paused session, into its next run; its number.
    fn begin_run(&self, mut status: MutexGuard<'_, Status>) -> u64 {
        let serial = status.next_run;
        status.next_run += 1;
        status.run = Some(serial);
        status.state = SessionState::Running;
        status.metrics.running(true);
        let committed = status.clock.committed;
        drop(status);
        self.shared.emit(committed, self.capabilities.event_timing, None, Event::State(SessionState::Running));
        self.shared.pulse.beat();
        serial
    }

    fn admit_run(&self, key: SessionKey, request: RunUntil) -> SessionResult<RunTicket> {
        let RunUntil { deadline, reaching } = request;
        if let Some(milestone) = reaching.filter(|m| !self.capabilities.milestones.contains(m)) {
            return unsupported("run_until", format!("this session's robot cannot wait for {milestone:?}"));
        }
        let control = lock(&self.control);
        let mut status = self.check(key)?;
        if status.state != SessionState::Paused {
            return invalid_state(status.state, "a run needs a paused session");
        }
        let committed = status.clock.committed;
        let end = self.config.end;
        if let Some(deadline) = deadline {
            if deadline < committed {
                return invalid(format!("deadline {} ns is in the past ({} ns)", deadline.0, committed.0));
            }
            if end.is_some_and(|end| deadline > end) {
                return invalid("deadline lies beyond the configured end of the timeline");
            }
            match &self.capabilities.deadlines {
                DeadlineSupport::Any { .. } => {}
                DeadlineSupport::ConfiguredEnd if Some(deadline) == end => {}
                DeadlineSupport::ConfiguredEnd => {
                    return unsupported(
                        "run_until",
                        "this backend fixes its horizon when it loads: only the configured end can be a deadline",
                    )
                }
                DeadlineSupport::None => return unsupported("run_until", "no deadlines on this backend"),
            }
        }
        let ticket = |status: &Status, serial| RunTicket { session: status.key, serial: NonZeroU64::new(serial).unwrap() };
        if deadline == Some(committed) {
            let serial = status.next_run;
            status.next_run += 1;
            let ticket = ticket(&status, serial);
            // Nothing to execute: complete at the current frontier.
            let report = stop_report(StopReason::Deadline, status.clock.clone());
            status.runs.push_back((serial, report.clone()));
            status.last_stop = Some(report);
            return Ok(ticket);
        }
        let ticket = ticket(&status, status.next_run);
        self.begin_run(status);
        self.send(&control, Command::Run(request))?;
        Ok(ticket)
    }

    /// Stop the owner and wait for it, whatever its state.
    fn shut_down(&self, control: &mut Control) {
        if let Some(mailbox) = control.mailbox.take() {
            let _ = mailbox.send(Command::Stop);
        }
        if let Some(owner) = control.owner.take() {
            let status = self.wait(self.shared.status(), |s| s.finished || self.shared.watch.overdue().is_some());
            let finished = status.finished;
            drop(status);
            if finished || self.give_up(control) {
                let _ = stuck_library::join(owner);
            }
        }
    }

    /// Stop waiting for the call that is overdue. A worker is ended and its
    /// run fails on its own thread; a call into a library cannot be ended, so
    /// its thread is left to it and the run ends here. False once it is left:
    /// otherwise the owner thread ends by itself and can be joined.
    fn give_up(&self, control: &mut Control) -> bool {
        // It has answered after all: it is waited for like any other.
        let Some(why) = self.shared.watch.give_up() else { return true };
        let until = Instant::now() + LET_GO;
        let mut status = self.shared.status();
        while !status.finished {
            let Some(left) = until.checked_duration_since(Instant::now()).filter(|left| !left.is_zero()) else { break };
            status = self.shared.changed.wait_timeout(status, left).unwrap_or_else(|e| e.into_inner()).0;
        }
        if status.finished {
            return true;
        }
        let (clock, state) = (status.clock.clone(), status.state);
        drop(status);
        control.mailbox = None;
        control.abandoned = true;
        if !matches!(state, SessionState::Stopped | SessionState::Failed) {
            self.shared.fail(self.plan.manner.backend, why, clock);
        }
        self.shared.finished();
        false
    }

    /// Wait until the load has ended, well or not. A Stop from another thread
    /// cannot be taken while this holds the session, so it is heeded here: it
    /// gives up what does not answer.
    fn wait_for_the_load(&self, control: &mut Control) -> MutexGuard<'_, Status> {
        loop {
            let watch = &self.shared.watch;
            let status = self.wait(self.shared.status(), |s| {
                s.state != SessionState::Created || s.stop_asked && watch.overdue().is_some()
            });
            if status.state != SessionState::Created || status.finished {
                return status;
            }
            drop(status);
            if !self.give_up(control) {
                control.owner = None;
                return self.shared.status();
            }
        }
    }

    /// Note that the session is to end, for a start that is under way.
    fn ask_to_stop(&self) {
        self.shared.status().stop_asked = true;
        self.shared.changed.notify_all();
    }

    pub(crate) fn destroy(&self) {
        self.ask_to_stop();
        let mut control = lock(&self.control);
        self.shut_down(&mut control);
        // A run that never began holds its recording still: it ends here.
        control.telemetry = None;
        let mut status = self.shared.status();
        if !matches!(status.state, SessionState::Stopped | SessionState::Failed) {
            status.state = SessionState::Stopped;
        }
        status.finished = true;
        status.destroyed = true;
        drop(status);
        self.shared.changed.notify_all();
        self.shared.pulse.end();
    }
}

impl Drop for Handle {
    fn drop(&mut self) {
        self.destroy();
    }
}

impl Session for Handle {
    fn info(&self) -> SessionResult<SessionInfo> {
        Ok(self.info_locked(&self.shared.status()))
    }

    fn start(&self, key: SessionKey) -> SessionResult<SessionInfo> {
        self.supports(SessionOperation::Start, "start")?;
        stuck_library::check().map_err(|e| SessionError::BackendFailure { backend: self.plan.manner.backend.into(), detail: e.to_string() })?;
        // The caller has to hear of a load that hangs, and go on after it.
        stuck_library::ready_for_a_load();
        let mut control = lock(&self.control);
        let status = self.check(key)?;
        if status.state != SessionState::Created {
            return invalid_state(status.state, "start loads a created session once");
        }
        let launch = Launch {
            pace: status.pace,
            trace: status.trace,
            injections: std::mem::take(&mut control.early),
            telemetry: control.telemetry.take(),
            readouts: self.readouts.clone(),
        };
        drop(status);
        let (mailbox, inbox) = mpsc::channel();
        let owner = match self.plan.launch(self.shared.clone(), inbox, launch) {
            Ok(owner) => owner,
            Err(e) => {
                let detail = format!("cannot start the owner thread: {e}");
                self.shared.fail(self.plan.manner.backend, detail.clone(), self.initial.clone());
                return Err(SessionError::BackendFailure { backend: self.plan.manner.backend.into(), detail });
            }
        };
        control.mailbox = Some(mailbox);
        control.owner = Some(owner);
        let status = self.wait_for_the_load(&mut control);
        if let Some(StopReport { reason: StopReason::Failed(error), .. }) = &status.last_stop {
            if status.state == SessionState::Failed {
                return Err(error.clone());
            }
        }
        Ok(self.info_locked(&status))
    }

    fn run_until(&self, key: SessionKey, request: RunUntil) -> SessionResult<RunTicket> {
        self.supports(SessionOperation::RunUntil, "run_until")?;
        self.admit_run(key, request)
    }

    fn poll_run(&self, ticket: RunTicket) -> SessionResult<RunProgress> {
        let status = self.check(ticket.session)?;
        let serial = ticket.serial.get();
        if status.run == Some(serial) {
            return Ok(RunProgress::Running(status.clock.clone()));
        }
        status
            .runs
            .iter()
            .find(|(s, _)| *s == serial)
            .map(|(_, report)| RunProgress::Complete(report.clone()))
            .ok_or(SessionError::InvalidArgument { detail: "unknown or expired run ticket".into() })
    }

    fn pause(&self, key: SessionKey, cause: PauseCause) -> SessionResult<StopReport> {
        self.supports(SessionOperation::Pause, "pause")?;
        let control = lock(&self.control);
        let status = self.check(key)?;
        match status.state {
            SessionState::Paused => Ok(stop_report(StopReason::Paused(cause), status.clock.clone())),
            SessionState::Running => {
                let serial = status.run;
                drop(status);
                // A failed send means the owner just finished the run and is
                // exiting; its report, published before it is gone, answers.
                let _ = self.send(&control, Command::Pause(cause));
                let watch = &self.shared.watch;
                let status = self.wait(self.shared.status(), |s| s.run != serial || watch.overdue().is_some());
                if status.run == serial {
                    if let Some(why) = watch.overdue() {
                        return Err(SessionError::InvalidState { state: Some(status.state), detail: why });
                    }
                }
                let serial = serial.unwrap_or_default();
                status
                    .runs
                    .iter()
                    .rev()
                    .find(|(s, _)| *s == serial)
                    .map(|(_, report)| report.clone())
                    .or_else(|| status.last_stop.clone())
                    .ok_or(SessionError::InvalidState {
                        state: Some(status.state),
                        detail: "the run ended without a report".into(),
                    })
            }
            state => invalid_state(state, "nothing to pause"),
        }
    }

    fn resume(&self, key: SessionKey) -> SessionResult<RunTicket> {
        self.supports(SessionOperation::Resume, "resume")?;
        self.admit_run(key, RunUntil::default())
    }

    fn stop(&self, key: SessionKey) -> SessionResult<StopReport> {
        self.supports(SessionOperation::Stop, "stop")?;
        self.ask_to_stop();
        let mut control = lock(&self.control);
        let mut status = self.check(key)?;
        status.stop_asked = false;
        match status.state {
            SessionState::Created => {
                let report = stop_report(StopReason::Stopped, status.clock.clone());
                control.early.clear();
                status.state = SessionState::Stopped;
                status.last_stop = Some(report.clone());
                for outcome in status.injections.values_mut() {
                    *outcome = InjectionStatus::Cancelled { at: VirtualTime(0) };
                }
                Ok(report)
            }
            SessionState::Running | SessionState::Paused => {
                drop(status);
                let _ = self.send(&control, Command::Stop);
                let over = |s: &Status| matches!(s.state, SessionState::Stopped | SessionState::Failed);
                let status = loop {
                    let status = self.wait(self.shared.status(), |s| over(s) || self.shared.watch.overdue().is_some());
                    if over(&status) || status.finished {
                        break status;
                    }
                    drop(status);
                    if !self.give_up(&mut control) {
                        control.owner = None;
                        break self.shared.status();
                    }
                };
                status.last_stop.clone().ok_or(SessionError::InvalidState {
                    state: Some(status.state),
                    detail: "stopped without a report".into(),
                })
            }
            SessionState::Stopped | SessionState::Failed => status
                .last_stop
                .clone()
                .ok_or(SessionError::InvalidState { state: Some(status.state), detail: "no stop report".into() }),
        }
    }

    fn reset(&self, key: SessionKey) -> SessionResult<SessionInfo> {
        self.supports(SessionOperation::Reset, "reset")?;
        let mut control = lock(&self.control);
        let status = self.check(key)?;
        let started = match status.state {
            SessionState::Created => false,
            SessionState::Paused | SessionState::Stopped | SessionState::Failed => true,
            SessionState::Running => return invalid_state(status.state, "pause before reset"),
        };
        if control.abandoned {
            return invalid_state(status.state, "this run was ended without a library; open a new session");
        }
        drop(status);
        self.shut_down(&mut control);
        control.early.clear();
        let mut status = self.shared.status();
        let key = SessionKey { id: self.id, generation: Generation(status.key.generation.0 + 1) };
        status.key = key;
        status.state = SessionState::Created;
        status.clock = self.initial.clone();
        status.last_stop = None;
        status.run = None;
        status.runs.clear();
        status.injections.clear();
        status.metrics = Metrics::default();
        status.finished = false;
        let first = initial_observation(self.initial.clone(), self.scene.clone(), self.start);
        status.observation = Arc::new(first);
        let limit = usize::try_from(self.config.recording.max_trace_bytes.get()).unwrap_or(usize::MAX);
        let mut store = self.shared.store();
        *store = store.restarted(key, limit);
        drop(store);
        self.shared.pulse.reopen();
        drop(status);
        drop(control);
        if started {
            self.start(key)
        } else {
            self.info()
        }
    }

    fn set_pace(&self, key: SessionKey, pace: Pace) -> SessionResult<()> {
        self.supports(SessionOperation::SetPace, "set_pace")?;
        if let (Pace::Factor(_), false) = (pace, self.capabilities.pace_factors) {
            return unsupported("set_pace", "this backend paces at real time or not at all");
        }
        let control = lock(&self.control);
        let mut status = self.check(key)?;
        match status.state {
            SessionState::Created => {
                status.pace = pace;
                Ok(())
            }
            SessionState::Paused | SessionState::Running if self.capabilities.pace_while_running => {
                status.pace = pace;
                status.metrics.measure_anew();
                drop(status);
                self.send(&control, Command::SetPace(pace))
            }
            SessionState::Paused | SessionState::Running => {
                unsupported("set_pace", "this backend fixes its pace when it loads")
            }
            state => invalid_state(state, "the session no longer runs"),
        }
    }

    fn step(&self, key: SessionKey, unit: StepUnit, count: NonZeroU32) -> SessionResult<StopReport> {
        self.supports(SessionOperation::Step, "step")?;
        if !self.capabilities.steps(unit) {
            return unsupported("step", format!("{unit:?} is not a step unit of this backend"));
        }
        let control = lock(&self.control);
        let status = self.check(key)?;
        if status.state != SessionState::Paused {
            return invalid_state(status.state, "steps start from a paused session");
        }
        let serial = self.begin_run(status);
        self.send(&control, Command::Step { count })?;
        drop(control);
        let watch = &self.shared.watch;
        let status = self.wait(self.shared.status(), |s| s.run != Some(serial) || watch.overdue().is_some());
        if status.run == Some(serial) {
            if let Some(why) = watch.overdue() {
                return Err(SessionError::InvalidState { state: Some(status.state), detail: why });
            }
        }
        status
            .runs
            .iter()
            .rev()
            .find(|(s, _)| *s == serial)
            .map(|(_, report)| report.clone())
            .ok_or(SessionError::InvalidState { state: Some(status.state), detail: "step ended without a report".into() })
    }

    fn observation(&self, key: SessionKey) -> SessionResult<Arc<Observation>> {
        self.supports(SessionOperation::Observation, "observation")?;
        Ok(self.check(key)?.observation.clone())
    }

    fn metrics(&self, key: SessionKey, query: MetricsQuery) -> SessionResult<MetricsInterval> {
        self.supports(SessionOperation::Metrics, "metrics")?;
        let status = self.check(key)?;
        let now = (status.clock.committed.0, status.metrics.active_ns());
        let samples = &status.metrics.samples;
        let from = match query {
            MetricsQuery::Run => Some((0, 0)),
            MetricsQuery::Latest => status.metrics.latest_base(now),
            MetricsQuery::Trailing(span) => {
                let floor = now.0.saturating_sub(span.0);
                Some(samples.iter().find(|(v, _)| *v >= floor).copied().unwrap_or((0, 0)))
            }
        };
        let measured = from.is_some();
        let from = from.unwrap_or(now);
        let wall_ns = now.1.saturating_sub(from.1);
        let virtual_ns = now.0.saturating_sub(from.0);
        let store = self.shared.store();
        Ok(MetricsInterval {
            from: VirtualTime(from.0),
            to: VirtualTime(now.0),
            wall_ns,
            pace_wait_ns: status.metrics.pace_wait.as_nanos() as u64,
            real_time_ratio: (measured && wall_ns > 0).then(|| virtual_ns as f64 / wall_ns as f64),
            domains: Vec::new(),
            event_count: store.appended(),
            drops: store.losses(),
            channel_counts: Vec::new(),
            counters: status.metrics.counters.clone(),
        })
    }

    fn readouts(&self, key: SessionKey) -> SessionResult<Arc<Readouts>> {
        drop(self.check(key)?);
        Ok(self.readouts.clone())
    }

    fn events(&self, key: SessionKey, query: EventQuery) -> SessionResult<EventPage> {
        self.supports(SessionOperation::Events, "events")?;
        drop(self.check(key)?);
        self.shared.store().query(&query)
    }

    fn configure_trace(&self, key: SessionKey, on: bool) -> SessionResult<()> {
        self.supports(SessionOperation::ConfigureTrace, "configure_trace")?;
        let control = lock(&self.control);
        let mut status = self.check(key)?;
        match status.state {
            SessionState::Created => {
                status.trace = on;
                Ok(())
            }
            SessionState::Paused | SessionState::Running => {
                status.trace = on;
                drop(status);
                self.send(&control, Command::Trace(on))
            }
            state => invalid_state(state, "the session no longer runs"),
        }
    }

    fn inject(&self, key: SessionKey, request: Injection) -> SessionResult<InjectionTicket> {
        self.supports(SessionOperation::Inject, "inject")?;
        let target = request.input.target();
        if !self.capabilities.supports_input(&target) {
            return unsupported("inject", format!("{target:?} is not an input of this backend"));
        }
        if let Input::Fault(spec) = &request.input {
            if let Err(detail) = crate::physics::disturbances::Disturbance::from_spec(spec, false, &self.lanes, &self.floors) {
                return invalid(detail.to_string());
            }
        }
        if let Input::Button { id, .. } = &request.input {
            if !self.capabilities.buttons.contains(id) {
                return invalid(format!("no button named {id}"));
            }
        }
        if let Input::Command { id } = &request.input {
            if !self.capabilities.commands.iter().any(|command| command.id == id) {
                return invalid(format!("no command named {id}"));
            }
        }
        let mut control = lock(&self.control);
        let mut status = self.check(key)?;
        let at = match request.when {
            Landing::NextBoundary => None,
            Landing::At(time) => Some(time),
        };
        if let Some(time) = at {
            if time < status.clock.committed {
                return invalid("the requested landing is in the past");
            }
            if self.config.end.is_some_and(|end| time >= end) {
                return invalid("the requested landing is not before the end of the timeline");
            }
        }
        match (&self.capabilities.input_landing, at, status.state) {
            (LandingSupport::Any { .. }, _, _) => {}
            (LandingSupport::NextBoundary { .. }, None, SessionState::Paused | SessionState::Running) => {}
            // A board schedules faults itself, at any virtual time.
            (LandingSupport::NextBoundary { .. }, Some(_), _) if matches!(request.input, Input::Fault(_)) => {}
            (LandingSupport::NextBoundary { preloaded }, Some(time), SessionState::Created)
                if preloaded.contains(&time) => {}
            (LandingSupport::NextBoundary { preloaded }, _, _) => {
                return unsupported(
                    "inject",
                    format!(
                        "this backend lands inputs at its next boundary, or at {:?} ns if requested before start",
                        preloaded.iter().map(|t| t.0).collect::<Vec<_>>()
                    ),
                )
            }
            (LandingSupport::None, _, _) => return unsupported("inject", "no timed inputs"),
        }
        if !matches!(status.state, SessionState::Created | SessionState::Paused | SessionState::Running) {
            return invalid_state(status.state, "the session no longer runs");
        }
        let id = status.next_injection;
        status.next_injection += 1;
        status.injections.insert(id, InjectionStatus::Pending);
        let ticket = InjectionTicket { session: status.key, id: InjectionId(NonZeroU64::new(id).unwrap()) };
        let created = status.state == SessionState::Created;
        drop(status);
        if created {
            control.early.push((id, request));
        } else {
            self.send(&control, Command::Inject { id, injection: request })?;
        }
        Ok(ticket)
    }

    fn poll_injection(&self, ticket: InjectionTicket) -> SessionResult<InjectionStatus> {
        let status = self.check(ticket.session)?;
        status
            .injections
            .get(&ticket.id.0.get())
            .cloned()
            .ok_or(SessionError::InvalidArgument { detail: "unknown injection".into() })
    }

    fn cpu_state(&self, key: SessionKey, slot: &SlotId) -> SessionResult<CpuState> {
        let Inspected::Registers(values) = self.inspect(key, slot, SlotOperation::Registers, "cpu_state", Inspect::Registers)? else {
            return Err(SessionError::BackendFailure { backend: "emulated".into(), detail: "the board read no registers".into() });
        };
        let registers = values.into_iter().map(|(name, value)| Register { name, bits: 32, value }).collect();
        let at = self.check(key)?.clock.committed;
        Ok(CpuState { at, registers, halted: false, instructions: None, fault: None, exceptions: Vec::new(), clocks_hz: Vec::new() })
    }

    fn read_memory(&self, key: SessionKey, slot: &SlotId, range: MemoryRange) -> SessionResult<Vec<u8>> {
        if range.address.space != AddressSpace::Physical || range.address.value > u64::from(u32::MAX) || range.bytes.get() > 4096 {
            return invalid("read at most 4096 bytes of the 32-bit physical space");
        }
        let query = Inspect::Memory { from: range.address.value, bytes: range.bytes.get() as u32 };
        match self.inspect(key, slot, SlotOperation::ReadPhysicalMemory, "read_memory", query)? {
            Inspected::Memory(values) => Ok(values),
            Inspected::Registers(_) => Err(SessionError::BackendFailure { backend: "emulated".into(), detail: "the board read no memory".into() }),
        }
    }

}

#[cfg(test)]
mod tests {
    use super::*;

    const S: u64 = 1_000_000_000;

    /// A run that was on for `active` seconds of wall time and is on again,
    /// with its samples as (virtual, wall) seconds.
    fn resumed(active: u64, samples: &[(u64, u64)]) -> Metrics {
        let mut m = Metrics { active: Duration::from_secs(active), ..Metrics::default() };
        m.running(true);
        m.samples = samples.iter().map(|&(v, w)| (v * S, w * S)).collect();
        m
    }

    #[test]
    fn no_speed_is_measured_before_a_full_second_after_a_start_or_resume() {
        // The one sample since the start is not a second old: what it took to
        // start is not held against the run.
        let m = resumed(0, &[(1, 1)]);
        assert_eq!(m.latest_base((2 * S, S + S / 2)), None);
        assert_eq!(m.latest_base((3 * S, 2 * S)), Some((S, S)));
        // What was sampled before the pause is not measured from either.
        let m = resumed(10, &[(8, 8), (9, 9), (10, 11)]);
        assert_eq!(m.latest_base((11 * S, 11 * S + S / 2)), None);
        assert_eq!(m.latest_base((12 * S, 12 * S)), Some((10 * S, 11 * S)));
    }

    #[test]
    fn a_change_of_speed_begins_the_measure_anew() {
        let mut m = resumed(0, &[(1, 1), (2, 2)]);
        m.active = Duration::from_secs(3);
        m.measure_anew();
        // Published before the run went on.
        m.samples.push_back((2 * S, 7 * S / 2));
        assert_eq!(m.latest_base((4 * S, 9 * S / 2)), None);
        m.samples.push_back((5 * S, 4 * S));
        assert_eq!(m.latest_base((9 * S, 5 * S)), Some((5 * S, 4 * S)));
    }
}
