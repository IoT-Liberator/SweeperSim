// SPDX-License-Identifier: Apache-2.0
//! The loop of a session: commands, pacing, inputs and faults at their times,
//! and what the robot tells published, on the session's own thread.

use super::handle::{Command, Launch};
use super::shared::{stop_report, OwnerExit, Shared};
use crate::library_runner::stuck_library;
use crate::observe::readouts::Readouts;
use crate::{
    physics::disturbances::Disturbance,
    robot_classes::{Class, Happening, InputError, RunningRobot, Setup},
    session::*,
    tick,
};
use std::{
    collections::BTreeMap,
    num::NonZeroU64,
    sync::{mpsc, Arc},
    thread::JoinHandle,
    time::{Duration, Instant},
};
use sweepersim_error::Error;
use sweepersim_worker_link::speed::full_speed;

/// Wall interval between clock and metrics publications while running.
const PUBLISH_EVERY: Duration = Duration::from_millis(50);

/// Where a loop's commands come from.
pub(crate) trait Commands {
    /// The next one, if one is there; `now` is where the robot stands.
    fn try_next(&mut self, now: VirtualTime) -> Result<Command, mpsc::TryRecvError>;
    /// Wait for one; `None`: nobody is left to send any.
    fn wait(&mut self, now: VirtualTime) -> Option<Command>;
}

/// A session's own commands: its handle validates them before it sends them.
impl Commands for mpsc::Receiver<Command> {
    fn try_next(&mut self, _now: VirtualTime) -> Result<Command, mpsc::TryRecvError> {
        self.try_recv()
    }

    fn wait(&mut self, _now: VirtualTime) -> Option<Command> {
        self.recv().ok()
    }
}

/// How a robot is run, beside what it is made of.
#[derive(Clone, Copy)]
pub(crate) struct Manner {
    /// Failures are reported under this name.
    pub backend: &'static str,
    /// The robot holds its own time to the wall clock.
    pub self_paced: bool,
    /// An input given while the run stands still is applied at once, not with
    /// the next step.
    pub live_inputs: bool,
}

/// What makes the robot of a session, on the thread that drives it.
pub(crate) struct RobotPlan {
    pub setup: Box<dyn Fn(Arc<Readouts>) -> Setup + Send + Sync>,
    pub class: &'static Class,
    pub manner: Manner,
    pub end: Option<VirtualTime>,
    /// The clock at time zero.
    pub initial: Clock,
    /// The press the robot makes at a time of its own, when asked before the start.
    pub scheduled: Option<Scheduled>,
}

/// A press a robot schedules itself: it takes one, of one button, at one time.
#[derive(Clone)]
pub(crate) struct Scheduled {
    pub at: VirtualTime,
    pub button: &'static str,
    /// Why any other button asked for at that time, or a second press, is not
    /// taken.
    pub refusal: String,
}

impl RobotPlan {
    pub(super) fn launch(
        &self,
        shared: Arc<Shared>,
        mut mailbox: mpsc::Receiver<Command>,
        launch: Launch,
    ) -> std::io::Result<JoinHandle<()>> {
        let mut setup = (self.setup)(launch.readouts);
        setup.trace = launch.trace;
        setup.telemetry = launch.telemetry;
        setup.pace = launch.pace;
        setup.end = self.end.map(|end| tick::from_ns(end.0));
        let mut injections = Vec::new();
        for (id, injection) in launch.injections {
            match (&injection.input, injection.when, &self.scheduled) {
                (Input::Button { id: button, .. }, Landing::At(at), Some(scheduled))
                    if at == scheduled.at =>
                {
                    if button == scheduled.button && setup.scheduled.is_empty() {
                        setup.scheduled.push((id, injection));
                    } else {
                        let detail = scheduled.refusal.clone();
                        let error = SessionError::Unsupported {
                            operation: "inject",
                            detail,
                        };
                        shared.injection(id, InjectionStatus::Rejected(error));
                    }
                }
                _ => injections.push((id, injection)),
            }
        }
        let (class, manner, end, initial) =
            (self.class, self.manner, self.end, self.initial.clone());
        let readouts = setup.readouts.clone();
        if readouts.posted.is_kept() {
            readouts.posted.follow(&setup.scene, setup.robot().radius);
        }
        let pace = if manner.self_paced {
            Pace::Maximum
        } else {
            launch.pace
        };
        shared.watch.begin();
        watch_calls(shared.clone())?;
        let builder = std::thread::Builder::new().name("sweepersim-robot".into());
        stuck_library::spawn_beside_load(builder, move || {
            let _exit = OwnerExit {
                shared: &shared,
                backend: manner.backend,
            };
            crate::waits::follow(Some(shared.watch.clone()));
            match (class.open)(setup) {
                Ok(robot) => Owner::new(&shared, &mut mailbox, robot, readouts, manner, pace, end)
                    .run(injections),
                Err(error) => shared.fail(manner.backend, error.to_string(), initial),
            }
        })
    }
}

/// How often the calls of a run are looked at.
const LOOK_EVERY: Duration = Duration::from_millis(100);

/// Tell what does not answer, on a thread beside the run, until it is over.
fn watch_calls(shared: Arc<Shared>) -> std::io::Result<()> {
    let builder = std::thread::Builder::new().name("sweepersim-watch".into());
    stuck_library::spawn_beside_load(builder, move || loop {
        std::thread::sleep(LOOK_EVERY);
        let status = shared.status();
        if status.finished || status.destroyed {
            break;
        }
        drop(status);
        for sentence in shared.watch.look(Instant::now()) {
            shared.say_of_host(sentence);
        }
    })
    .map(drop)
}

fn time_of(ticks: u64) -> VirtualTime {
    VirtualTime(tick::ns(ticks))
}

/// The first tick at or after `time`.
fn ticks_of(time: VirtualTime) -> u64 {
    tick::from_ns(time.0)
}

/// The first step of `step` ticks at or after `time`.
pub(super) fn on_step(time: VirtualTime, step: u64) -> u64 {
    ticks_of(time).next_multiple_of(step)
}

/// Wall-clock pacing. Changes nothing the robot sees.
struct Pacer {
    pace: Pace,
    base_wall: Instant,
    base: u64,
}

impl Pacer {
    fn rebase(&mut self, ticks: u64) {
        self.base_wall = Instant::now();
        self.base = ticks;
    }

    /// Sleep until `ticks` of virtual time are due; returns the time slept.
    fn wait(&self, ticks: u64) -> Duration {
        let speed = match self.pace {
            Pace::Maximum => return Duration::ZERO,
            Pace::RealTime => 1.0,
            Pace::Factor(thousandths) => thousandths.get() as f64 / 1000.0,
        };
        let due = self.base_wall
            + Duration::from_secs_f64((ticks - self.base) as f64 / tick::PER_SECOND as f64 / speed);
        let now = Instant::now();
        if due > now {
            std::thread::sleep(due - now);
            due - now
        } else {
            Duration::ZERO
        }
    }
}

struct Pending {
    at: u64,
    /// None: the end of a fault that had a duration.
    id: Option<u64>,
    input: Input,
}

struct Owner<'a> {
    shared: &'a Shared,
    commands: &'a mut dyn Commands,
    manner: Manner,
    robot: Box<dyn RunningRobot>,
    /// Where an app's sums of the true poses are kept.
    readouts: Arc<Readouts>,
    /// Where the robot stands.
    now: u64,
    /// The signals as last told.
    told: BTreeMap<String, f64>,
    pending: Vec<Pending>,
    pacer: Pacer,
    /// Run target and whether it is the end of the timeline.
    target: Option<(u64, bool)>,
    /// What the run waits for, and how many of them there had been.
    awaited: Option<(Milestone, u64)>,
    end: Option<u64>,
    running: bool,
    last_publish: Instant,
}

impl<'a> Owner<'a> {
    fn new(
        shared: &'a Shared,
        commands: &'a mut dyn Commands,
        robot: Box<dyn RunningRobot>,
        readouts: Arc<Readouts>,
        manner: Manner,
        pace: Pace,
        end: Option<VirtualTime>,
    ) -> Self {
        let mut owner = Self {
            shared,
            commands,
            manner,
            robot,
            readouts,
            now: 0,
            told: BTreeMap::new(),
            pending: Vec::new(),
            pacer: Pacer {
                pace,
                base_wall: Instant::now(),
                base: 0,
            },
            target: None,
            awaited: None,
            end: None,
            running: false,
            last_publish: Instant::now(),
        };
        owner.end = end.map(|end| on_step(end, owner.robot.step()));
        owner
    }

    fn at_end(&self) -> bool {
        self.end.is_some_and(|end| self.now >= end)
    }

    fn emit(&self, happened: Vec<Happening>) {
        for happening in happened {
            let Happening { time, event, .. } = &happening;
            // An input the robot applied by itself answers as one the loop did.
            if let &Event::InjectionApplied(InjectionId(id)) = event {
                let at = Stamp {
                    time: *time,
                    order: 0,
                };
                self.shared.injection(
                    id.get(),
                    InjectionStatus::Applied {
                        at,
                        effects: Vec::new(),
                    },
                );
            }
            if let Event::Truth(truth) = event {
                let [x, y, _] = truth.pose.position_m;
                self.readouts
                    .posted
                    .drove(truth.at.0, [x, y, truth.pose.rpy_rad[2]]);
            }
            self.shared.emit_told(happening);
        }
    }

    /// The signals that changed, stamped with the committed time.
    fn publish_signals(&mut self, signals: Vec<(String, f64)>) {
        let at = time_of(self.now);
        for (name, value) in signals {
            if self.told.insert(name.clone(), value) != Some(value) {
                self.shared.emit(
                    at,
                    StampTiming::Exact,
                    None,
                    Event::Signal {
                        id: SignalId(name),
                        value,
                    },
                );
            }
        }
    }

    /// Publish how the robot stands; with `signals`, what changed of them too.
    fn publish(&mut self, signals: bool) -> Clock {
        let seen = self.robot.observe();
        if signals {
            self.publish_signals(seen.signals);
        }
        let clock = seen.observation.clock.clone();
        self.shared.set_clock(clock.clone());
        self.shared.set_counters(seen.counters);
        self.shared.publish(seen.observation);
        self.last_publish = Instant::now();
        clock
    }

    /// Clock and counters for observers, at most every PUBLISH_EVERY.
    fn publish_clock(&mut self) {
        if self.last_publish.elapsed() >= PUBLISH_EVERY {
            let seen = self.robot.observe();
            self.shared.set_clock(seen.observation.clock);
            self.shared.set_counters(seen.counters);
            self.last_publish = Instant::now();
        }
    }

    /// An error: what the robot could not close.
    fn close(&mut self) -> Result<(), Error> {
        let mut happened = Vec::new();
        let closed = self.robot.finish(&mut happened);
        self.emit(happened);
        closed
    }

    fn settle(&mut self) {
        let mut happened = Vec::new();
        self.robot.settle(&mut happened);
        self.emit(happened);
    }

    fn land(&mut self, state: SessionState, reason: StopReason, steps: u32) {
        self.running = false;
        self.target = None;
        self.awaited = None;
        if state == SessionState::Stopped {
            if let Err(error) = self.close() {
                return self.fail(error);
            }
        } else {
            self.settle();
        }
        // A pause on request adds no event, so that the run publishes what an
        // unbroken one does; where the caller chose to stop, the board's
        // values are those of that instant.
        let clock = self.publish(!matches!(reason, StopReason::Paused(_)));
        let mut report = stop_report(reason, clock);
        report.completed_steps = steps;
        self.shared.land(state, report, StampTiming::Exact);
    }

    fn admit(&mut self, id: u64, injection: Injection) {
        let now = self.now;
        let at = match injection.when {
            Landing::NextBoundary => now,
            Landing::At(time) => on_step(time, self.robot.step()),
        };
        if at < now || self.end.is_some_and(|end| at >= end) {
            let error = SessionError::InvalidArgument {
                detail: "landing outside the timeline".into(),
            };
            self.shared.injection(id, InjectionStatus::Rejected(error));
            return;
        }
        self.schedule(at, Some(id), injection.input);
    }

    fn schedule(&mut self, at: u64, id: Option<u64>, input: Input) {
        let index = self.pending.partition_point(|p| p.at <= at);
        self.pending.insert(index, Pending { at, id, input });
    }

    /// Apply inputs, and end faults, that are due before the next step.
    fn apply_due(&mut self) -> Result<(), Error> {
        while self.pending.first().is_some_and(|p| p.at <= self.now) {
            let Pending { id, input, .. } = self.pending.remove(0);
            self.apply(id, input)?;
        }
        Ok(())
    }

    /// Apply `input` now; without an `id`, end it: its duration has run out.
    /// An error: the robot failed while it took it.
    fn apply(&mut self, id: Option<u64>, input: Input) -> Result<(), Error> {
        let ending = id.is_none();
        let at = time_of(self.now);
        let mut happened = Vec::new();
        let applied = self.robot.input(&input, ending, &mut happened);
        self.emit(happened);
        let lasts = match applied {
            Ok(lasts) => lasts,
            Err(InputError::Refused(error)) => {
                if let Some(id) = id {
                    self.shared.injection(id, InjectionStatus::Rejected(error));
                }
                return Ok(());
            }
            Err(InputError::Failed(error)) => return Err(error),
        };
        let fault = match &input {
            Input::Fault(spec) => {
                if let Ok(Disturbance::Place([x, y, _])) =
                    Disturbance::from_spec(spec, ending, &[], &[])
                {
                    let events = self
                        .shared
                        .store
                        .lock()
                        .unwrap_or_else(|e| e.into_inner())
                        .appended();
                    self.readouts.posted.placed(x, y, events);
                }
                self.shared.emit(
                    at,
                    StampTiming::Exact,
                    None,
                    Event::Log(crate::physics::disturbances::record(spec, ending)),
                );
                true
            }
            _ => false,
        };
        let Some(id) = id else { return Ok(()) };
        let effects = lasts
            .map(|end| Stamp {
                time: time_of(end),
                order: 0,
            })
            .into_iter()
            .collect();
        if let (true, Some(end)) = (fault, lasts) {
            self.schedule(end, None, input);
        }
        self.shared.emit(
            at,
            StampTiming::Exact,
            None,
            Event::InjectionApplied(InjectionId(NonZeroU64::new(id).unwrap())),
        );
        self.shared.injection(
            id,
            InjectionStatus::Applied {
                at: Stamp { time: at, order: 0 },
                effects,
            },
        );
        Ok(())
    }

    /// The farthest the robot may go on its own: the run's target, its end or
    /// the next input.
    fn until(&self, steps: u64) -> u64 {
        let asked = self
            .now
            .saturating_add(steps.saturating_mul(self.robot.step()));
        let target = self.target.map(|(target, _)| target);
        let next = self.pending.first().map(|p| p.at);
        [target, self.end, next]
            .into_iter()
            .flatten()
            .fold(asked, u64::min)
    }

    fn advance(&mut self, steps: u64) -> Result<(), Error> {
        self.apply_due()?;
        let mut happened = Vec::new();
        let advanced = self.robot.advance(self.until(steps), &mut happened);
        // What happened is told also when the step failed: it may say why.
        self.emit(happened);
        let advanced = advanced?;
        self.now = advanced.now;
        if let Some((id, detail)) = advanced.refused {
            let error = SessionError::BackendFailure {
                backend: self.manner.backend.into(),
                detail,
            };
            self.shared.injection(id, InjectionStatus::Rejected(error));
        }
        if advanced.show {
            // Observations at sample boundaries, clock and counters at most
            // every PUBLISH_EVERY of wall time.
            let seen = self.robot.observe();
            self.publish_signals(seen.signals);
            self.shared.publish(seen.observation);
        }
        self.shared.pulse.beat();
        Ok(())
    }

    fn handle(&mut self, command: Command) -> bool {
        let goes_on = self.obey(command);
        self.shared.pulse.beat();
        goes_on
    }

    fn obey(&mut self, command: Command) -> bool {
        match command {
            Command::Run(RunUntil { deadline, reaching }) => {
                self.awaited = reaching.map(|milestone| (milestone, self.robot.seek(milestone)));
                let deadline = deadline.map(|d| on_step(d, self.robot.step()));
                self.target = match (deadline, self.end) {
                    (Some(d), Some(e)) if d >= e => Some((e, true)),
                    (Some(d), _) => Some((d, false)),
                    (None, Some(e)) => Some((e, true)),
                    (None, None) => None,
                };
                self.running = true;
                self.pacer.rebase(self.now);
            }
            Command::Pause(cause) => {
                if self.running {
                    self.land(SessionState::Paused, StopReason::Paused(cause), 0);
                }
            }
            Command::Stop => {
                self.land(SessionState::Stopped, StopReason::Stopped, 0);
                return false;
            }
            Command::Step { count } => {
                let mut done = 0;
                for _ in 0..count.get() {
                    // Inputs, and a pause or stop, reach a long step between ticks.
                    while let Ok(command) = self.commands.try_next(time_of(self.now)) {
                        match command {
                            Command::Pause(cause) => {
                                self.land(SessionState::Paused, StopReason::Paused(cause), done);
                                return true;
                            }
                            Command::Stop => {
                                self.land(SessionState::Stopped, StopReason::Stopped, done);
                                return false;
                            }
                            other => {
                                if !self.handle(other) {
                                    return false;
                                }
                            }
                        }
                    }
                    if self.at_end() {
                        self.land(SessionState::Stopped, StopReason::End, done);
                        return true;
                    }
                    if let Err(error) = self.advance(u64::from(count.get() - done)) {
                        self.fail(error);
                        return false;
                    }
                    done += 1;
                    self.publish_clock();
                }
                if self.at_end() {
                    self.land(SessionState::Stopped, StopReason::End, done);
                } else {
                    self.land(SessionState::Paused, StopReason::StepCompleted, done);
                }
            }
            Command::Inject { id, injection } => {
                self.admit(id, injection);
                if self.manner.live_inputs && !self.running {
                    if let Err(error) = self.apply_due() {
                        self.fail(error);
                        return false;
                    }
                    // Where the robot now stands is read without a step.
                    self.publish(false);
                }
            }
            Command::SetPace(pace) => {
                self.pacer.pace = pace;
                self.pacer.rebase(self.now);
            }
            Command::Trace(on) => {
                if !on {
                    self.settle();
                }
                self.robot.trace(on);
                self.shared.emit(
                    time_of(self.now),
                    StampTiming::Exact,
                    None,
                    Event::Tracing(on),
                );
            }
            Command::Inspect { slot, query, reply } => {
                let _ = reply.send(self.robot.inspect(&slot, query));
            }
        }
        true
    }

    fn fail(&mut self, error: Error) {
        self.running = false;
        // The first failure is the one to report.
        let _ = self.close();
        let seen = self.robot.observe();
        self.shared.set_counters(seen.counters);
        self.shared.fail(
            self.manner.backend,
            error.to_string(),
            seen.observation.clock,
        );
    }

    /// Drive the robot until the session stops or nobody can observe it.
    fn run(mut self, injections: Vec<(u64, Injection)>) {
        for (id, injection) in injections {
            self.admit(id, injection);
        }
        self.settle();
        let clock = self.publish(true);
        self.shared.loaded(clock);
        loop {
            // The thread that turns a run asks as its other threads do, and a
            // paused one asks for nothing.
            full_speed(self.running);
            if !self.running {
                match self.commands.wait(time_of(self.now)) {
                    Some(command) => {
                        if !self.handle(command) {
                            return;
                        }
                    }
                    // Every handle is gone: nobody can observe the session.
                    None => return,
                }
                continue;
            }
            loop {
                match self.commands.try_next(time_of(self.now)) {
                    Ok(command) => {
                        if !self.handle(command) {
                            return;
                        }
                    }
                    Err(mpsc::TryRecvError::Empty) => break,
                    Err(mpsc::TryRecvError::Disconnected) => return,
                }
            }
            if !self.running {
                continue;
            }
            if self
                .awaited
                .is_some_and(|(milestone, before)| self.robot.count(milestone) > before)
            {
                self.land(SessionState::Paused, StopReason::Reached, 0);
                continue;
            }
            if let Some((target, end)) = self.target {
                if self.now >= target {
                    if end {
                        self.land(SessionState::Stopped, StopReason::End, 0);
                        return;
                    }
                    self.land(SessionState::Paused, StopReason::Deadline, 0);
                    continue;
                }
            }
            if let Err(error) = self.advance(u64::MAX) {
                return self.fail(error);
            }
            if self.robot.halted() {
                self.land(SessionState::Paused, StopReason::Halted, 0);
                continue;
            }
            let slept = self.pacer.wait(self.now);
            if !slept.is_zero() {
                self.shared.add_pace_wait(slept);
            }
            self.publish_clock();
        }
    }
}
