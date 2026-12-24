// SPDX-License-Identifier: Apache-2.0
//! The loop of a session: commands, pacing, inputs and faults at their times,
//! and what the robot tells published, on the session's own thread.

use super::handle::{stop_report, Command, Launch, OwnerExit, Plan, Shared};
use crate::{
    robot_classes::{self, Events, Robot, Setup},
    session::*,
    tick,
};
use std::{
    num::NonZeroU64,
    sync::{mpsc, Arc},
    thread::JoinHandle,
    time::{Duration, Instant},
};

/// Wall interval between clock and metrics publications while running.
const PUBLISH_EVERY: Duration = Duration::from_millis(50);

/// What makes the robot of a session, on the thread that drives it.
pub(crate) struct RobotPlan {
    pub setup: Box<dyn Fn() -> Setup + Send + Sync>,
    pub end: Option<VirtualTime>,
    /// The clock at time zero.
    pub initial: Clock,
}

impl Plan for RobotPlan {
    fn launch(
        &self,
        shared: Arc<Shared>,
        mailbox: mpsc::Receiver<Command>,
        launch: Launch,
    ) -> std::io::Result<JoinHandle<()>> {
        let mut setup = (self.setup)();
        setup.trace = launch.trace;
        setup.observer = launch.observer;
        let (end, initial, injections, pace) = (self.end, self.initial.clone(), launch.injections, launch.pace);
        std::thread::Builder::new().name("sweepersim-robot".into()).spawn(move || {
            let _exit = OwnerExit { shared: &shared, backend: "native" };
            match robot_classes::open(setup) {
                Ok(robot) => Owner::new(&shared, mailbox, robot, pace, end).run(injections),
                Err(error) => shared.fail("native", error, initial),
            }
        })
    }
}

fn time_of(ticks: u64) -> VirtualTime {
    VirtualTime(tick::ns(ticks))
}

fn ticks_of(time: VirtualTime) -> u64 {
    tick::at_ns(time.0)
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
        let due = self.base_wall + Duration::from_secs_f64((ticks - self.base) as f64 / tick::PER_SECOND as f64 / speed);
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
    mailbox: mpsc::Receiver<Command>,
    robot: Box<dyn Robot>,
    pending: Vec<Pending>,
    pacer: Pacer,
    /// Run target and whether it is the end of the timeline.
    target: Option<(u64, bool)>,
    end: Option<u64>,
    running: bool,
    last_publish: Instant,
}

impl<'a> Owner<'a> {
    fn new(shared: &'a Shared, mailbox: mpsc::Receiver<Command>, robot: Box<dyn Robot>, pace: Pace, end: Option<VirtualTime>) -> Self {
        let mut owner = Self {
            shared,
            mailbox,
            robot,
            pending: Vec::new(),
            pacer: Pacer { pace, base_wall: Instant::now(), base: 0 },
            target: None,
            end: None,
            running: false,
            last_publish: Instant::now(),
        };
        owner.end = end.map(|end| owner.on_step(end));
        owner
    }

    /// The first of the robot's steps at or after `time`.
    fn on_step(&self, time: VirtualTime) -> u64 {
        ticks_of(time).next_multiple_of(self.robot.step())
    }

    fn at_end(&self) -> bool {
        self.end.is_some_and(|end| self.robot.now() >= end)
    }

    fn emit(&self, events: Events) {
        for (at, event) in events {
            self.shared.emit(at, StampTiming::Exact, None, event);
        }
    }

    /// The board's values that changed, stamped with the committed time.
    fn publish_signals(&mut self) {
        let at = time_of(self.robot.now());
        for (name, value) in self.robot.changed_signals() {
            self.shared.emit(at, StampTiming::Exact, None, Event::Signal { id: SignalId(name), value });
        }
    }

    fn publish(&mut self) {
        self.shared.set_clock(self.robot.clock());
        self.shared.set_counters(self.robot.counters());
        self.shared.publish(self.robot.observation());
        self.last_publish = Instant::now();
    }

    /// Clock and counters for observers, at most every PUBLISH_EVERY.
    fn publish_clock(&mut self) {
        if self.last_publish.elapsed() >= PUBLISH_EVERY {
            self.shared.set_clock(self.robot.clock());
            self.shared.set_counters(self.robot.counters());
            self.last_publish = Instant::now();
        }
    }

    fn close(&mut self) {
        let mut events = Events::new();
        self.robot.close(&mut events);
        self.emit(events);
    }

    fn land(&mut self, state: SessionState, reason: StopReason, steps: u32) {
        self.running = false;
        self.target = None;
        if state == SessionState::Stopped {
            self.close();
        }
        // A pause on request adds no event, so that the run publishes what an
        // unbroken one does; where the caller chose to stop, the board's
        // values are those of that instant.
        if !matches!(reason, StopReason::Paused(_)) {
            self.publish_signals();
        }
        self.publish();
        let mut report = stop_report(reason, self.robot.clock());
        report.completed_steps = steps;
        self.shared.land(state, report, StampTiming::Exact);
    }

    fn admit(&mut self, id: u64, injection: Injection) {
        let now = self.robot.now();
        let at = match injection.when {
            Landing::NextBoundary => now,
            Landing::At(time) => self.on_step(time),
        };
        if at < now || self.end.is_some_and(|end| at >= end) {
            let error = SessionError::InvalidArgument { detail: "landing outside the timeline".into() };
            self.shared.injection(id, InjectionStatus::Rejected(error));
            return;
        }
        self.schedule(at, Some(id), injection.input);
    }

    fn schedule(&mut self, at: u64, id: Option<u64>, input: Input) {
        let index = self.pending.partition_point(|p| p.at <= at);
        self.pending.insert(index, Pending { at, id, input });
    }

    fn applied(&self, id: u64, at: VirtualTime, effects: Vec<Stamp>) {
        self.shared.emit(at, StampTiming::Exact, None, Event::InjectionApplied(InjectionId(NonZeroU64::new(id).unwrap())));
        self.shared.injection(id, InjectionStatus::Applied { at: Stamp { time: at, order: 0 }, effects });
    }

    /// Apply inputs due before the next step.
    fn apply_due(&mut self) -> Result<(), String> {
        let now = self.robot.now();
        while self.pending.first().is_some_and(|p| p.at <= now) {
            let Pending { id, input, .. } = self.pending.remove(0);
            if let Input::Fault(spec) = input {
                self.fault(now, id, spec);
                continue;
            }
            let (Input::Button { id: button, hold }, Some(id)) = (input, id) else {
                let error = SessionError::Unsupported { operation: "inject", detail: "only buttons and faults".into() };
                if let Some(id) = id {
                    self.shared.injection(id, InjectionStatus::Rejected(error));
                }
                continue;
            };
            let release = self.robot.press(&button, ticks_of(VirtualTime(hold.0)))?;
            self.applied(id, time_of(now), vec![Stamp { time: time_of(release), order: 0 }]);
        }
        Ok(())
    }

    /// Apply a fault or world change before the step at `now`; `id` is absent
    /// when its duration has run out.
    fn fault(&mut self, now: u64, id: Option<u64>, spec: FaultSpec) {
        let ending = id.is_none();
        let at = time_of(now);
        if let Err(detail) = self.robot.fault(&spec, ending) {
            if let Some(id) = id {
                let error = SessionError::Unsupported { operation: "inject", detail };
                self.shared.injection(id, InjectionStatus::Rejected(error));
            }
            return;
        }
        self.shared.emit(at, StampTiming::Exact, None, Event::Log(crate::physics::disturbances::record(&spec, ending)));
        let Some(id) = id else { return };
        let mut effects = Vec::new();
        if let Some(duration) = spec.duration {
            let end = now + ticks_of(VirtualTime(duration.0)).next_multiple_of(self.robot.step()).max(self.robot.step());
            effects.push(Stamp { time: time_of(end), order: 0 });
            self.schedule(end, None, Input::Fault(spec));
        }
        self.applied(id, at, effects);
    }

    fn advance(&mut self) -> Result<(), String> {
        self.apply_due()?;
        let mut events = Events::new();
        self.robot.advance(&mut events)?;
        self.emit(events);
        if self.robot.observable() {
            // Observations at sample boundaries, clock and counters at most
            // every PUBLISH_EVERY of wall time.
            self.publish_signals();
            self.shared.publish(self.robot.observation());
        }
        Ok(())
    }

    fn handle(&mut self, command: Command) -> bool {
        match command {
            Command::Run { deadline } => {
                let deadline = deadline.map(|d| self.on_step(d));
                self.target = match (deadline, self.end) {
                    (Some(d), Some(e)) if d >= e => Some((e, true)),
                    (Some(d), _) => Some((d, false)),
                    (None, Some(e)) => Some((e, true)),
                    (None, None) => None,
                };
                self.running = true;
                self.pacer.rebase(self.robot.now());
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
                    while let Ok(command) = self.mailbox.try_recv() {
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
                    if let Err(error) = self.advance() {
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
            Command::Inject { id, injection } => self.admit(id, injection),
            Command::SetPace(pace) => {
                self.pacer.pace = pace;
                self.pacer.rebase(self.robot.now());
            }
            Command::Trace(on) => self.robot.trace(on),
            Command::Inspect { query, reply } => {
                let _ = reply.send(self.robot.inspect(query));
            }
        }
        true
    }

    fn fail(&mut self, error: String) {
        self.running = false;
        self.close();
        self.shared.set_counters(self.robot.counters());
        self.shared.fail("native", error, self.robot.clock());
    }

    /// Drive the robot until the session stops or nobody can observe it.
    fn run(mut self, injections: Vec<(u64, Injection)>) {
        for (id, injection) in injections {
            self.admit(id, injection);
        }
        self.publish_signals();
        self.publish();
        self.shared.loaded(self.robot.clock());
        loop {
            if !self.running {
                match self.mailbox.recv() {
                    Ok(command) => {
                        if !self.handle(command) {
                            return;
                        }
                    }
                    // Every handle is gone: nobody can observe the session.
                    Err(_) => return,
                }
                continue;
            }
            loop {
                match self.mailbox.try_recv() {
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
            if let Some((target, end)) = self.target {
                if self.robot.now() >= target {
                    if end {
                        self.land(SessionState::Stopped, StopReason::End, 0);
                        return;
                    }
                    self.land(SessionState::Paused, StopReason::Deadline, 0);
                    continue;
                }
            }
            if let Err(error) = self.advance() {
                return self.fail(error);
            }
            let slept = self.pacer.wait(self.robot.now());
            if !slept.is_zero() {
                self.shared.add_pace_wait(slept);
            }
            self.publish_clock();
        }
    }
}
