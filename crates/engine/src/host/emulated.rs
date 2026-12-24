// SPDX-License-Identifier: Apache-2.0
//! Emulated backend: the board's loop, `allwinner_r16::run_publishing`, on the session's owner
//! thread, driven through the board's commands and read through its reports.
//!
//! `start` queues `pause` before the board's first control poll, so the
//! board loads and holds at time zero, which is what the contract's Paused
//! state after `start` means. Runs resume it, `pause` and `stop` send its
//! own commands, and its acknowledgements complete the operations. The
//! board's horizon and the scheduled Start/Clean press are fixed when it
//! loads, so deadlines other than the configured end and timed inputs other
//! than that press are reported unsupported rather than approximated.

use crate::{allwinner_r16::AP_CLOCK, slam::AP_HZ, tick};
use super::handle::{stop_report, Command, Launch, OwnerExit, Plan, Shared};
use super::board_reports::{Ack, Reader};
use crate::robot_classes::Happening;
use crate::allwinner_r16::{self, Command as Board, Report};
use crate::session::*;
use std::{
    cell::RefCell,
    collections::VecDeque,
    io::{self, Write},
    num::NonZeroU64,
    path::PathBuf,
    sync::{mpsc, Arc},
    thread::JoinHandle,
};

/// The board presses Start/Clean itself at the first slice at or after this
/// time when asked to before it loads (its `auto_clean` mode).
pub(crate) const SCHEDULED_PRESS: VirtualTime = VirtualTime(120_000_000_000);

pub(crate) struct EmulatedPlan {
    pub robot: Arc<crate::robot::Robot>,
    pub registers: crate::library_runner::register_library::Selection,
    pub boot: allwinner_r16::BootSource,
    pub kernel: Option<PathBuf>,
    pub firmware: PathBuf,
    pub scene: String,
    pub unicorn: PathBuf,
    pub shim: PathBuf,
    /// The `sweepersim-unicorn-worker` executable, found when the session was created.
    pub worker: PathBuf,
    pub end: Option<VirtualTime>,
    pub parallel: bool,
    pub scene_state: Arc<SceneState>,
    pub start: Pose,
    /// Guest code per slice (`CreateOptions::ap_speed`; default N = 4).
    pub ap_speed: crate::allwinner_r16::ApSpeed,
    /// `CreateOptions::map_saving`.
    pub map_saving: bool,
    pub magnetic_field_ut: Option<crate::scene::grid_boxes::MagneticField>,
    pub battery_soc: Option<f64>,
    pub board_access: bool,
}

impl Plan for EmulatedPlan {
    fn launch(
        &self,
        shared: Arc<Shared>,
        mailbox: mpsc::Receiver<Command>,
        launch: Launch,
    ) -> io::Result<JoinHandle<()>> {
        let plan = EmulatedPlan {
            robot: self.robot.clone(),
            registers: self.registers.clone(),
            boot: self.boot.clone(),
            kernel: self.kernel.clone(),
            firmware: self.firmware.clone(),
            scene: self.scene.clone(),
            unicorn: self.unicorn.clone(),
            shim: self.shim.clone(),
            worker: self.worker.clone(),
            end: self.end,
            parallel: self.parallel,
            scene_state: self.scene_state.clone(),
            start: self.start,
            ap_speed: self.ap_speed,
            map_saving: self.map_saving,
            magnetic_field_ut: self.magnetic_field_ut,
            battery_soc: self.battery_soc,
            board_access: self.board_access,
        };
        std::thread::Builder::new().name("sweepersim-emulated".into()).spawn(move || {
            let _exit = OwnerExit { shared: &shared, backend: "emulated" };
            owner(&shared, mailbox, plan, launch);
        })
    }
}

/// A session's fault as the board takes it: aimed at a part of the robot, with
/// its switch and its figures.
fn board_fault(id: u64, at: Option<VirtualTime>, spec: &FaultSpec) -> Board {
    let part = match &spec.target {
        FaultTarget::ModelPart(part) => part.clone(),
        _ => "-".into(),
    };
    let off = spec.parameters.iter().any(|(n, v)| n == "active" && *v == FaultValue::Boolean(false));
    let numbers = spec.parameters.iter().filter(|(_, v)| matches!(v, FaultValue::Number(_)));
    let spec = FaultSpec {
        kind: spec.kind.clone(),
        target: FaultTarget::ModelPart(part),
        parameters: std::iter::once(("active".to_string(), FaultValue::Boolean(!off))).chain(numbers.cloned()).collect(),
        duration: spec.duration,
    };
    Board::Fault { id, at_ns: at.map(|t| t.0), spec }
}

pub(super) struct Adapter<'a> {
    shared: &'a Shared,
    mailbox: mpsc::Receiver<Command>,
    reader: Reader,
    /// The board's processors: the Linux one, then the MCU.
    slots: [String; 2],
    observer: Option<Box<dyn Write + Send>>,
    queue: VecDeque<Board>,
    keys: VecDeque<u64>,
    pauses: VecDeque<PauseCause>,
    loaded: bool,
    quit: bool,
    scheduled: Option<u64>,
    end: Option<VirtualTime>,
    /// The run in progress has a deadline short of the end.
    deadline: bool,
    inspections: VecDeque<mpsc::Sender<Result<crate::processor::Inspected, String>>>,
    truth: GroundTruth,
    led: Option<f64>,
    estimate: Option<FirmwareEstimate>,
    scene: Arc<SceneState>,
    totals: Vec<(String, u64)>,
    progress: Vec<(String, u64)>,
}

impl<'a> Adapter<'a> {
    /// The board's side of one session, holding at time zero once loaded.
    pub(super) fn new(shared: &'a Shared, mailbox: mpsc::Receiver<Command>, plan: Planned) -> Self {
        let zero = Clock {
            committed: VirtualTime(0),
            frontier: Frontier::Coherent,
            slots: Default::default(),
            physics: DomainClock { at: VirtualTime(0), ticks: 0, ticks_per_second: NonZeroU64::new(400).unwrap() },
        };
        Self {
            shared,
            mailbox,
            reader: Reader::new(plan.map_dir, plan.slots.clone()),
            slots: plan.slots,
            observer: plan.observer,
            queue: std::iter::once(Board::Pause).chain(plan.faults).collect(),
            keys: VecDeque::new(),
            pauses: VecDeque::new(),
            loaded: false,
            quit: false,
            scheduled: plan.scheduled,
            end: plan.end,
            deadline: false,
            inspections: VecDeque::new(),
            truth: super::handle::initial_observation(zero, plan.scene.clone(), plan.start).truth,
            led: None,
            estimate: None,
            scene: plan.scene,
            totals: Vec::new(),
            progress: Vec::new(),
        }
    }

    fn clock(&self, committed: VirtualTime) -> Clock {
        self.clock_at(committed, self.reader.mcu_ticks())
    }

    fn terminal_clock(&self, committed: VirtualTime) -> Clock {
        self.clock_at(committed, self.reader.terminal_mcu_ticks())
    }

    fn clock_at(&self, committed: VirtualTime, mcu_ticks: u64) -> Clock {
        let domain = |ticks: u64, rate: u64| DomainClock {
            at: committed,
            ticks,
            ticks_per_second: NonZeroU64::new(rate).unwrap(),
        };
        Clock {
            committed,
            frontier: Frontier::Unpublished,
            slots: [
                (SlotId(self.slots[0].clone()), domain(AP_CLOCK.cycles(tick::at_ns(committed.0)), AP_HZ)),
                (SlotId(self.slots[1].clone()), domain(mcu_ticks, tick::PER_SECOND)),
            ]
            .into_iter()
            .collect(),
            physics: domain(committed.0 / 2_500_000, 400),
        }
    }

    fn observation(&self) -> Observation {
        Observation {
            clock: self.clock(self.reader.now()),
            scene: self.scene.clone(),
            truth: self.truth.clone(),
            // The board does not report its sensor deliveries.
            sensors: Vec::new(),
            actuators: self
                .led
                .map(|pct| ActuatorState { channel: ChannelId(super::on_slots("mcu.tim2.ch3", &self.slots)), duty: pct / 100.0 })
                .into_iter()
                .collect(),
            estimate: match &self.estimate {
                Some(estimate) => EstimateState::Available(estimate.clone()),
                None => EstimateState::Unavailable {
                    detail: "no map published (map dumps need SWEEPERSIM_MAP_DUMP)".into(),
                },
            },
        }
    }

    fn counters(&self) -> Vec<(String, u64)> {
        let mut all = self.progress.clone();
        for (name, value) in &self.totals {
            match all.iter_mut().find(|(n, _)| n == name) {
                Some(entry) => entry.1 = *value,
                None => all.push((name.clone(), *value)),
            }
        }
        all
    }

    fn emit(&self, typed: Happening) {
        self.shared.emit(typed.time, typed.timing, typed.local, typed.event);
    }

    /// Translate mailbox commands into the board's.
    pub(super) fn command(&mut self, command: Command) {
        match command {
            Command::Run { deadline } => {
                let short = deadline.filter(|d| Some(*d) != self.end);
                self.deadline = short.is_some();
                if let Some(at) = short {
                    self.queue.push_back(Board::PauseAt { ns: at.0 });
                }
                self.queue.push_back(Board::Resume);
            }
            Command::Inspect { query, reply, .. } => {
                self.inspections.push_back(reply);
                self.queue.push_back(Board::Inspect(query));
            }
            Command::Pause(cause) => {
                self.pauses.push_back(cause);
                self.queue.push_back(Board::Pause);
            }
            Command::Stop => {
                self.quit = true;
                self.queue.push_back(Board::Quit);
            }
            Command::Trace(on) => self.queue.push_back(Board::Trace(on)),
            Command::Inject { id, injection } => match injection.input {
                Input::Button { id: button, .. } => {
                    let key = match button.as_str() {
                        "start" => 'A',
                        "dock" => 'B',
                        _ => 'C',
                    };
                    self.keys.push_back(id);
                    self.queue.push_back(Board::Key(key));
                }
                Input::Fault(spec) => {
                    let at = match injection.when {
                        Landing::At(time) => Some(time),
                        Landing::NextBoundary => None,
                    };
                    self.queue.push_back(board_fault(id, at, &spec));
                }
                Input::Bus { bytes, .. } if !bytes.is_empty() => {
                    self.queue.push_back(Board::Uart0 { ticket: id, bytes });
                }
                _ => {
                    let error = SessionError::InvalidArgument { detail: "empty or unsupported input".into() };
                    self.shared.injection(id, InjectionStatus::Rejected(error));
                }
            },
            // The handle refuses these for this backend; never fake them.
            Command::Step { .. } | Command::SetPace(_) => {}
        }
    }

    fn next_control(&mut self) -> Option<Result<Board, String>> {
        loop {
            match self.mailbox.try_recv() {
                Ok(command) => self.command(command),
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => {
                    if !self.quit {
                        self.quit = true;
                        self.queue.push_back(Board::Quit);
                    }
                    break;
                }
            }
        }
        self.queue.pop_front().map(Ok)
    }

    fn applied(&self, id: u64, at: VirtualTime) {
        let id_nz = InjectionId(NonZeroU64::new(id).unwrap());
        self.shared.emit(at, StampTiming::Exact, None, Event::InjectionApplied(id_nz));
        self.shared.injection(id, InjectionStatus::Applied { at: Stamp { time: at, order: 0 }, effects: Vec::new() });
    }

    pub(super) fn report(&mut self, ap_ticks: u64, report: &Report) -> io::Result<()> {
        let outcome = self.reader.read(ap_ticks, report);
        if outcome.project {
            if let Some(observer) = &mut self.observer {
                allwinner_r16::apps_write(observer, report).map_err(io::Error::other)?;
            }
        }
        let now = self.reader.now();
        let publish = outcome.events.iter().any(|t| matches!(t.event, Event::Truth(_) | Event::Estimate(_)));
        for typed in outcome.events {
            match &typed.event {
                Event::Truth(truth) => self.truth = truth.clone(),
                Event::Estimate(estimate) => self.estimate = Some(estimate.clone()),
                Event::Signal { id, value } if id.0.ends_with(".led.pwm_pct") => self.led = Some(*value),
                _ => {}
            }
            self.emit(typed);
        }
        if publish {
            self.shared.publish(self.observation());
        }
        if let Some(progress) = outcome.progress {
            self.progress = progress;
            self.shared.set_clock(self.clock(now));
            self.shared.set_counters(self.counters());
        }
        if !outcome.totals.is_empty() {
            for (name, value) in outcome.totals {
                match self.totals.iter_mut().find(|(n, _)| *n == name) {
                    Some(entry) => entry.1 = value,
                    None => self.totals.push((name, value)),
                }
            }
            self.shared.set_counters(self.counters());
        }
        if let (Some(press), Some(id)) = (outcome.scheduled_press, self.scheduled) {
            self.scheduled = None;
            match press {
                // The board presses at its first slice at or after 120 s.
                Ok(()) => self.applied(id, now),
                Err(detail) => {
                    let error = SessionError::BackendFailure { backend: "emulated".into(), detail };
                    self.shared.injection(id, InjectionStatus::Rejected(error));
                }
            }
        }
        match outcome.ack {
            Some(Ack::Paused) if !self.loaded => {
                self.loaded = true;
                self.shared.publish(self.observation());
                self.shared.loaded(self.clock(VirtualTime(0)));
            }
            Some(Ack::Paused) => {
                let asked = self.pauses.pop_front();
                let reason = match asked {
                    Some(cause) => StopReason::Paused(cause),
                    None if self.deadline => StopReason::Deadline,
                    None => StopReason::Paused(PauseCause::Requested),
                };
                self.deadline = false;
                self.shared.publish(self.observation());
                let report = stop_report(reason, self.clock(now));
                self.shared.land(SessionState::Paused, report, StampTiming::Exact);
            }
            Some(Ack::Key { .. }) => {
                if let Some(id) = self.keys.pop_front() {
                    self.applied(id, now);
                }
            }
            Some(Ack::Uart0Queued(id)) => self.applied(id, now),
            Some(Ack::Fault(id, at)) => self.applied(id, at),
            Some(Ack::Inspect(answer)) => {
                if let Some(reply) = self.inspections.pop_front() {
                    let _ = reply.send(answer);
                }
            }
            Some(Ack::Uart0Refused(id, detail)) => {
                let error = SessionError::InvalidArgument { detail };
                self.shared.injection(id, InjectionStatus::Rejected(error));
            }
            Some(Ack::Resumed | Ack::Trace(_)) | None => {}
        }
        Ok(())
    }
}

/// What a session's adapter starts from.
pub(super) struct Planned {
    /// The board's processors: the Linux one, then the MCU.
    pub slots: [String; 2],
    pub map_dir: Option<PathBuf>,
    pub observer: Option<Box<dyn Write + Send>>,
    /// Faults admitted before the start, as the board takes them.
    pub faults: Vec<Board>,
    pub scheduled: Option<u64>,
    pub end: Option<VirtualTime>,
    pub scene: Arc<SceneState>,
    pub start: Pose,
}

fn owner(shared: &Shared, mailbox: mpsc::Receiver<Command>, plan: EmulatedPlan, launch: Launch) {
    let mut scheduled = None;
    let mut faults = Vec::new();
    for (id, injection) in launch.injections {
        if let Input::Fault(spec) = &injection.input {
            let at = match injection.when {
                Landing::At(time) => Some(time),
                Landing::NextBoundary => None,
            };
            faults.push(board_fault(id, at, spec));
            continue;
        }
        // Admission allows only the board's own scheduled press here.
        match (&injection.input, injection.when) {
            (Input::Button { id: button, .. }, Landing::At(at)) if button == "start" && at == SCHEDULED_PRESS && scheduled.is_none() => {
                scheduled = Some(id)
            }
            _ => {
                let error = SessionError::Unsupported {
                    operation: "inject",
                    detail: "the board schedules only one Start/Clean press, at 120 s".into(),
                };
                shared.injection(id, InjectionStatus::Rejected(error));
            }
        }
    }
    let slots = super::board_slots(&plan.robot);
    let config = allwinner_r16::Config {
        robot: plan.robot,
        registers: plan.registers,
        boot: plan.boot,
        kernel: plan.kernel,
        firmware: plan.firmware,
        scene: plan.scene,
        unicorn_lib: plan.unicorn,
        shim_dir: plan.shim,
        worker: Some(plan.worker),
        seconds: plan.end.map(|end| end.0 as f64 / 1e9),
        auto_clean: scheduled.is_some(),
        realtime: launch.pace == Pace::RealTime,
        parallel: plan.parallel,
        trace: launch.trace,
        trace_duty: false,
        ap_speed: plan.ap_speed,
        map_saving: plan.map_saving,
        magnetic_field_ut: plan.magnetic_field_ut,
    };
    let map_dir = std::env::var_os("SWEEPERSIM_MAP_DUMP").map(PathBuf::from);
    let planned = Planned {
        slots,
        map_dir,
        observer: launch.observer,
        faults,
        scheduled,
        end: plan.end,
        scene: plan.scene_state,
        start: plan.start,
    };
    let adapter = RefCell::new(Adapter::new(shared, mailbox, planned));
    let result = {
        let mut listen = |ap_ticks, report: Report| adapter.borrow_mut().report(ap_ticks, &report).map_err(|e| e.to_string());
        let mut control = || adapter.borrow_mut().next_control();
        let publish = allwinner_r16::Publish { board_view: plan.board_access, battery_soc: plan.battery_soc, ..Default::default() };
        allwinner_r16::run_publishing(config, publish, None, &mut listen, &mut control)
    };
    let mut adapter = adapter.into_inner();
    if let Some(observer) = &mut adapter.observer {
        let _ = observer.flush();
    }
    shared.set_counters(adapter.counters());
    let now = adapter.reader.now();
    match result {
        Err(error) => {
            let clock = adapter.terminal_clock(now);
            shared.fail("emulated", error, clock);
        }
        Ok(()) if adapter.quit => {
            let report = stop_report(StopReason::Stopped, adapter.terminal_clock(now));
            shared.land(SessionState::Stopped, report, StampTiming::Exact);
        }
        Ok(()) => {
            // The board stops at the first slice at or after its end; the run
            // that reached its end stands there.
            let committed = adapter.end.unwrap_or(now);
            shared.publish(adapter.observation());
            let report = stop_report(StopReason::End, adapter.terminal_clock(committed));
            shared.land(SessionState::Stopped, report, StampTiming::Exact);
        }
    }
}
