// SPDX-License-Identifier: Apache-2.0
//! Native backend: the SIL graph and the physics, stepped one 1 ms
//! control tick at a time on the session's owner thread. Every published
//! value comes straight from the engine's typed results, so stamps are
//! exact and two runs with the same inputs publish the same events.

use super::handle::{stop_report, Command, Launch, OwnerExit, Plan, Shared};
use crate::session::*;
use crate::robot::{ProcessorSpec, Role};
use crate::sil::native::{Engine, Graph, LegacyText, SceneSpec, TickReport, POSE_MS, SCAN_MS};
use std::{
    io::Write,
    sync::{mpsc, Arc},
    thread::JoinHandle,
    time::{Duration, Instant},
};

const MS: u64 = 1_000_000;
/// Wall interval between clock and metrics publications while running.
const PUBLISH_EVERY: Duration = Duration::from_millis(50);
pub(crate) const BUTTONS: [&str; 3] = ["start", "dock", "spot"];

pub(crate) struct NativePlan {
    pub graph: Graph,
    pub scene: SceneSpec,
    /// Ground-truth and actuator samples are published at this interval.
    pub sample_ms: u64,
    pub end: Option<VirtualTime>,
    pub scene_state: Arc<SceneState>,
    pub battery_soc: Option<f64>,
}

impl Plan for NativePlan {
    fn launch(
        &self,
        shared: Arc<Shared>,
        mailbox: mpsc::Receiver<Command>,
        launch: Launch,
    ) -> std::io::Result<JoinHandle<()>> {
        let plan = NativePlan {
            graph: self.graph.clone(),
            scene: self.scene.clone(),
            sample_ms: self.sample_ms,
            end: self.end,
            scene_state: self.scene_state.clone(),
            battery_soc: self.battery_soc,
        };
        std::thread::Builder::new().name("sweepersim-native".into()).spawn(move || {
            let _exit = OwnerExit { shared: &shared, backend: "native" };
            owner(&shared, mailbox, plan, launch);
        })
    }
}

#[cfg(test)]
pub(crate) fn clock(ms: u64) -> Clock {
    graph_clock(ms, &crate::robot::s50().processors)
}

pub(crate) fn graph_clock(ms: u64, processors: &[ProcessorSpec]) -> Clock {
    let at = VirtualTime(ms * MS);
    let domain = |ticks: u64, rate: u64| DomainClock { at, ticks, ticks_per_second: NonZeroU64::new(rate).unwrap() };
    Clock {
        committed: at,
        frontier: Frontier::Coherent,
        // Each populated slot advances on the 1 kHz synthetic link clock.
        slots: processors.iter().filter(|p| p.role != Role::Neither)
            .map(|p| (SlotId(p.name.clone()), domain(ms, 1000)))
            .collect(),
        // The 2.5 ms physics span that holds the committed instant.
        physics: domain(ms * 2 / 5, 400),
    }
}

use std::num::NonZeroU64;

/// Wall-clock pacing. Changes nothing the libraries see.
struct Pacer {
    pace: Pace,
    base_wall: Instant,
    base_ms: u64,
}

impl Pacer {
    fn rebase(&mut self, ms: u64) {
        self.base_wall = Instant::now();
        self.base_ms = ms;
    }

    /// Sleep until `ms` of virtual time is due; returns the time slept.
    fn wait(&self, ms: u64) -> Duration {
        let speed = match self.pace {
            Pace::Maximum => return Duration::ZERO,
            Pace::RealTime => 1.0,
            Pace::Factor(thousandths) => thousandths.get() as f64 / 1000.0,
        };
        let due = self.base_wall + Duration::from_secs_f64((ms - self.base_ms) as f64 / 1000.0 / speed);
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
    at_ms: u64,
    /// None: the end of a fault that had a duration.
    id: Option<u64>,
    input: Input,
}

/// Publishes typed results of the ticks; owns nothing of the engine.
struct Publisher {
    processors: Vec<ProcessorSpec>,
    cliffs: usize,
    sample_ms: u64,
    trace: bool,
    keys: u32,
    bumper: u32,
    cliff: u32,
    lidar: Vec<LidarRay>,
    lidar_frame: Option<Arc<[LidarRay]>>,
    legacy: Option<(LegacyText, Box<dyn Write + Send>)>,
    scene: Arc<SceneState>,
    /// The board view's values as last published.
    sense: std::collections::BTreeMap<Arc<str>, f64>,
    /// The link's counters as last published.
    link: std::collections::BTreeMap<String, u64>,
}

fn ns_of_tick(tick: u64) -> VirtualTime {
    // 72 MHz board ticks: 125/9 ns each.
    VirtualTime(crate::sil::link::ns(tick))
}

fn bit(mask: u32, i: usize) -> bool {
    mask & (1 << i) != 0
}

fn sensor(name: &str, at: VirtualTime, value: SensorValue) -> SensorObservation {
    SensorObservation {
        sensor: SensorId(name.into()),
        delivered: Stamp { time: at, order: 0 },
        status: SensorStatus::Available,
        value: Some(value),
    }
}

fn signal(shared: &Shared, at: VirtualTime, id: &str, value: f64) {
    shared.emit(at, StampTiming::Exact, None, Event::Signal { id: SignalId(id.into()), value });
}

impl Publisher {
    /// Scene pose of the axle point and its height, roll and pitch.
    fn truth(&self, ms: u64, pose: [f64; 3], [z, roll, pitch]: [f64; 3]) -> GroundTruth {
        GroundTruth {
            at: VirtualTime(ms * MS),
            pose: Pose { position_m: [pose[0], pose[1], z], rpy_rad: [roll, pitch, pose[2]] },
            linear_velocity_m_s: None,
            angular_velocity_rad_s: None,
            wheels: Vec::new(),
            contacts: Vec::new(),
        }
    }

    /// Everything the libraries are given, as of the end of tick `ms`.
    fn sensors(&self, at: VirtualTime, s: &crate::sil::native::Sensors) -> Vec<SensorObservation> {
        let mut list = vec![
            sensor("imu", at, SensorValue::Imu { frame: "imu".into(), accel_m_s2: s.accel, gyro_rad_s: s.gyro }),
            sensor("encoder.left", at, SensorValue::EncoderCount { pulses: s.pulses[0], rim_speed_m_s: s.wheels[0] }),
            sensor("encoder.right", at, SensorValue::EncoderCount { pulses: s.pulses[1], rim_speed_m_s: s.wheels[1] }),
            sensor("bumper.left", at, SensorValue::Bumper(bit(s.bumper, 0))),
            sensor("bumper.right", at, SensorValue::Bumper(bit(s.bumper, 1))),
        ];
        for i in 0..self.cliffs {
            list.push(sensor(&format!("cliff.{i}"), at, SensorValue::Cliff(bit(s.cliff, i))));
        }
        if let Some(rays) = &self.lidar_frame {
            list.push(sensor("lidar", at, SensorValue::LidarFrame { frame: "lidar".into(), rays: rays.clone() }));
        }
        list
    }

    fn observation(&self, ms: u64, engine: &Engine, duty: [f64; 2]) -> Observation {
        let at = VirtualTime(ms * MS);
        Observation {
            clock: graph_clock(ms, &self.processors),
            scene: self.scene.clone(),
            truth: self.truth(ms, engine.pose(), engine.z_roll_pitch()),
            sensors: self.sensors(at, engine.sensors()),
            actuators: vec![
                ActuatorState { channel: ChannelId("motor.left".into()), duty: duty[0] },
                ActuatorState { channel: ChannelId("motor.right".into()), duty: duty[1] },
            ],
            estimate: EstimateState::Unavailable {
                detail: "the native ABI v1 has no estimate output".into(),
            },
        }
    }

    fn after_tick(&mut self, shared: &Shared, report: &TickReport) -> Result<(), String> {
        let start = VirtualTime(report.ms * MS);
        let end_ms = report.ms + 1;
        let end = VirtualTime(end_ms * MS);
        // Panel keys as the libraries saw them during this tick.
        let keys = report.seen.keys;
        for (i, name) in BUTTONS.iter().enumerate() {
            if bit(keys ^ self.keys, i) {
                shared.emit(start, StampTiming::Exact, None, Event::Channel {
                    id: ChannelId(format!("panel.key.{name}")),
                    value: ChannelValue::Digital(bit(keys, i)),
                });
            }
        }
        self.keys = keys;
        // Contacts measured during the tick, delivered with the next one.
        let s = report.sensors;
        for (i, side) in ["left", "right"].iter().enumerate() {
            if bit(s.bumper ^ self.bumper, i) {
                let value = sensor(&format!("bumper.{side}"), end, SensorValue::Bumper(bit(s.bumper, i)));
                shared.emit(end, StampTiming::Exact, None, Event::Sensor(value));
            }
        }
        for i in 0..self.cliffs {
            if bit(s.cliff ^ self.cliff, i) {
                let value = sensor(&format!("cliff.{i}"), end, SensorValue::Cliff(bit(s.cliff, i)));
                shared.emit(end, StampTiming::Exact, None, Event::Sensor(value));
            }
        }
        self.bumper = s.bumper;
        self.cliff = s.cliff;
        for ray in s.rays[..s.ray_count as usize].iter() {
            self.lidar.push(LidarRay {
                at: ns_of_tick(ray.tick),
                angle_rad: ray.angle,
                range_m: (ray.metres > 0.0).then_some(ray.metres),
            });
        }
        if end_ms % SCAN_MS == 0 {
            let rays: Arc<[LidarRay]> = std::mem::take(&mut self.lidar).into();
            if self.trace {
                let frame = sensor("lidar", end, SensorValue::LidarFrame { frame: "lidar".into(), rays: rays.clone() });
                shared.emit(end, StampTiming::Exact, None, Event::Sensor(frame));
            }
            self.lidar_frame = Some(rays);
        }
        if end_ms % self.sample_ms == 0 {
            shared.emit(end, StampTiming::Exact, None, Event::Truth(self.truth(end_ms, report.pose, report.z_roll_pitch)));
            signal(shared, end, "wheel.left.duty", report.duty[0]);
            signal(shared, end, "wheel.right.duty", report.duty[1]);
            if report.navigation.flags & 2 != 0 {
                signal(shared, end, "navigation.request.linear", report.navigation.linear);
                signal(shared, end, "navigation.request.angular", report.navigation.angular);
            }
            for (i, side) in ["left", "right"].iter().enumerate() {
                let value = SensorValue::EncoderCount { pulses: s.pulses[i], rim_speed_m_s: s.wheels[i] };
                shared.emit(end, StampTiming::Exact, None, Event::Sensor(sensor(&format!("encoder.{side}"), end, value)));
            }
        }
        if let Some((text, out)) = &mut self.legacy {
            text.after_tick(report, out)?;
        }
        Ok(())
    }
}

struct Owner<'a> {
    shared: &'a Shared,
    mailbox: mpsc::Receiver<Command>,
    engine: Engine,
    publisher: Publisher,
    pending: Vec<Pending>,
    pacer: Pacer,
    /// Run target in ms and whether it is the end of the timeline.
    target: Option<(u64, bool)>,
    end_ms: Option<u64>,
    running: bool,
    duty: [f64; 2],
    last_publish: Instant,
}

fn ceil_ms(time: VirtualTime) -> u64 {
    time.0.div_ceil(MS)
}

impl Owner<'_> {
    fn counters(&self) -> Vec<(String, u64)> {
        let profile = self.engine.profile();
        vec![
            ("ticks".into(), profile.ticks),
            ("physics_steps".into(), profile.steps),
            ("physics_requests".into(), profile.requests),
            ("rays".into(), profile.rays),
            ("host_ns.libraries".into(), profile.libraries.as_nanos() as u64),
            ("host_ns.physics".into(), profile.physics.as_nanos() as u64),
            ("host_ns.lidar".into(), profile.lidar.as_nanos() as u64),
        ]
    }

    fn publish_console(&mut self, at: VirtualTime, end: bool) {
        for (processor, line) in self.engine.take_console(end) {
            let channel = ChannelId(format!("{processor}.console"));
            self.shared.emit(at, StampTiming::Exact, None, Event::ConsoleLine { channel, bytes: line });
        }
    }

    /// The board view's values that changed, stamped with the committed time.
    fn publish_sense(&mut self) {
        let at = VirtualTime(self.engine.ms() * MS);
        for (name, value) in self.engine.link_stats() {
            if self.publisher.link.insert(name.clone(), value) != Some(value) {
                signal(self.shared, at, &name, value as f64);
            }
        }
        for (name, _, value) in self.engine.board_signals() {
            if self.publisher.sense.insert(name.clone(), value) != Some(value) {
                signal(self.shared, at, &name, value);
            }
        }
    }

    fn publish(&mut self) {
        let ms = self.engine.ms();
        self.shared.set_clock(graph_clock(ms, &self.publisher.processors));
        self.shared.set_counters(self.counters());
        self.shared.publish(self.publisher.observation(ms, &self.engine, self.duty));
        self.last_publish = Instant::now();
    }

    /// Clock and counters for observers, at most every PUBLISH_EVERY.
    fn publish_clock(&mut self) {
        if self.last_publish.elapsed() >= PUBLISH_EVERY {
            self.shared.set_clock(graph_clock(self.engine.ms(), &self.publisher.processors));
            self.shared.set_counters(self.counters());
            self.last_publish = Instant::now();
        }
    }

    fn land(&mut self, state: SessionState, reason: StopReason, steps: u32) {
        self.running = false;
        self.target = None;
        if state == SessionState::Stopped {
            self.publish_console(VirtualTime(self.engine.ms() * MS), true);
        }
        // A pause on request adds no event, so that the run publishes what an
        // unbroken one does; where the caller chose to stop, the board's
        // values are those of that instant.
        if !matches!(reason, StopReason::Paused(_)) {
            self.publish_sense();
        }
        self.publish();
        let mut report = stop_report(reason, graph_clock(self.engine.ms(), &self.publisher.processors));
        report.completed_steps = steps;
        self.shared.land(state, report, StampTiming::Exact);
    }

    fn admit(&mut self, id: u64, injection: Injection) {
        let now = self.engine.ms();
        let at_ms = match injection.when {
            Landing::NextBoundary => now,
            Landing::At(time) => ceil_ms(time),
        };
        if at_ms < now || self.end_ms.is_some_and(|end| at_ms >= end) {
            let error = SessionError::InvalidArgument { detail: "landing outside the timeline".into() };
            self.shared.injection(id, InjectionStatus::Rejected(error));
            return;
        }
        self.schedule(at_ms, Some(id), injection.input);
    }

    fn schedule(&mut self, at_ms: u64, id: Option<u64>, input: Input) {
        let index = self.pending.partition_point(|p| p.at_ms <= at_ms);
        self.pending.insert(index, Pending { at_ms, id, input });
    }

    /// Apply inputs due at the start of the next tick.
    fn apply_due(&mut self) -> Result<(), String> {
        let now = self.engine.ms();
        while self.pending.first().is_some_and(|p| p.at_ms <= now) {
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
            let index = match button.as_str() {
                "lds_bumper" => 3,
                name => BUTTONS.iter().position(|b| *b == name).ok_or("unknown button")?,
            };
            let hold_ms = ceil_ms(VirtualTime(hold.0)).max(1);
            self.engine.press(index, hold_ms)?;
            let at = Stamp { time: VirtualTime(now * MS), order: 0 };
            let release = Stamp { time: ns_of_tick(self.engine.release_tick(index)), order: 0 };
            self.shared.emit(at.time, StampTiming::Exact, None, Event::InjectionApplied(InjectionId(NonZeroU64::new(id).unwrap())));
            if let Some((_, out)) = &mut self.publisher.legacy {
                writeln!(out, "ACK key {hold_ms}ms").map_err(|e| e.to_string())?;
            }
            self.shared.injection(id, InjectionStatus::Applied { at, effects: vec![release] });
        }
        Ok(())
    }

    /// Apply a fault or world change before tick `now`; `id` is absent when
    /// its duration has run out.
    fn fault(&mut self, now: u64, id: Option<u64>, spec: FaultSpec) {
        let ending = id.is_none();
        let at = VirtualTime(now * MS);
        let applied = crate::physics::disturbances::Disturbance::from_spec(&spec, ending, &self.engine.lanes()).and_then(|d| self.engine.disturb(d));
        if let Err(detail) = applied {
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
            let end = now + ceil_ms(VirtualTime(duration.0)).max(1);
            effects.push(Stamp { time: VirtualTime(end * MS), order: 0 });
            self.schedule(end, None, Input::Fault(spec));
        }
        let applied = Stamp { time: at, order: 0 };
        self.shared.emit(at, StampTiming::Exact, None, Event::InjectionApplied(InjectionId(NonZeroU64::new(id).unwrap())));
        self.shared.injection(id, InjectionStatus::Applied { at: applied, effects });
    }

    fn tick(&mut self) -> Result<(), String> {
        self.apply_due()?;
        let report = self.engine.tick()?;
        self.duty = report.duty;
        self.publisher.after_tick(self.shared, &report)?;
        let (sent, ms_done) = (VirtualTime(report.ms * MS), report.ms + 1);
        self.publish_console(sent, false);
        for line in self.engine.take_link_log() {
            self.shared.emit(sent, StampTiming::Exact, None, Event::Log(format!("LINK {line}")));
        }
        if ms_done % self.publisher.sample_ms == 0 || ms_done % POSE_MS == 0 {
            // Observations at sample boundaries, clock and counters at most
            // every PUBLISH_EVERY of wall time.
            let ms = self.engine.ms();
            self.publish_sense();
            self.shared.publish(self.publisher.observation(ms, &self.engine, self.duty));
        }
        Ok(())
    }

    fn handle(&mut self, command: Command) -> bool {
        match command {
            Command::Run { deadline } => {
                let deadline = deadline.map(ceil_ms);
                let target = match (deadline, self.end_ms) {
                    (Some(d), Some(e)) if d >= e => Some((e, true)),
                    (Some(d), _) => Some((d, false)),
                    (None, Some(e)) => Some((e, true)),
                    (None, None) => None,
                };
                self.target = target;
                self.running = true;
                self.pacer.rebase(self.engine.ms());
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
                    if self.end_ms.is_some_and(|end| self.engine.ms() >= end) {
                        self.land(SessionState::Stopped, StopReason::End, done);
                        return true;
                    }
                    if let Err(error) = self.tick() {
                        self.fail(error);
                        return false;
                    }
                    done += 1;
                    self.publish_clock();
                }
                let at_end = self.end_ms.is_some_and(|end| self.engine.ms() >= end);
                if at_end {
                    self.land(SessionState::Stopped, StopReason::End, done);
                } else {
                    self.land(SessionState::Paused, StopReason::StepCompleted, done);
                }
            }
            Command::Inject { id, injection } => self.admit(id, injection),
            Command::SetPace(pace) => {
                self.pacer.pace = pace;
                self.pacer.rebase(self.engine.ms());
            }
            Command::Trace(on) => self.publisher.trace = on,
            Command::Inspect { reply, .. } => {
                let _ = reply.send(Err("no processor is emulated".into()));
            }
        }
        true
    }

    fn fail(&mut self, error: String) {
        self.running = false;
        self.publish_console(VirtualTime(self.engine.ms() * MS), true);
        self.shared.set_counters(self.counters());
        self.shared.fail("native", error, graph_clock(self.engine.ms(), &self.publisher.processors));
    }
}

fn owner(shared: &Shared, mailbox: mpsc::Receiver<Command>, plan: NativePlan, launch: Launch) {
    let engine = match Engine::open(&plan.graph, &plan.scene, plan.battery_soc) {
        Ok(engine) => engine,
        Err(error) => return shared.fail("native", error, graph_clock(0, &plan.graph.robot.processors)),
    };
    let mut owner = Owner {
        shared,
        mailbox,
        engine,
        publisher: Publisher {
            processors: plan.graph.robot.processors.clone(),
            cliffs: plan.graph.robot.cliff.len(),
            sample_ms: plan.sample_ms,
            trace: launch.trace,
            keys: 0,
            bumper: 0,
            cliff: 0,
            lidar: Vec::new(),
            lidar_frame: None,
            legacy: launch.legacy.map(|out| (LegacyText::default(), out)),
            scene: plan.scene_state.clone(),
            sense: Default::default(),
            link: Default::default(),
        },
        pending: Vec::new(),
        pacer: Pacer { pace: launch.pace, base_wall: Instant::now(), base_ms: 0 },
        target: None,
        end_ms: plan.end.map(ceil_ms),
        running: false,
        duty: [0.0; 2],
        last_publish: Instant::now(),
    };
    for (id, injection) in launch.injections {
        owner.admit(id, injection);
    }
    owner.publish_sense();
    owner.publish();
    shared.loaded(graph_clock(0, &plan.graph.robot.processors));
    loop {
        if !owner.running {
            match owner.mailbox.recv() {
                Ok(command) => {
                    if !owner.handle(command) {
                        return;
                    }
                }
                // Every handle is gone: nobody can observe the session.
                Err(_) => return,
            }
            continue;
        }
        loop {
            match owner.mailbox.try_recv() {
                Ok(command) => {
                    if !owner.handle(command) {
                        return;
                    }
                }
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => return,
            }
        }
        if !owner.running {
            continue;
        }
        if let Some((target, end)) = owner.target {
            if owner.engine.ms() >= target {
                if end {
                    owner.land(SessionState::Stopped, StopReason::End, 0);
                    return;
                }
                owner.land(SessionState::Paused, StopReason::Deadline, 0);
                continue;
            }
        }
        if let Err(error) = owner.tick() {
            return owner.fail(error);
        }
        let slept = owner.pacer.wait(owner.engine.ms());
        if !slept.is_zero() {
            shared.add_pace_wait(slept);
        }
        owner.publish_clock();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn board_ticks_map_to_nanoseconds_without_drift() {
        assert_eq!(ns_of_tick(72_000), VirtualTime(1_000_000));
        assert_eq!(ns_of_tick(72_000_000 * 600), VirtualTime(600_000_000_000));
        assert_eq!(ceil_ms(VirtualTime(1)), 1);
        assert_eq!(ceil_ms(VirtualTime(2_000_000)), 2);
        let c = clock(1500);
        assert_eq!(c.committed, VirtualTime(1_500_000_000));
        assert_eq!(c.physics.ticks, 600);
    }
}
