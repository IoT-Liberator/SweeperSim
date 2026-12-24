// SPDX-License-Identifier: Apache-2.0
//! A robot whose processors are firmware libraries: the library runner, stepped
//! one 1 ms control tick at a time, with its typed results told as events.
//! Every value comes straight from the runner, so stamps are exact and two runs
//! with the same inputs publish the same events.

use super::{Events, Robot};
use crate::{
    allwinner_r16::{Inspected, Query},
    library_runner::engine::{Engine, Graph, ObserverText, SceneSpec, TickReport, POSE_MS, SCAN_MS},
    robot::{ProcessorSpec, Role},
    session::*,
    tick,
};
use std::{collections::BTreeMap, io::Write, num::NonZeroU64, sync::Arc};

const MS: u64 = 1_000_000;
pub(crate) const BUTTONS: [&str; 3] = ["start", "dock", "spot"];

/// What a session gives its robot.
pub(crate) struct Setup {
    pub graph: Graph,
    pub scene: SceneSpec,
    /// Ground-truth and actuator samples are published at this interval.
    pub sample_ms: u64,
    pub scene_state: Arc<SceneState>,
    pub battery_soc: Option<f64>,
    pub trace: bool,
    /// The apps' observer text goes here.
    pub observer: Option<Box<dyn Write + Send>>,
}

/// The clock of a robot with libraries for `processors` after `ms` ticks.
pub(crate) fn clock(ms: u64, processors: &[ProcessorSpec]) -> Clock {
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

fn signal(id: &str, value: f64) -> Event {
    Event::Signal { id: SignalId(id.into()), value }
}

pub(super) struct LibraryRobot {
    engine: Engine,
    processors: Vec<ProcessorSpec>,
    /// The floor sensors' names, in the order of the floor bits.
    floors: Vec<String>,
    scene: Arc<SceneState>,
    sample_ms: u64,
    trace: bool,
    observer: Option<(ObserverText, Box<dyn Write + Send>)>,
    /// The duty of the latest tick.
    duty: [f64; 2],
    keys: u32,
    bumper: u32,
    cliff: u32,
    lidar: Vec<LidarRay>,
    lidar_frame: Option<Arc<[LidarRay]>>,
    /// The board view's values as last told.
    sense: BTreeMap<Arc<str>, f64>,
    /// The link's counters as last told.
    link: BTreeMap<String, u64>,
}

impl LibraryRobot {
    pub(super) fn open(setup: Setup) -> Result<Self, String> {
        let engine = Engine::open(&setup.graph, &setup.scene, setup.battery_soc)?;
        Ok(Self {
            engine,
            processors: setup.graph.robot.processors.clone(),
            floors: setup.graph.robot.floor_names(),
            scene: setup.scene_state,
            sample_ms: setup.sample_ms,
            trace: setup.trace,
            observer: setup.observer.map(|out| (ObserverText::default(), out)),
            duty: [0.0; 2],
            keys: 0,
            bumper: 0,
            cliff: 0,
            lidar: Vec::new(),
            lidar_frame: None,
            sense: Default::default(),
            link: Default::default(),
        })
    }

    /// Scene pose of the axle point and its height, roll and pitch.
    fn truth(ms: u64, pose: [f64; 3], [z, roll, pitch]: [f64; 3]) -> GroundTruth {
        GroundTruth {
            at: VirtualTime(ms * MS),
            pose: Pose { position_m: [pose[0], pose[1], z], rpy_rad: [roll, pitch, pose[2]] },
            linear_velocity_m_s: None,
            angular_velocity_rad_s: None,
            wheels: Vec::new(),
            contacts: Vec::new(),
        }
    }

    /// Everything the libraries are given, as of the end of the latest tick.
    fn sensors(&self, at: VirtualTime) -> Vec<SensorObservation> {
        let s = self.engine.sensors();
        let mut list = vec![
            sensor("imu", at, SensorValue::Imu { frame: "imu".into(), accel_m_s2: s.accel, gyro_rad_s: s.gyro }),
            sensor("wheel.left.pulses", at, SensorValue::EncoderCount { pulses: s.pulses[0], rim_speed_m_s: s.wheels[0] }),
            sensor("wheel.right.pulses", at, SensorValue::EncoderCount { pulses: s.pulses[1], rim_speed_m_s: s.wheels[1] }),
            sensor("bumper.left", at, SensorValue::Bumper(bit(s.bumper, 0))),
            sensor("bumper.right", at, SensorValue::Bumper(bit(s.bumper, 1))),
        ];
        for (i, name) in self.floors.iter().enumerate() {
            list.push(sensor(&format!("{name}.drop"), at, SensorValue::Cliff(bit(s.cliff, i))));
        }
        if let Some(rays) = &self.lidar_frame {
            list.push(sensor("lidar", at, SensorValue::LidarFrame { frame: "lidar".into(), rays: rays.clone() }));
        }
        list
    }

    fn console(&mut self, at: VirtualTime, end: bool, events: &mut Events) {
        for (processor, line) in self.engine.take_console(end) {
            let channel = ChannelId(format!("{processor}.console"));
            events.push((at, Event::ConsoleLine { channel, bytes: line }));
        }
    }
}

/// The events of one tick.
fn tick_events(
    report: &TickReport, floors: &[String], sample_ms: u64, trace: bool,
    (keys_before, bumper, cliff): (&mut u32, &mut u32, &mut u32),
    (lidar, lidar_frame): (&mut Vec<LidarRay>, &mut Option<Arc<[LidarRay]>>),
    events: &mut Events,
) {
    let start = VirtualTime(report.ms * MS);
    let end_ms = report.ms + 1;
    let end = VirtualTime(end_ms * MS);
    // Panel keys as the libraries saw them during this tick.
    let keys = report.seen.keys;
    for (i, name) in BUTTONS.iter().enumerate() {
        if bit(keys ^ *keys_before, i) {
            events.push((start, Event::Channel {
                id: ChannelId(format!("panel.key.{name}")),
                value: ChannelValue::Digital(bit(keys, i)),
            }));
        }
    }
    *keys_before = keys;
    // Contacts measured during the tick, delivered with the next one.
    let s = report.sensors;
    for (i, side) in ["left", "right"].iter().enumerate() {
        if bit(s.bumper ^ *bumper, i) {
            let value = sensor(&format!("bumper.{side}"), end, SensorValue::Bumper(bit(s.bumper, i)));
            events.push((end, Event::Sensor(value)));
        }
    }
    for (i, name) in floors.iter().enumerate() {
        if bit(s.cliff ^ *cliff, i) {
            let value = sensor(&format!("{name}.drop"), end, SensorValue::Cliff(bit(s.cliff, i)));
            events.push((end, Event::Sensor(value)));
        }
    }
    *bumper = s.bumper;
    *cliff = s.cliff;
    for ray in report.given {
        lidar.push(LidarRay {
            at: VirtualTime(ray.time_ns),
            angle_rad: ray.angle,
            range_m: (ray.metres > 0.0).then_some(ray.metres),
        });
    }
    if end_ms % SCAN_MS == 0 {
        let rays: Arc<[LidarRay]> = std::mem::take(lidar).into();
        if trace {
            let frame = sensor("lidar", end, SensorValue::LidarFrame { frame: "lidar".into(), rays: rays.clone() });
            events.push((end, Event::Sensor(frame)));
        }
        *lidar_frame = Some(rays);
    }
    if end_ms % sample_ms == 0 {
        events.push((end, Event::Truth(LibraryRobot::truth(end_ms, report.pose, report.z_roll_pitch))));
        events.push((end, signal("wheel.left.duty", report.duty[0])));
        events.push((end, signal("wheel.right.duty", report.duty[1])));
        for (i, side) in ["left", "right"].iter().enumerate() {
            let value = SensorValue::EncoderCount { pulses: s.pulses[i], rim_speed_m_s: s.wheels[i] };
            events.push((end, Event::Sensor(sensor(&format!("wheel.{side}.pulses"), end, value))));
        }
    }
}

impl Robot for LibraryRobot {
    fn now(&self) -> u64 {
        self.engine.ms() * tick::PER_MS
    }

    fn step(&self) -> u64 {
        tick::PER_MS
    }

    fn advance(&mut self, events: &mut Events) -> Result<(), String> {
        let report = self.engine.tick()?;
        self.duty = report.duty;
        tick_events(
            &report, &self.floors, self.sample_ms, self.trace,
            (&mut self.keys, &mut self.bumper, &mut self.cliff),
            (&mut self.lidar, &mut self.lidar_frame),
            events,
        );
        if let Some((text, out)) = &mut self.observer {
            text.after_tick(&report, out)?;
        }
        let sent = VirtualTime(report.ms * MS);
        self.console(sent, false, events);
        events.extend(self.engine.take_link_log().into_iter().map(|line| (sent, Event::Log(format!("LINK {line}")))));
        Ok(())
    }

    fn press(&mut self, button: &str, ticks: u64) -> Result<u64, String> {
        let index = match button {
            "cap" => 3,
            name => BUTTONS.iter().position(|b| *b == name).ok_or("unknown button")?,
        };
        let hold_ms = ticks.div_ceil(tick::PER_MS).max(1);
        self.engine.press(index, hold_ms)?;
        if let Some((_, out)) = &mut self.observer {
            writeln!(out, "ACK key {hold_ms}ms").map_err(|e| e.to_string())?;
        }
        Ok(self.engine.release_tick(index))
    }

    fn fault(&mut self, spec: &FaultSpec, ending: bool) -> Result<(), String> {
        let lanes = self.engine.lanes();
        let floors = self.engine.floors();
        let change = crate::physics::disturbances::Disturbance::from_spec(spec, ending, &lanes, &floors)?;
        self.engine.disturb(change)
    }

    fn observable(&self) -> bool {
        let ms = self.engine.ms();
        ms % self.sample_ms == 0 || ms % POSE_MS == 0
    }

    fn changed_signals(&mut self) -> Vec<(String, f64)> {
        let mut changed = Vec::new();
        for (name, value) in self.engine.link_stats() {
            if self.link.insert(name.clone(), value) != Some(value) {
                changed.push((name, value as f64));
            }
        }
        for (name, _, value) in self.engine.board_signals() {
            if self.sense.insert(name.clone(), value) != Some(value) {
                changed.push((name.to_string(), value));
            }
        }
        changed
    }

    fn observation(&self) -> Observation {
        let ms = self.engine.ms();
        Observation {
            clock: self.clock(),
            scene: self.scene.clone(),
            truth: Self::truth(ms, self.engine.pose(), self.engine.z_roll_pitch()),
            sensors: self.sensors(VirtualTime(ms * MS)),
            actuators: vec![
                ActuatorState { channel: ChannelId("wheel.left.duty".into()), duty: self.duty[0] },
                ActuatorState { channel: ChannelId("wheel.right.duty".into()), duty: self.duty[1] },
            ],
            estimate: EstimateState::Unavailable { detail: "a firmware library reports no estimate".into() },
        }
    }

    fn clock(&self) -> Clock {
        clock(self.engine.ms(), &self.processors)
    }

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

    fn trace(&mut self, on: bool) {
        self.trace = on;
    }

    fn inspect(&mut self, _query: Query) -> Result<Inspected, String> {
        Err("no processor is emulated".into())
    }

    fn close(&mut self, events: &mut Events) {
        let at = VirtualTime(self.engine.ms() * MS);
        self.console(at, true, events);
    }
}
