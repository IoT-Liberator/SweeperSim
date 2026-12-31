// SPDX-License-Identifier: Apache-2.0
//! A robot whose processors are firmware libraries: the library runner, stepped
//! one 1 ms control tick at a time, with its typed results told as events.
//! Every value comes straight from the runner, so stamps are exact and two runs
//! with the same inputs publish the same events.

use super::{
    library_map::ToldMap, no_link, Advanced, Class, Happening, InputError, Observed, Processors,
    RunningRobot, SessionOption, Setup,
};
use crate::{
    description::{ProcessorSpec, Robot, Role},
    library_runner::engine::{Drawing, Engine, TickReport, CAP_KEY, POSE_MS, SCAN_MS},
    observe::readouts::Readouts,
    processor::{Inspect, Inspected},
    session::*,
    tick,
};
use std::{num::NonZeroU64, sync::Arc};
use sweepersim_error::Error;

const MS: u64 = 1_000_000;
use super::PANEL_BUTTONS as BUTTONS;
/// The pin channels every board has: what its keys and bumpers read.
pub(crate) const KEYS: &str = "panel.keys";
pub(crate) const BUMPERS: &str = "bumpers";
/// The numbers of those two in a run's pin rows; the numbers before them are
/// those of an emulated board's buses.
pub(crate) const KEYS_CHANNEL: u64 = 8;
pub(crate) const BUMPERS_CHANNEL: u64 = 9;

/// The names of the channels a library run's pin rows number from 1: it tells
/// only of the keys and the bumpers ([`Drawing`]).
pub(super) fn pin_channels(_: &Robot) -> Vec<String> {
    (1..=BUMPERS_CHANNEL)
        .map(|number| match number {
            KEYS_CHANNEL => KEYS,
            BUMPERS_CHANNEL => BUMPERS,
            _ => "",
        })
        .map(String::from)
        .collect()
}

/// What a session of firmware libraries takes beside its libraries' own
/// options.
pub(crate) const TAKES: &[SessionOption] = &[SessionOption::Seed, SessionOption::SampleInterval];

/// The class of a board whose chips are not emulated: it runs firmware
/// libraries in every place, and takes no register library.
pub(super) const fn class(board: &'static str) -> Class {
    Class {
        board,
        emulated: false,
        register_libraries: false,
        chip_id: false,
        takes: |_, _| &[],
        open,
        link: no_link,
        pin_channels,
        pair: None,
    }
}

fn open(setup: Setup) -> Result<Box<dyn RunningRobot>, Error> {
    Ok(Box::new(LibraryRobot::open(setup)?))
}

/// The clock of a robot with libraries for `processors` after `ms` ticks.
pub(crate) fn clock(ms: u64, processors: &[ProcessorSpec]) -> Clock {
    let at = VirtualTime(ms * MS);
    let domain = |ticks: u64, rate: u64| DomainClock {
        at,
        ticks,
        ticks_per_second: NonZeroU64::new(rate).unwrap(),
    };
    Clock {
        committed: at,
        frontier: Frontier::Coherent,
        // Each populated slot advances on the 1 kHz synthetic link clock.
        slots: processors
            .iter()
            .filter(|p| p.role != Role::Neither)
            .map(|p| (SlotId(p.name.clone()), domain(ms, 1000)))
            .collect(),
        // The 2.5 ms physics span that holds the committed instant.
        physics: domain(
            crate::physics::spans_at(at.0),
            crate::physics::SPANS_PER_SECOND,
        ),
    }
}

fn bit(mask: u32, i: usize) -> bool {
    mask & (1 << i) != 0
}

fn sensor(name: &str, at: VirtualTime, value: SensorValue) -> SensorObservation {
    SensorObservation {
        sensor: SensorId(name.into()),
        delivered: Stamp { time: at, order: 0 },
        value,
    }
}

fn signal(id: &str, value: f64) -> Event {
    Event::Signal {
        id: SignalId(id.into()),
        value,
    }
}

/// What the events of one tick are compared with and gathered in.
#[derive(Default)]
struct EventMemory {
    keys: u32,
    bumper: u32,
    cliff: u32,
    lidar: Vec<LidarRay>,
    lidar_frame: Option<Arc<[LidarRay]>>,
}

pub(super) struct LibraryRobot {
    engine: Engine,
    processors: Vec<ProcessorSpec>,
    /// The floor sensors' names, in the order of the floor bits.
    floors: Vec<String>,
    scene: Arc<SceneState>,
    sample_ms: u64,
    trace: bool,
    drawing: Drawing,
    /// The duty of the latest tick.
    duty: [f64; 2],
    told: EventMemory,
    /// What an app reads beside the events.
    readouts: Arc<Readouts>,
    /// The map the libraries tell an app.
    map: ToldMap,
}

impl LibraryRobot {
    pub(super) fn open(mut setup: Setup) -> Result<Self, Error> {
        let Processors::Libraries(library_set) = &setup.processors else {
            return Err(Error::fault(
                "this board's chips run no firmware libraries here",
            ));
        };
        let engine = Engine::open(
            library_set,
            &setup.scene,
            setup.telemetry.take(),
            setup.battery_soc,
            setup.readouts.clone(),
        )?;
        Ok(Self {
            engine,
            processors: library_set.robot.processors.clone(),
            floors: library_set.robot.floor_names(),
            scene: setup.scene_state,
            sample_ms: setup.sample_ms,
            trace: setup.trace,
            drawing: Drawing::default(),
            duty: [0.0; 2],
            told: EventMemory::default(),
            readouts: setup.readouts.clone(),
            map: ToldMap::new(&setup.readouts.posted),
        })
    }

    /// Scene pose of the axle point and its height, roll and pitch.
    fn truth(ms: u64, pose: [f64; 3], [z, roll, pitch]: [f64; 3]) -> GroundTruth {
        GroundTruth {
            at: VirtualTime(ms * MS),
            pose: Pose {
                position_m: [pose[0], pose[1], z],
                rpy_rad: [roll, pitch, pose[2]],
            },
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
            sensor(
                "imu",
                at,
                SensorValue::Imu {
                    frame: "imu".into(),
                    accel_m_s2: s.accel,
                    gyro_rad_s: s.gyro,
                },
            ),
            sensor(
                "wheel.left.pulses",
                at,
                SensorValue::EncoderCount {
                    pulses: s.pulses[0],
                    rim_speed_m_s: s.wheels[0],
                },
            ),
            sensor(
                "wheel.right.pulses",
                at,
                SensorValue::EncoderCount {
                    pulses: s.pulses[1],
                    rim_speed_m_s: s.wheels[1],
                },
            ),
            sensor("bumper.left", at, SensorValue::Bumper(bit(s.bumper, 0))),
            sensor("bumper.right", at, SensorValue::Bumper(bit(s.bumper, 1))),
        ];
        for (i, name) in self.floors.iter().enumerate() {
            list.push(sensor(
                &format!("{name}.drop"),
                at,
                SensorValue::Cliff(bit(s.cliff, i)),
            ));
        }
        if let Some(rays) = &self.told.lidar_frame {
            list.push(sensor(
                "lidar",
                at,
                SensorValue::LidarFrame {
                    frame: "lidar".into(),
                    rays: rays.clone(),
                },
            ));
        }
        list
    }

    fn console(&mut self, at: VirtualTime, end: bool, out: &mut Vec<Happening>) {
        for (processor, line) in self.engine.take_console(end) {
            if self.readouts.posted.is_kept() {
                let [x, y, _] = self.engine.pose();
                self.map.line(at.0, [x, y], &line, &self.readouts.posted);
            }
            let channel = ChannelId(format!("{processor}.console"));
            // What the whole robot's library prints is no one processor's.
            let slot = self
                .processors
                .iter()
                .find(|p| p.name == processor)
                .map(|p| SlotId(p.name.clone()));
            out.push(Happening {
                slot,
                ..Happening::at(
                    at,
                    Event::ConsoleLine {
                        channel,
                        bytes: line,
                    },
                )
            });
        }
    }

    /// A button from now for `ticks`; the tick at which it is let go.
    fn press(&mut self, button: &str, ticks: u64) -> Result<u64, Error> {
        let index = match button {
            "cap" => CAP_KEY,
            name => BUTTONS
                .iter()
                .position(|b| *b == name)
                .ok_or_else(|| Error::fault("unknown button"))?,
        };
        let hold_ms = ticks.div_ceil(tick::PER_MS).max(1);
        self.engine.press(index, hold_ms)?;
        Ok(self.engine.release_tick(index))
    }
}

impl EventMemory {
    /// The events of one tick.
    fn after(
        &mut self,
        report: &TickReport,
        floors: &[String],
        sample_ms: u64,
        trace: bool,
        out: &mut Vec<Happening>,
    ) {
        let mut events = |at, event| out.push(Happening::at(at, event));
        let start = VirtualTime(report.ms * MS);
        let end_ms = report.ms + 1;
        let end = VirtualTime(end_ms * MS);
        // Panel keys as the libraries saw them during this tick.
        let keys = report.seen.keys;
        for (i, name) in BUTTONS.iter().enumerate() {
            if bit(keys ^ self.keys, i) {
                events(
                    start,
                    Event::Channel {
                        id: ChannelId(format!("panel.key.{name}")),
                        value: ChannelValue::Digital(bit(keys, i)),
                    },
                );
            }
        }
        self.keys = keys;
        // Contacts measured during the tick, delivered with the next one.
        let s = report.sensors;
        for (i, side) in ["left", "right"].iter().enumerate() {
            if bit(s.bumper ^ self.bumper, i) {
                let value = sensor(
                    &format!("bumper.{side}"),
                    end,
                    SensorValue::Bumper(bit(s.bumper, i)),
                );
                events(end, Event::Sensor(value));
            }
        }
        for (i, name) in floors.iter().enumerate() {
            if bit(s.cliff ^ self.cliff, i) {
                let value = sensor(
                    &format!("{name}.drop"),
                    end,
                    SensorValue::Cliff(bit(s.cliff, i)),
                );
                events(end, Event::Sensor(value));
            }
        }
        self.bumper = s.bumper;
        self.cliff = s.cliff;
        for ray in report.given {
            self.lidar.push(LidarRay {
                at: VirtualTime(ray.time_ns),
                angle_rad: ray.angle,
                range_m: (ray.metres > 0.0).then_some(ray.metres),
            });
        }
        if end_ms % SCAN_MS == 0 {
            let rays: Arc<[LidarRay]> = std::mem::take(&mut self.lidar).into();
            if trace {
                let frame = sensor(
                    "lidar",
                    end,
                    SensorValue::LidarFrame {
                        frame: "lidar".into(),
                        rays: rays.clone(),
                    },
                );
                events(end, Event::Sensor(frame));
            }
            self.lidar_frame = Some(rays);
        }
        if end_ms % sample_ms == 0 {
            events(
                end,
                Event::Truth(LibraryRobot::truth(
                    end_ms,
                    report.pose,
                    report.z_roll_pitch,
                )),
            );
            events(end, signal("wheel.left.duty", report.duty[0]));
            events(end, signal("wheel.right.duty", report.duty[1]));
            for (i, side) in ["left", "right"].iter().enumerate() {
                let value = SensorValue::EncoderCount {
                    pulses: s.pulses[i],
                    rim_speed_m_s: s.wheels[i],
                };
                events(
                    end,
                    Event::Sensor(sensor(&format!("wheel.{side}.pulses"), end, value)),
                );
            }
        }
    }
}

impl RunningRobot for LibraryRobot {
    fn step(&self) -> u64 {
        tick::PER_MS
    }

    /// One control tick, which is all a library run ever does at once.
    fn advance(&mut self, _until: u64, out: &mut Vec<Happening>) -> Result<Advanced, Error> {
        let report = self.engine.tick()?;
        self.duty = report.duty;
        let traced = self.trace && self.readouts.posted.traced_events();
        self.told
            .after(&report, &self.floors, self.sample_ms, traced, out);
        if self.readouts.posted.is_kept() {
            self.drawing
                .after_tick(&report, self.trace, &self.readouts.posted);
        }
        let sent = VirtualTime(report.ms * MS);
        self.console(sent, false, out);
        out.extend(
            self.engine
                .take_link_log()
                .into_iter()
                .map(|line| Happening::at(sent, Event::Log(format!("LINK {line}")))),
        );
        let ms = self.engine.ms();
        Ok(Advanced {
            now: ms * tick::PER_MS,
            show: ms % self.sample_ms == 0 || ms % POSE_MS == 0,
            refused: None,
        })
    }

    fn input(
        &mut self,
        input: &Input,
        ending: bool,
        _out: &mut Vec<Happening>,
    ) -> Result<Option<u64>, InputError> {
        // Nothing an input does here fails the robot: it is taken or refused.
        let mut take = || -> Result<Option<u64>, Error> {
            match input {
                Input::Button { id, hold } if !ending => {
                    self.press(id, tick::from_ns(hold.0)).map(Some)
                }
                Input::Fault(spec) => {
                    let (lanes, floors) = (self.engine.lanes(), self.engine.floors());
                    let change = crate::physics::disturbances::Disturbance::from_spec(
                        spec, ending, &lanes, &floors,
                    )?;
                    self.engine.disturb(change)?;
                    let lasts = spec.duration.filter(|_| !ending);
                    let step = tick::PER_MS;
                    Ok(lasts.map(|d| {
                        self.engine.ms() * step
                            + tick::from_ns(d.0).next_multiple_of(step).max(step)
                    }))
                }
                _ => Err(Error::fault("only buttons and faults")),
            }
        };
        take().map_err(|e| InputError::refused(e.to_string()))
    }

    fn observe(&self) -> Observed {
        let ms = self.engine.ms();
        let link = self
            .engine
            .link_stats()
            .into_iter()
            .map(|(name, value)| (name, value as f64));
        let board = self
            .engine
            .board_signals()
            .into_iter()
            .map(|(name, _, value)| (name.to_string(), value));
        let profile = self.engine.profile();
        Observed {
            observation: Observation {
                clock: clock(ms, &self.processors),
                scene: self.scene.clone(),
                truth: Self::truth(ms, self.engine.pose(), self.engine.z_roll_pitch()),
                sensors: self.sensors(VirtualTime(ms * MS)),
                actuators: vec![
                    ActuatorState {
                        channel: ChannelId("wheel.left.duty".into()),
                        duty: self.duty[0],
                    },
                    ActuatorState {
                        channel: ChannelId("wheel.right.duty".into()),
                        duty: self.duty[1],
                    },
                ],
                estimate: EstimateState::Unavailable {
                    detail: "a firmware library reports no estimate".into(),
                },
            },
            signals: link.chain(board).collect(),
            counters: vec![
                ("ticks".into(), profile.ticks),
                ("physics_steps".into(), profile.steps),
                ("physics_requests".into(), profile.requests),
                ("rays".into(), profile.rays),
                (
                    "host_ns.libraries".into(),
                    profile.libraries.as_nanos() as u64,
                ),
                ("host_ns.physics".into(), profile.physics.as_nanos() as u64),
                ("host_ns.lidar".into(), profile.lidar.as_nanos() as u64),
            ],
        }
    }

    fn trace(&mut self, on: bool) {
        self.trace = on;
    }

    fn inspect(&mut self, _slot: &SlotId, _what: Inspect) -> Result<Inspected, Error> {
        Err(Error::fault("no processor is emulated"))
    }

    fn finish(&mut self, out: &mut Vec<Happening>) -> Result<(), Error> {
        let at = VirtualTime(self.engine.ms() * MS);
        self.console(at, true, out);
        self.engine.keep_storage()
    }
}
