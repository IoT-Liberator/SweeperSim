// SPDX-License-Identifier: Apache-2.0
//! The S50's MCU alone: the chip, the body and, where the Linux processor would
//! be, a stand-in on the serial link. A session drives it by time.

use super::{
    capabilities::board_slots,
    events::Reader,
    mcu::{self, McuHalf},
    peripheral_words::peripheral_words,
    BUTTONS,
};
use crate::{
    host::{
        processor_number, McuRow, ReportRow, ValueRow, MCU_HALTED, MCU_MOVES, MCU_READY,
        MCU_VERSION,
    },
    library_runner::names::changed,
    observe::readouts::Readouts,
    physics::disturbances::Disturbance,
    processor::allwinner_r16::AP_CLOCK,
    processor::{Inspect, Inspected, Processor},
    robot_classes::roborock_s50::linux::{McuLines, Report},
    robot_classes::{
        Advanced, ClassOptions, Happening, InputError, Observed, Processors, RunningRobot, Setup,
    },
    scene::command::SceneSpec,
    session::*,
    tick,
};
use std::{collections::BTreeMap, num::NonZeroU64, sync::Arc};
use sweepersim_error::Error;

pub(super) struct Alone {
    half: McuHalf,
    opts: mcu::Options,
    /// What an app's bench keeps between two looks; none without an app.
    bench: Option<Bench>,
    /// The fault the chip of an app's bench stopped on. The bench stays, with
    /// the chip to be read, and does not run on.
    halted: Option<String>,
    /// The session's name of the slot the chip fills, and the number the rows
    /// give it.
    slot: String,
    processor: u32,
    scene: Arc<SceneState>,
    /// The room a placed robot is put in.
    room: SceneSpec,
    /// What a session hears of the run.
    reader: Reader,
    truth: GroundTruth,
    led: Option<f64>,
    /// Turns a minute of the body's scanner, as last looked at.
    scanner_rpm: Option<f64>,
    tracing: bool,
    sample_ticks: u64,
    next_sample: u64,
    console: McuLines,
    /// When the board's sensor view is next looked at, if it is published, and
    /// its values as last told.
    next_sense: Option<u64>,
    sensed: BTreeMap<std::sync::Arc<str>, f64>,
    /// What an app reads beside the events.
    readouts: Arc<Readouts>,
    /// What the last command was refused for, for an app; the next one that
    /// succeeds clears it.
    refused: Option<String>,
}

/// Each look of an app's bench tells what happened since the one before.
struct Bench {
    /// How many of the chip's events a session has been told.
    told: usize,
    /// The chip's tick at the last look.
    looked: Option<u64>,
    /// Why the robot could not be put into its scene, until a look says it.
    refused: Option<String>,
}

/// Post the motion reports the chip has sent since they were last cleared.
fn post_reports(posted: &crate::host::Posted, half: &McuHalf, processor: u32) {
    let Some(motion) = &half.motion else { return };
    for (tick, report) in &motion.reports {
        let wide = |values: [f32; 3]| values.map(f64::from);
        posted.report(ReportRow {
            ns: tick::ns(*tick),
            ms: report.mcu_ms as u32,
            processor,
            wheels: report.wheels,
            accel: wide(report.accel_xyz),
            gyro: wide(report.gyro_xyz),
            attitude: report.quaternion_xyzw.map(f64::from),
            filtered_counts: f64::from(report.filtered_mean_counts),
        });
    }
}

impl Alone {
    pub(super) fn open(mut setup: Setup) -> Result<Self, Error> {
        let Processors::Images { robot, images, .. } = &setup.processors else {
            return Err(Error::fault("this class runs its processors' images"));
        };
        let robot = robot.clone();
        let [_, slot] = board_slots(&robot);
        let processor = processor_number(&crate::description::lanes(&robot.processors), &slot);
        let image = match images.get(&slot).and_then(SlotImage::artifacts) {
            Some(ImageArtifacts::Raw(path)) => path.clone(),
            _ => return Err(Error::unsupported(crate::robot_classes::RAW_MCU_IMAGE_ONLY)),
        };
        let options = match std::mem::take(&mut setup.options) {
            ClassOptions::EmulatedPair(options) => options,
            ClassOptions::None => Default::default(),
        };
        let board_view = options.board_view;
        let mut bench = setup.readouts.posted.is_kept().then(|| Bench {
            told: 0,
            looked: None,
            refused: None,
        });
        let opts = mcu::Options {
            external: options.without_stand_in,
            image,
            ram_kib: crate::processor::stm32f103::RAM_KIB,
        };
        let mut half = McuHalf::load(&opts, robot)?;
        half.world.standalone = true;
        half.world.publish_to(setup.readouts.clone());
        let scene = &setup.scene;
        half.drive(0.0, 0.0);
        let placed = half.attach_scene(
            (scene.width, scene.height, scene.cell),
            &scene.grid,
            scene.start,
            scene.edge,
            &scene.ground,
        );
        match (placed, &mut bench) {
            (Ok(()), _) => {}
            // An app is told why and keeps the chip, without a scene.
            (Err(refused), Some(bench)) => bench.refused = Some(refused.to_string()),
            (Err(refused), None) => return Err(refused),
        }
        // A look takes the rays; an app's first look keeps them.
        if bench.is_none() {
            half.world.observe(half.ticks);
        }
        if let Some(soc) = setup.battery_soc {
            half.set_battery_soc(soc);
        }
        let [x, y, yaw] = scene.start;
        let truth = GroundTruth {
            at: VirtualTime(0),
            pose: Pose {
                position_m: [x, y, 0.0],
                rpy_rad: [0.0, 0.0, yaw],
            },
            linear_velocity_m_s: None,
            angular_velocity_rad_s: None,
            wheels: Vec::new(),
            contacts: Vec::new(),
        };
        Ok(Self {
            half,
            opts,
            bench,
            halted: None,
            reader: Reader::new(board_slots(setup.robot()), None),
            slot,
            processor,
            scene: setup.scene_state.clone(),
            room: scene.clone(),
            truth,
            led: None,
            scanner_rpm: None,
            tracing: setup.trace,
            sample_ticks: setup.sample_ms.saturating_mul(tick::PER_MS),
            next_sample: 0,
            console: McuLines::default(),
            next_sense: board_view.then_some(0),
            sensed: BTreeMap::new(),
            readouts: setup.readouts.clone(),
            refused: None,
        })
    }

    /// Look at the chip and its body at the present tick for an app; where the
    /// robot stands then, if it moves.
    fn look(&mut self) -> Option<[f64; 3]> {
        let Some(bench) = &mut self.bench else {
            return None;
        };
        let half = &mut self.half;
        let snapshot = half
            .world
            .is_moving()
            .then(|| half.world.snapshot(half.ticks));
        let refused = bench.refused.take();
        if refused.is_some() {
            self.refused.clone_from(&refused);
        }
        if let Some(snapshot) = &snapshot {
            self.scanner_rpm = snapshot.scanner_hz.map(|hz| hz * 60.0);
            if !snapshot.preview.is_empty() {
                self.readouts.posted.preview(&snapshot.preview);
            }
            self.readouts.posted.scan(&snapshot.rays);
        }
        // What no report has told yet: the rows take it now.
        self.readouts.posted.pins(&half.events[bench.told..]);
        post_reports(&self.readouts.posted, half, self.processor);
        bench.looked = Some(half.ticks);
        bench.told = 0;
        half.events.clear();
        half.resets.clear();
        if let Some(m) = &mut half.motion {
            m.reports.clear();
        }
        if half.world.has_room() {
            half.world.clear_scan();
        }
        let pose = snapshot.map(|snapshot| snapshot.scene_pose);
        if let Some([x, y, yaw]) = pose {
            self.truth.pose = Pose {
                position_m: [x, y, 0.0],
                rpy_rad: [0.0, 0.0, yaw],
            };
        }
        pose
    }

    /// Do what `input` asks of the chip and its body; the tick at which a fault
    /// that lasts a time ends.
    fn take(&mut self, input: &Input, ending: bool) -> Result<Option<u64>, InputError> {
        let mut ends = None;
        match input {
            Input::Button { id, hold } if !ending => {
                let key = BUTTONS
                    .iter()
                    .position(|(name, _)| name == id)
                    .ok_or_else(|| InputError::refused("unknown button"))?;
                self.half.press_key(key, hold.0.div_ceil(1_000_000));
            }
            Input::Drive {
                forward_m_s,
                yaw_rad_s,
            } if !self.opts.external => {
                let [v, w] = self.half.robot.drive_limits.unwrap_or([f64::INFINITY; 2]);
                self.half.drive(
                    forward_m_s.clamp(-v, v) as f32,
                    yaw_rad_s.clamp(-w, w) as f32,
                );
            }
            Input::Fault(spec) => match Disturbance::from_spec(spec, ending, &[], &[]) {
                Ok(Disturbance::Place(at)) => self.place(at)?,
                Ok(change @ (Disturbance::Part { .. } | Disturbance::Cap { .. })) => {
                    if let Disturbance::Part { part, .. } = change {
                        if !self.half.robot.has_removable(part) {
                            return Err(InputError::refused(part.absent()));
                        }
                    }
                    self.half.disturb(change);
                    let lasts = spec.duration.filter(|_| !ending);
                    ends = lasts.map(|d| self.half.ticks + tick::at_ns(d.0));
                }
                _ => {
                    return Err(InputError::refused(
                        "the MCU alone can be placed, and its bin and cap switches worked",
                    ))
                }
            },
            Input::Bus { channel, bytes, .. } if channel.0.ends_with(".usart2.rx") => {
                self.half.enqueue(self.half.ticks, bytes.iter().copied());
            }
            Input::Bus { bytes, .. } => {
                let half = &mut self.half;
                let port = half.pinout.service_console;
                half.service
                    .enqueue(&half.chip, port, half.ticks, bytes.clone())
                    .map_err(|e| InputError::refused(e.to_string()))?;
            }
            _ => return Err(InputError::refused("the MCU alone takes no such input")),
        }
        Ok(ends)
    }

    /// Post the chip's state at its present tick.
    fn post_state(&self) {
        let posted = &self.readouts.posted;
        if !posted.is_kept() {
            return;
        }
        let half = &self.half;
        let why = self.halted.as_deref().or(self.refused.as_deref());
        let moves = half.motion.as_ref().zip(half.world.body.as_ref());
        let [x, y, _] = self.truth.pose.position_m;
        let flags = u32::from(moves.is_some()) * MCU_MOVES
            | u32::from(half.ready.is_some()) * MCU_READY
            | u32::from(half.version) * MCU_VERSION
            | u32::from(self.halted.is_some()) * MCU_HALTED;
        let lamp = crate::robot_classes::roborock_s50::wiring::lamps::first_compare_pct(
            &half.chip,
            &half.pinout,
        );
        let lamps =
            crate::robot_classes::roborock_s50::wiring::lamps::high_pct(&half.chip, &half.pinout);
        let mut row = McuRow {
            ns: tick::ns(half.ticks),
            tick: half.ticks,
            replies: half.replies,
            imu_bytes: half.imu_data_bytes(),
            imu_edges: half.imu_edges(),
            link_missed: half.rx_inactive as u64,
            console_missed: half.service.inactive as u64,
            resets: half.reset_count,
            flags,
            hclk_hz: half.chip.mcu.rcc_clocks_hz()[1],
            tick_hz: tick::PER_SECOND as u32,
            processor: self.processor,
            lamp_pct: lamp.unwrap_or(-1.0),
            lamps_pct: lamps.map(|pct| pct.unwrap_or(-1.0)),
            pose: [x, y, self.truth.pose.rpy_rad[2]],
            scanner_rpm: self.scanner_rpm.unwrap_or(-1.0),
            why: crate::host::text(why.unwrap_or_default()),
            ..McuRow::default()
        };
        if let Some((motion, body)) = moves {
            row.command = motion.command.map(f64::from);
            (row.duty, row.rim, row.accel, row.gyro) =
                (body.duty, body.wheels, motion.accel, motion.gyro);
            (row.pulses, row.reports) = (motion.pulses, motion.received);
            row.bumper = motion.inputs.bumper().into();
            row.cliff = motion.inputs.cliff().into();
            row.reported = motion.inputs.reported();
        }
        let mut registers: Vec<ValueRow> = Processor::registers(&half.chip)
            .into_iter()
            .map(|(name, value)| ValueRow::new(name, value))
            .collect();
        registers.push(ValueRow::new(
            "vtor",
            u64::from(half.chip.mcu.periph_read(0xe000_ed08, 4)),
        ));
        for (name, value) in peripheral_words(half, true) {
            registers.extend(value.map(|value| ValueRow::new(&name, u64::from(value))));
        }
        posted.mcu(row, registers);
    }

    /// Stand the robot at `[x, y, yaw]` of its room.
    fn place(&mut self, at: [f64; 3]) -> Result<(), InputError> {
        let room = &self.room;
        let size = (room.width, room.height, room.cell);
        self.half
            .attach_scene(size, &room.grid, at, room.edge, &room.ground)
            .map_err(|e| InputError::refused(e.to_string()))?;
        let [x, y, yaw] = at;
        self.truth.pose = Pose {
            position_m: [x, y, 0.0],
            rpy_rad: [0.0, 0.0, yaw],
        };
        Ok(())
    }

    /// Tell a session what the chip did since the last look.
    fn report(&mut self, out: &mut Vec<Happening>) -> bool {
        let half = &mut self.half;
        let ap_ticks = AP_CLOCK.cycles(half.ticks);
        // An app's bench keeps the events until its next look.
        let rows = match &mut self.bench {
            Some(bench) => {
                let rows = half.events[bench.told..].to_vec();
                bench.told = half.events.len();
                rows
            }
            None => {
                post_reports(&self.readouts.posted, half, self.processor);
                if let Some(m) = &mut half.motion {
                    m.reports.clear();
                }
                std::mem::take(&mut half.events)
            }
        };
        self.readouts.posted.pins(&rows);
        let console = u64::from(half.pinout.service_console.number);
        for &[at, channel, byte, _] in &rows {
            if let Some(text) = (channel == console)
                .then(|| self.console.push(byte as u8))
                .flatten()
            {
                let report = Report::McuConsole { text, at: Some(at) };
                out.extend(self.reader.read(ap_ticks, &report).events);
            }
        }
        if self.tracing && self.readouts.posted.traced_events() && !rows.is_empty() {
            // The chip's ticks are the session's.
            let report = Report::McuEvents {
                rows,
                epochs: Some((0, 0)),
            };
            out.extend(self.reader.read(ap_ticks, &report).events);
        }
        for line in std::mem::take(&mut half.notices) {
            out.extend(self.reader.read(ap_ticks, &Report::McuNotice(line)).events);
        }
        if std::mem::take(&mut half.gave_up) {
            out.push(Happening::at(
                VirtualTime(tick::ns(half.ticks)),
                Event::Log(mcu::UNANSWERED.into()),
            ));
        }
        if self.next_sense.is_some_and(|at| half.ticks >= at) {
            self.next_sense = Some(half.ticks.saturating_add(mcu::SENSE_PERIOD));
            let values = changed(&mut self.sensed, &half.board_signals());
            if !values.is_empty() {
                let report = Report::Sense {
                    mcu_ticks: half.ticks,
                    values,
                    at: Some(half.ticks),
                };
                out.extend(self.reader.read(ap_ticks, &report).events);
            }
        }
        if half.ticks < self.next_sample {
            return false;
        }
        self.next_sample = half.ticks.saturating_add(self.sample_ticks);
        let pose = match self.bench {
            Some(_) => self.look(),
            None => {
                let (pose, _, rays) = half.world.observe(half.ticks);
                self.readouts.posted.scan(&rays);
                if half.world.has_room() {
                    half.world.clear_scan();
                }
                pose
            }
        };
        let half = &mut self.half;
        let at = VirtualTime(tick::ns(half.ticks));
        if let Some([x, y, yaw]) = pose {
            self.truth.at = at;
            self.truth.pose = Pose {
                position_m: [x, y, 0.0],
                rpy_rad: [0.0, 0.0, yaw],
            };
            out.push(Happening::at(at, Event::Truth(self.truth.clone())));
        }
        let pct = crate::robot_classes::roborock_s50::wiring::lamps::first_compare_pct(
            &half.chip,
            &half.pinout,
        );
        if let Some(pct) = pct.filter(|_| pct != self.led) {
            self.led = Some(pct);
            let report = Report::Lamp {
                pct,
                mcu_ticks: half.ticks,
                at: Some(half.ticks),
            };
            out.extend(self.reader.read(ap_ticks, &report).events);
        }
        self.post_state();
        true
    }
}

impl RunningRobot for Alone {
    /// An app's bench counts in ticks, a session in milliseconds.
    fn step(&self) -> u64 {
        match self.bench.is_some() {
            true => 1,
            false => tick::PER_MS,
        }
    }

    fn advance(&mut self, until: u64, out: &mut Vec<Happening>) -> Result<Advanced, Error> {
        let end = until.min((self.half.ticks / tick::PER_MS + 1) * tick::PER_MS);
        while self.halted.is_none() && self.half.ticks < end {
            if let Err(error) = self.half.advance_batch(&self.opts, end) {
                // Only an app's bench outlives its chip.
                if self.bench.is_none() {
                    self.report(out);
                    return Err(error);
                }
                self.halted = Some(error.to_string());
                self.look();
            }
        }
        let show = self.report(out);
        Ok(Advanced {
            now: self.half.ticks,
            show,
            refused: None,
        })
    }

    fn input(
        &mut self,
        input: &Input,
        ending: bool,
        _out: &mut Vec<Happening>,
    ) -> Result<Option<u64>, InputError> {
        let taken = self.take(input, ending);
        self.refused = match &taken {
            Err(InputError::Refused(why)) => Some(why.to_string()),
            _ => None,
        };
        if taken.is_ok() {
            self.look();
        }
        self.post_state();
        taken
    }

    fn count(&self, milestone: Milestone) -> u64 {
        match milestone {
            Milestone::McuReply => self.half.replies,
            Milestone::ImuRead => self.half.imu_data_bytes(),
        }
    }

    fn seek(&mut self, milestone: Milestone) -> u64 {
        if milestone == Milestone::McuReply && self.half.version && !self.opts.external {
            self.half.queue_version(self.half.ticks);
        }
        self.count(milestone)
    }

    fn settle(&mut self, _out: &mut Vec<Happening>) {
        // A halted chip stands at one tick, and says so each time it is asked to run.
        let stands = self.halted.is_some();
        if self
            .bench
            .as_ref()
            .is_some_and(|bench| stands || bench.looked != Some(self.half.ticks))
        {
            self.look();
        }
        self.post_state();
    }

    fn halted(&self) -> bool {
        self.halted.is_some()
    }

    fn trace(&mut self, on: bool) {
        self.tracing = on;
    }

    fn observe(&self) -> Observed {
        let at = VirtualTime(tick::ns(self.half.ticks));
        let domain = |ticks, rate| DomainClock {
            at,
            ticks,
            ticks_per_second: NonZeroU64::new(rate).unwrap(),
        };
        Observed {
            observation: Observation {
                clock: Clock {
                    committed: at,
                    frontier: Frontier::Coherent,
                    slots: [(
                        SlotId(self.slot.clone()),
                        domain(self.half.ticks, tick::PER_SECOND),
                    )]
                    .into(),
                    physics: domain(
                        crate::physics::spans_at(at.0),
                        crate::physics::SPANS_PER_SECOND,
                    ),
                },
                scene: self.scene.clone(),
                truth: self.truth.clone(),
                sensors: Vec::new(),
                actuators: self
                    .led
                    .map(|pct| ActuatorState {
                        channel: ChannelId(format!("{}.tim2.ch3", self.slot)),
                        duty: pct / 100.0,
                    })
                    .into_iter()
                    .collect(),
                estimate: EstimateState::Unavailable {
                    detail: "nothing here estimates".into(),
                },
            },
            signals: Vec::new(),
            counters: Vec::new(),
        }
    }

    fn inspect(&mut self, slot: &SlotId, what: Inspect) -> Result<Inspected, Error> {
        if slot.0 != self.slot {
            return Err(Error::fault(format!(
                "the processor in slot {} cannot be inspected",
                slot.0
            )));
        }
        let registers = matches!(what, Inspect::Registers);
        let mut seen = mcu::thread::inspect(&self.half.chip, what)?;
        // Beside the core's registers, those of the serial ports and the SPI.
        if let (true, Inspected::Registers(values)) = (registers, &mut seen) {
            let ports = peripheral_words(&self.half, true);
            values.extend(
                ports
                    .into_iter()
                    .filter_map(|(name, value)| Some((name, u64::from(value?)))),
            );
        }
        Ok(seen)
    }

    fn finish(&mut self, _out: &mut Vec<Happening>) -> Result<(), Error> {
        Ok(())
    }
}
