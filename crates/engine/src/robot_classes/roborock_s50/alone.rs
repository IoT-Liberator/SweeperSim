// SPDX-License-Identifier: Apache-2.0
//! The S50's MCU alone: the chip, the body and, where the Linux processor would
//! be, a stand-in on the serial link. A session drives it by time. The lines of
//! the bench protocol ([`crate::bench::line_protocol`]) drive it by ticks,
//! change the scene and the switches as they go and read the chip back.

use super::{
    events::Reader,
    mcu::{self, McuHalf},
    options::{Bench, Desk},
    BUTTONS,
};
use crate::{
    host::{McuRow, ReportRow, ValueRow, MCU_HALTED, MCU_MOVES, MCU_READY, MCU_VERSION},
    observe::readouts::Readouts,
    bench::line_protocol::{self, Command},
    processor::{Inspect, Inspected, Processor},
    robot_classes::{Advanced, ClassOptions, Happening, InputError, Observed, Processors, Robot, Setup},
    library_runner::{engine::SceneSpec, names::changed},
    physics::disturbances::Disturbance,
    robot_classes::roborock_s50::linux::{McuLines, Report},
    processor::allwinner_r16::AP_CLOCK,
    session::*,
    tick,
};
use std::{collections::{BTreeMap, VecDeque}, io::Write, num::NonZeroU64, sync::Arc};

pub(super) struct Alone {
    half: McuHalf,
    opts: mcu::Options,
    lines: Option<Lines>,
    state: Option<StateText>,
    /// The fault the chip of an app's bench stopped on. The bench stays, with
    /// the chip to be read, and does not run on.
    halted: Option<String>,
    /// The session's name of the slot the chip fills.
    slot: String,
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

/// The chip's state for an app, a line of JSON at each sample, pause and input,
/// in the form of the bench protocol's replies. Each tells what happened since
/// the line before it.
struct StateText {
    out: Box<dyn Write + Send>,
    /// How many of the chip's events a session has been told.
    told: usize,
    /// The chip's tick at the last line.
    written: Option<u64>,
    /// Why the robot could not be put into its scene, until a line says it.
    refused: Option<String>,
}

/// Post the motion reports the chip has sent since they were last cleared.
fn post_reports(posted: &crate::host::Posted, half: &McuHalf) {
    let Some(motion) = &half.motion else { return };
    for (tick, report) in &motion.reports {
        let wide = |values: [f32; 3]| values.map(f64::from);
        posted.report(ReportRow {
            ns: tick::ns(*tick),
            ms: report.mcu_ms as u32,
            reserved: 0,
            wheels: report.wheels,
            accel: wide(report.accel_xyz),
            gyro: wide(report.gyro_xyz),
            attitude: report.quaternion_xyzw.map(f64::from),
            filtered_counts: f64::from(report.filtered_mean_counts),
        });
    }
}

/// What the lines ask and how they are answered.
struct Lines {
    desk: Desk,
    out: Box<dyn Write + Send>,
    /// The chip took its image.
    loaded: bool,
    /// The run stopped on this; the chip stays to be read.
    halted: Option<String>,
    /// Why the last line could not be done.
    refused: Option<String>,
    /// Bytes still to be put on the link, each group at its tick.
    releases: VecDeque<(u64, Vec<u8>)>,
    /// The line asked the chip to run.
    running: bool,
    /// The last line waits for its reply.
    owed: bool,
}

impl Alone {
    pub(super) fn open(mut setup: Setup) -> Result<Self, String> {
        let Processors::Images { robot, images, .. } = &setup.processors else {
            return Err("this class runs its processors' images".into());
        };
        let robot = robot.clone();
        let [_, slot] = crate::host::board_slots(&robot);
        let image = match images.get(&slot).and_then(SlotImage::artifacts) {
            Some(ImageArtifacts::Raw(path)) => path.clone(),
            _ => return Err(crate::robot_classes::RAW_MCU_IMAGE_ONLY.into()),
        };
        let (bench, board_view, state_lines) = match std::mem::take(&mut setup.options) {
            ClassOptions::RoborockS50(options) => (options.bench, options.board_view, options.state_lines),
            ClassOptions::None => (None, false, false),
        };
        let (bench, out) = match bench {
            Some(bench) => (bench, setup.observer.take()),
            None => (Bench::default(), None),
        };
        let mut state = setup.observer.take().filter(|_| state_lines).map(|out| StateText {
            out,
            told: 0,
            written: None,
            refused: None,
        });
        let opts = mcu::Options {
            external: bench.external,
            image,
            ram_kib: bench.ram_kib,
            trace: bench.trace,
            trace_duty: false,
        };
        let (mut half, failed) = match McuHalf::load(&opts, robot.clone()) {
            Ok(half) => (half, None),
            // Lines are still answered, each with the reason.
            Err(error) if bench.desk.is_some() => (McuHalf::for_robot(robot)?, Some(error)),
            Err(error) => return Err(error),
        };
        half.world.standalone = true;
        half.world.publish_to(setup.readouts.clone());
        let lines = bench.desk.zip(out).map(|(desk, out)| Lines {
            desk,
            out,
            loaded: failed.is_none(),
            halted: failed,
            refused: None,
            releases: VecDeque::new(),
            running: false,
            owed: false,
        });
        let scene = &setup.scene;
        match &lines {
            // The lines bring the scene and say when the body moves.
            Some(lines) => {
                if opts.external && lines.loaded {
                    half.drive(0.0, 0.0);
                }
            }
            None => {
                half.drive(0.0, 0.0);
                let placed = half.attach_scene(
                    (scene.width, scene.height, scene.cell),
                    &scene.grid,
                    scene.start,
                    scene.edge,
                    &scene.ground,
                );
                match (placed, &mut state) {
                    (Ok(()), _) => {}
                    // An app is told why and keeps the chip, without a scene.
                    (Err(refused), Some(state)) => state.refused = Some(refused),
                    (Err(refused), None) => return Err(refused),
                }
                // A look takes the rays; an app's first line keeps them.
                if state.is_none() {
                    half.world.observe(half.ticks);
                }
                if let Some(soc) = setup.battery_soc {
                    half.set_battery_soc(soc);
                }
            }
        }
        let [x, y, yaw] = scene.start;
        let truth = GroundTruth {
            at: VirtualTime(0),
            pose: Pose { position_m: [x, y, 0.0], rpy_rad: [0.0, 0.0, yaw] },
            linear_velocity_m_s: None,
            angular_velocity_rad_s: None,
            wheels: Vec::new(),
            contacts: Vec::new(),
        };
        Ok(Self {
            half,
            opts,
            lines,
            state,
            halted: None,
            reader: Reader::new(None, crate::host::board_slots(setup.robot()), None),
            slot,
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

    /// Take up the line that waits at the desk, if one does.
    fn begin(&mut self) {
        let Some(lines) = &mut self.lines else { return };
        let Some(command) = lines.desk.take() else { return };
        let half = &mut self.half;
        // A reply tells what happened since its line.
        half.events.clear();
        half.resets.clear();
        if half.world.has_room() {
            half.world.clear_scan();
        }
        if let Some(m) = &mut half.motion {
            m.reports.clear();
            m.inputs.changes.clear();
        }
        (lines.refused, lines.running, lines.owed) = (None, false, true);
        if lines.halted.is_some() {
            return;
        }
        let external = self.opts.external;
        match command {
            Command::State => {}
            Command::Drive(v, w) if !external => half.drive(v, w),
            Command::Rx(bytes) if external => half.enqueue(half.ticks, bytes),
            Command::ServiceRx(bytes) => {
                let port = half.pinout.service_console;
                lines.refused = half.service.enqueue(&half.chip, port, half.ticks, bytes).err();
            }
            // The scene's placement is where the chassis stands now, also when
            // the user has already driven on the empty plane.
            Command::Lidar(width, height, cell, at, grid, edge, ground) => {
                lines.refused = half.attach_scene((width, height, cell), &grid, at, edge, &ground).err();
            }
            Command::Bin { removed } if half.robot.switches.is_some() => half.set_bin_removed(removed),
            Command::Bin { .. } => lines.refused = Some("robot has no bin switch".into()),
            Command::LdsBumper(ms) => half.press_cap(ms),
            Command::Button(ms) => half.press_key(0, ms),
            Command::Key(index, ms) => half.press_key(index, ms),
            Command::Version if !external => half.queue_version(half.ticks),
            Command::Step(_, None) => lines.running = true,
            // The bytes and the run they begin are one reply.
            Command::Step(_, Some(bytes)) if external => {
                half.enqueue(half.ticks, bytes);
                lines.running = true;
            }
            Command::TimedStep(step) if external => {
                lines.releases = step.releases(half.ticks);
                lines.running = true;
            }
            Command::Refused(why) => lines.refused = Some(why),
            _ => lines.refused = Some(line_protocol::EXPECTED.into()),
        }
    }

    /// Put the bytes that are due on the link.
    fn release(&mut self) {
        let Some(lines) = &mut self.lines else { return };
        while lines.releases.front().is_some_and(|&(at, _)| at <= self.half.ticks) {
            let (_, bytes) = lines.releases.pop_front().expect("one is due");
            self.half.enqueue(self.half.ticks, bytes);
        }
    }

    /// Reply to the line, at the chip's present tick.
    fn reply(&mut self) {
        let Some(lines) = self.lines.as_mut().filter(|lines| lines.owed) else { return };
        (lines.owed, lines.running) = (false, false);
        let half = &mut self.half;
        // A sweep does not wait for the CPU. Flush through the deadline without
        // MCU interrupts or extra steps: the robot is told as it is at this
        // tick, inside the physics span that is under way.
        let snapshot = half.world.is_moving().then(|| {
            let snapshot = half.world.snapshot(half.ticks);
            if let Some(m) = &mut half.motion {
                m.inputs.set_compression(snapshot.compression);
            }
            snapshot
        });
        if std::mem::take(&mut half.gave_up) {
            eprintln!("{}", mcu::UNANSWERED);
        }
        let mut text = String::new();
        let error = lines.halted.as_deref().or(lines.refused.as_deref());
        line_protocol::snapshot(half, lines.loaded, error, snapshot.as_ref(), &mut text);
        if let Err(error) = lines.out.write_all(text.as_bytes()).and_then(|()| lines.out.flush()) {
            lines.desk.fail(error.to_string());
        }
    }

    /// Write a line of the chip's state at its present tick; where the robot
    /// stands then, if it moves.
    fn write_state(&mut self) -> Option<[f64; 3]> {
        let Some(state) = &mut self.state else { return None };
        let half = &mut self.half;
        let snapshot = half.world.is_moving().then(|| {
            let snapshot = half.world.snapshot(half.ticks);
            if let Some(m) = &mut half.motion {
                m.inputs.set_compression(snapshot.compression);
            }
            snapshot
        });
        let refused = state.refused.take();
        if refused.is_some() {
            self.refused.clone_from(&refused);
        }
        let mut text = String::new();
        let error = self.halted.as_deref().or(refused.as_deref());
        line_protocol::snapshot(half, true, error, snapshot.as_ref(), &mut text);
        if let Some(snapshot) = &snapshot {
            self.scanner_rpm = snapshot.scanner_hz.map(|hz| hz * 60.0);
            if !snapshot.preview.is_empty() {
                self.readouts.posted.preview(&snapshot.preview);
            }
            self.readouts.posted.scan(&snapshot.rays);
        }
        // What no look has told yet: the text keeps the events until the next
        // line, the rows take them now.
        self.readouts.posted.pins(&half.events[state.told..], tick::ns);
        post_reports(&self.readouts.posted, half);
        // A reader that is gone takes nothing from the run.
        let _ = state.out.write_all(text.as_bytes());
        state.written = Some(half.ticks);
        state.told = 0;
        half.events.clear();
        half.resets.clear();
        if let Some(m) = &mut half.motion {
            m.reports.clear();
            m.inputs.changes.clear();
        }
        if half.world.has_room() {
            half.world.clear_scan();
        }
        let pose = snapshot.map(|snapshot| snapshot.scene_pose);
        if let Some([x, y, yaw]) = pose {
            self.truth.pose = Pose { position_m: [x, y, 0.0], rpy_rad: [0.0, 0.0, yaw] };
        }
        pose
    }

    /// Do what `input` asks of the chip and its body.
    fn take(&mut self, input: &Input, ending: bool) -> Result<(), InputError> {
        match input {
            Input::Button { id, hold } if !ending => {
                let key = BUTTONS.iter().position(|(name, _)| name == id).ok_or_else(|| InputError::refused("unknown button"))?;
                self.half.press_key(key, hold.0.div_ceil(1_000_000));
            }
            Input::Drive { forward_m_s, yaw_rad_s } => {
                let [v, w] = self.half.robot.drive_limits.unwrap_or([f64::INFINITY; 2]);
                self.half.drive(forward_m_s.clamp(-v, v) as f32, yaw_rad_s.clamp(-w, w) as f32);
            }
            Input::Fault(spec) => match Disturbance::from_spec(spec, ending, &[], &[]) {
                Ok(Disturbance::Place(at)) => self.place(at)?,
                _ => return Err(InputError::refused("the MCU alone can only be placed")),
            },
            Input::Bus { channel, bytes, .. } if channel.0.ends_with(".usart2.rx") => {
                self.half.enqueue(self.half.ticks, bytes.iter().copied());
            }
            Input::Bus { bytes, .. } => {
                let half = &mut self.half;
                let port = half.pinout.service_console;
                half.service.enqueue(&half.chip, port, half.ticks, bytes.clone()).map_err(InputError::refused)?;
            }
            _ => return Err(InputError::refused("the MCU alone takes the panel's buttons, drives, a place and serial bytes")),
        }
        Ok(())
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
        let lamp = crate::s50_wiring::lamps::first_compare_pct(&half.chip, &half.pinout);
        let lamps = crate::s50_wiring::lamps::high_pct(&half.chip, &half.pinout);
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
            reserved: 0,
            lamp_pct: lamp.unwrap_or(-1.0),
            lamps_pct: lamps.map(|pct| pct.unwrap_or(-1.0)),
            pose: [x, y, self.truth.pose.rpy_rad[2]],
            scanner_rpm: self.scanner_rpm.unwrap_or(-1.0),
            why: crate::host::text(why.unwrap_or_default()),
            ..McuRow::default()
        };
        if let Some((motion, body)) = moves {
            row.command = motion.command.map(f64::from);
            (row.duty, row.rim, row.accel, row.gyro) = (body.duty, body.wheels, motion.accel, motion.gyro);
            (row.pulses, row.reports) = (motion.pulses, motion.received);
            row.bumper = motion.inputs.bumper().into();
            row.cliff = motion.inputs.cliff().into();
            row.reported = motion.inputs.reported();
        }
        let mut registers: Vec<ValueRow> = Processor::registers(&half.chip)
            .into_iter()
            .map(|(name, value)| ValueRow::new(name, value))
            .collect();
        let regs = half.chip.mcu.live_regs();
        for (name, at) in [("msp", 20), ("psp", 21), ("basepri", 22)] {
            registers.extend(regs.get(at).map(|&value| ValueRow::new(name, u64::from(value))));
        }
        registers.push(ValueRow::new("vtor", u64::from(half.chip.mcu.periph_read(0xe000_ed08, 4))));
        for (name, value) in line_protocol::peripheral_words(half, true) {
            registers.extend(value.map(|value| ValueRow::new(&name, u64::from(value))));
        }
        posted.mcu(row, registers);
    }

    /// Stand the robot at `[x, y, yaw]` of its room.
    fn place(&mut self, at: [f64; 3]) -> Result<(), InputError> {
        let room = &self.room;
        let size = (room.width, room.height, room.cell);
        self.half.attach_scene(size, &room.grid, at, room.edge, &room.ground).map_err(InputError::refused)?;
        let [x, y, yaw] = at;
        self.truth.pose = Pose { position_m: [x, y, 0.0], rpy_rad: [0.0, 0.0, yaw] };
        Ok(())
    }

    /// Tell a session what the chip did since the last look.
    fn report(&mut self, out: &mut Vec<Happening>) -> bool {
        let half = &mut self.half;
        let ap_ticks = AP_CLOCK.cycles(half.ticks);
        // Where the chip's state is told as lines, they keep the events until
        // the next one.
        let rows = match &mut self.state {
            Some(state) => {
                let rows = half.events[state.told..].to_vec();
                state.told = half.events.len();
                rows
            }
            None => {
                post_reports(&self.readouts.posted, half);
                if let Some(m) = &mut half.motion {
                    m.reports.clear();
                    m.inputs.changes.clear();
                }
                std::mem::take(&mut half.events)
            }
        };
        self.readouts.posted.pins(&rows, tick::ns);
        let console = u64::from(half.pinout.service_console.number);
        for &[at, channel, byte, _] in &rows {
            if let Some(text) = (channel == console).then(|| self.console.push(byte as u8)).flatten() {
                let report = Report::McuConsole { text, at: Some(at) };
                out.extend(self.reader.read(ap_ticks, &report).events);
            }
        }
        if self.tracing && !rows.is_empty() {
            // The chip's ticks are the session's.
            let report = Report::McuEvents { rows, epochs: Some((0, 0)) };
            out.extend(self.reader.read(ap_ticks, &report).events);
        }
        if std::mem::take(&mut half.gave_up) {
            out.push(Happening::at(VirtualTime(tick::ns(half.ticks)), Event::Log(mcu::UNANSWERED.into())));
        }
        if self.next_sense.is_some_and(|at| half.ticks >= at) {
            self.next_sense = Some(half.ticks.saturating_add(mcu::SENSE_PERIOD));
            let values = changed(&mut self.sensed, &half.board_signals());
            if !values.is_empty() {
                let report = Report::Sense { mcu_ticks: half.ticks, values, at: Some(half.ticks) };
                out.extend(self.reader.read(ap_ticks, &report).events);
            }
        }
        if half.ticks < self.next_sample {
            return false;
        }
        self.next_sample = half.ticks.saturating_add(self.sample_ticks);
        let pose = match self.state {
            Some(_) => self.write_state(),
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
            self.truth.pose = Pose { position_m: [x, y, 0.0], rpy_rad: [0.0, 0.0, yaw] };
            out.push(Happening::at(at, Event::Truth(self.truth.clone())));
        }
        let pct = crate::s50_wiring::lamps::first_compare_pct(&half.chip, &half.pinout);
        if let Some(pct) = pct.filter(|_| pct != self.led) {
            self.led = Some(pct);
            let report = Report::Lamp { pct, mcu_ticks: half.ticks, at: Some(half.ticks) };
            out.extend(self.reader.read(ap_ticks, &report).events);
        }
        self.post_state();
        true
    }
}

impl Robot for Alone {
    /// The lines and an app's bench count in ticks, a session in milliseconds.
    fn step(&self) -> u64 {
        match self.lines.is_some() || self.state.is_some() {
            true => 1,
            false => tick::PER_MS,
        }
    }

    fn advance(&mut self, until: u64, out: &mut Vec<Happening>) -> Result<Advanced, String> {
        if self.lines.is_some() {
            self.begin();
            self.release();
            let lines = self.lines.as_mut().expect("lines");
            let mut now = until;
            if lines.running && lines.halted.is_none() {
                let limit = lines.releases.front().map_or(until, |&(at, _)| until.min(at));
                match self.half.advance_batch(&self.opts, limit) {
                    Ok(()) => now = self.half.ticks,
                    Err(error) => lines.halted = Some(error),
                }
            }
            return Ok(Advanced { now, show: false, refused: None });
        }
        let end = until.min((self.half.ticks / tick::PER_MS + 1) * tick::PER_MS);
        while self.halted.is_none() && self.half.ticks < end {
            if let Err(error) = self.half.advance_batch(&self.opts, end) {
                // Only an app's bench outlives its chip.
                if self.state.is_none() {
                    self.report(out);
                    return Err(error);
                }
                self.halted = Some(error);
                self.write_state();
            }
        }
        let show = self.report(out);
        Ok(Advanced { now: self.half.ticks, show, refused: None })
    }

    fn input(&mut self, input: &Input, ending: bool, _out: &mut Vec<Happening>) -> Result<Option<u64>, InputError> {
        let taken = self.take(input, ending);
        self.refused = match &taken {
            Err(InputError::Refused(why)) => Some(why.to_string()),
            _ => None,
        };
        if taken.is_ok() {
            self.write_state();
        }
        self.post_state();
        taken.map(|()| None)
    }

    fn count(&self, milestone: Milestone) -> u64 {
        match milestone {
            Milestone::McuReply => self.half.replies,
            Milestone::ImuRead => self.half.imu_data_bytes(),
        }
    }

    fn seek(&mut self, milestone: Milestone) -> u64 {
        if milestone == Milestone::McuReply && self.half.version {
            self.half.queue_version(self.half.ticks);
        }
        self.count(milestone)
    }

    fn settle(&mut self, _out: &mut Vec<Happening>) {
        self.begin();
        self.release();
        self.reply();
        // A halted chip stands at one tick, and says so each time it is asked to run.
        let stands = self.halted.is_some();
        if self.state.as_ref().is_some_and(|state| stands || state.written != Some(self.half.ticks)) {
            self.write_state();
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
        let domain = |ticks, rate| DomainClock { at, ticks, ticks_per_second: NonZeroU64::new(rate).unwrap() };
        Observed {
            observation: Observation {
                clock: Clock {
                    committed: at,
                    frontier: Frontier::Coherent,
                    slots: [(SlotId(self.slot.clone()), domain(self.half.ticks, tick::PER_SECOND))].into(),
                    physics: domain(at.0 / 2_500_000, 400),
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
                estimate: EstimateState::Unavailable { detail: "nothing here estimates".into() },
            },
            signals: Vec::new(),
            counters: Vec::new(),
        }
    }

    fn inspect(&mut self, slot: &SlotId, what: Inspect) -> Result<Inspected, String> {
        if slot.0 != self.slot {
            return Err(format!("the processor in slot {} cannot be inspected", slot.0));
        }
        let registers = matches!(what, Inspect::Registers);
        let mut seen = mcu::thread::inspect(&self.half.chip, what)?;
        // Beside the core's registers, those of the serial ports and the SPI.
        if let (true, Inspected::Registers(values)) = (registers, &mut seen) {
            let ports = line_protocol::peripheral_words(&self.half, true);
            values.extend(ports.into_iter().filter_map(|(name, value)| Some((name, u64::from(value?)))));
        }
        Ok(seen)
    }

    fn finish(&mut self, _out: &mut Vec<Happening>) -> Result<(), String> {
        Ok(())
    }
}
