// SPDX-License-Identifier: Apache-2.0
//! One run of the engine as an app has it: starting it, commanding it, and what
//! the views draw, taken from what its reader has read since the last take.
use crate::chip_id;
use crate::point_cloud::PointCloud;
use crate::{
    board::Board,
    catalog,
    channels::Source,
    choices,
    consoles::Consoles,
    electrical::Power,
    engine_inputs,
    engine_run::{Command, EngineRun, Update},
    err,
    geometry::{self, Geometry},
    map::RobotMap,
    mcu_live,
    mcu_readouts::KEY_HOLD,
    motion::Motion,
    next_session::Settings,
    opening::{Moment, Starting},
    parts::{Item, PanelKey, Parts, Removable},
    reading::{self, Inbox, News, Watch},
    recording::Capture,
    reference::Reference,
    scene::Scene,
    scene_view::{SceneView, MAP_OVER_REFERENCE},
    strings as s, text,
    transfers::Transfers,
    Result, HZ,
};
use std::path::PathBuf;
use std::{collections::BTreeMap, sync::Arc};
use sweepersim_engine::{
    host::{
        AppSession, LiveRow, McuRow, ProgressRow, RayRow, TruthRow, ValueRow, CHANNEL_NAMES,
        MARK_FAILED, MARK_LOSS, MARK_PAUSED, MARK_RUNNING, MARK_STOPPED, MCU_HALTED, PROGRESS_GAP,
        PROGRESS_LAGGING, PROGRESS_SPEED, SIGNAL_NAMES,
    },
    session::{Controls, Input, Milestone, Pace, VirtualDuration},
};

/// How long the MCU alone runs between two tellings of its state.
const BENCH_SAMPLE: VirtualDuration = VirtualDuration(20_000_000);

/// How often each of what a run tells whole has been replaced, so that a view
/// sees by a number whether it has to draw or copy it again.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Revisions {
    pub trail: u64,
    pub scan: u64,
    pub soft: u64,
    pub live: u64,
    pub counters: u64,
    /// The counters and what is said beside them, [`Session::core`].
    pub core: u64,
    pub registers: u64,
}

pub struct Session {
    engine: EngineRun,
    news: Inbox,
    /// The reader has ended: every row is in.
    read_out: bool,
    /// What the run came to, once the control thread has said.
    ending: Option<Option<String>>,
    pub config: Settings,
    /// What of the window this run has.
    pub parts: Parts,
    pub(crate) capture: Capture,
    pub geometry: Geometry,
    /// The names of the robot's board.
    pub board: Board,
    pub scene: Scene,
    pub reference: Reference,
    /// What the firmware is given and commands, and where the robot stands.
    pub live: LiveRow,
    /// The engine's own live row, which an MCU alone tells besides its row.
    sensed: Option<LiveRow>,
    pub(crate) truth: TruthRow,
    pub motion: Motion,
    /// The triangles of the soft bodies, each a kind and three corners.
    pub soft: Vec<[f32; 10]>,
    pub map: RobotMap,
    pub(crate) power: Power,
    pub(crate) consoles: Consoles,
    pub(crate) transfers: Transfers,
    /// The newest sample of every bearing of the scanner.
    pub rays: Vec<RayRow>,
    /// Where the light has ended since the start, while the view shows it.
    pub cloud: PointCloud,
    pub trail: Vec<[f64; 2]>,
    pub revisions: Revisions,
    /// The names that rows give by number: signals, channels.
    names: [Vec<String>; 2],
    /// Physics samples, and rows of everything else told, that were lost.
    pub(crate) samples_lost: u64,
    pub(crate) events_lost: u64,
    /// What the engine and the chips count, and how the run stands.
    pub core: BTreeMap<String, String>,
    counters: Vec<ValueRow>,
    pub(crate) progress: ProgressRow,
    /// The lamp's brightness, percent.
    pub(crate) led: Option<f64>,
    /// The MCU's chip and core and the Linux chip, as the description names them.
    pub(crate) mcu_chip: catalog::Processor,
    pub(crate) linux_chip: Option<String>,
    /// Whether the processor is emulated, in a run that could also have
    /// virtualised it.
    pub(crate) emulated: Option<bool>,
    /// The MCU alone and its registers.
    pub(crate) mcu: McuRow,
    pub(crate) registers: Vec<ValueRow>,
    /// The sentence of the last refused command, gone once another succeeds.
    refused: String,
    /// Whether the run is asked for the MCU's transfers.
    tracing: bool,
    /// The run has gone on once.
    begun: bool,
    /// A has been pressed in this run.
    pub(crate) start_pressed: bool,
    /// What the last click made of it, until the run says otherwise.
    pub paused: bool,
    /// Pauses and resumes not yet answered, and how many marks the run had
    /// told by the last answer: a mark from before it says nothing of now.
    turns: u32,
    turned: u64,
    pub stopping: bool,
    pub status: Option<i32>,
    pub error: String,
    /// The fault the user ended: the ending run's telling of it is not shown.
    dismissed: String,
    /// A step of the MCU alone has been asked and not yet taken.
    pub stepping: bool,
    /// Steps of firmware libraries that are under way.
    under_way: u32,
    /// The virtual time the last step of a run of libraries came to.
    stepped_to: u64,
    /// The MCU alone runs until a reply or data byte.
    pub awaiting: bool,
    /// Which removable parts are on, as this run was last told.
    fitted: [bool; 3],
    /// The last drive the run took.
    drove: Option<[f64; 2]>,
    pub speed: f64,
    /// Whether the run takes a speed and a step.
    pub controls: Controls,
}

impl Session {
    /// The station of the scene: its description and `[x, y, yaw]`.
    pub fn station(&self) -> Option<(std::path::PathBuf, [f64; 3])> {
        self.scene.station(&self.config.scene)
    }
    /// Open the run `config` asks for and start it at 1×. It may wait for the
    /// engine, the files and the robot's libraries.
    pub fn start(config: Settings) -> Result<Self> {
        Self::start_beside(config, choices::real_time(), &Starting::default())
    }

    /// As [`start`](Self::start), at the speed at `speed` in the speed list
    /// where the run takes one; `starting` can stop it while it waits.
    pub(crate) fn start_beside(
        config: Settings,
        speed: usize,
        starting: &Starting,
    ) -> Result<Self> {
        let board = config.board();
        let bench = config.bench();
        config.check()?;
        let scene = Scene::read(&config.scene)?;
        let value = config.robot_value();
        let geometry = geometry::read(value)?;
        let robot = catalog::robot(value)?;
        let mut asked = AppSession::config(
            value,
            config.scene.clone(),
            engine_inputs::slots(&config, &robot)?,
        )
        .map_err(|e| e.to_string())?;
        asked.board.map_saving = board && config.map_saving;
        // Said only of a processor that runs its own image and can be run
        // either way: the engine refuses it of any other.
        let virtualisable = robot
            .processors
            .iter()
            .find_map(|p| p.virtualisable)
            .filter(|_| board && !config.linux_image.as_os_str().is_empty());
        if let Some(can) = virtualisable {
            asked.board.cpu = config.cpu.within(can).choice();
        }
        let emulated = virtualisable.map(|can| config.cpu.emulates(can));
        asked.board.chip_id_file = chip_id::for_run(&config, &robot)?;
        if bench {
            asked.recording.signal_interval = Some(BENCH_SAMPLE);
        }
        let host = if board {
            engine_inputs::host()
        } else {
            Default::default()
        };
        let (mut capture, record) = Capture::create(&config)?;
        let run = Arc::new(AppSession::open(asked, host, record).map_err(|e| e.to_string())?);
        let news = reading::start(run.clone(), scene.soft.is_some()).map_err(err)?;
        let cloud = PointCloud::of(run.clone()).map_err(err)?;
        let commands = run.commands();
        let controls = run.controls();
        let consoles = Consoles {
            mcu_channel: run.mcu_console().map(String::from),
            processors: robot.processors.iter().map(|p| p.slot.clone()).collect(),
            ..Consoles::default()
        };
        let chosen = choices::speeds().get(speed).copied();
        let speed = chosen.filter(|_| controls.pace).unwrap_or(1.);
        // Before a Stop can reach the run, which a stopped one would not be.
        capture.record_events(&run)?;
        let beside = run.clone();
        let engine = starting.during(beside, || {
            EngineRun::start(run, |run| {
                if speed != 1. {
                    run.set_pace(pace(speed)).map_err(|e| e.to_string())?;
                }
                if !bench {
                    run.set_trace(true).map_err(|e| e.to_string())?;
                    if board {
                        run.tell_robot_map(Some(2.));
                    }
                }
                starting.reached(Moment::Loading, Some(run));
                run.start().map_err(|e| e.to_string())?;
                // The bench waits at reset.
                if !bench {
                    run.resume().map_err(|e| e.to_string())?;
                }
                Ok(())
            })
        })?;
        starting.reached(Moment::Started, None);
        capture.run_started();
        let of_the_robot = Parts::of(&robot, &config);
        let parts = Parts {
            mcu_console: of_the_robot.mcu_console || consoles.mcu_channel.is_some(),
            commands,
            ..of_the_robot
        };
        let processor = |motion: bool| {
            let mut all = robot.processors.iter();
            all.find(|p| (p.role == "motion") == motion)
        };
        let motion = Motion::of(&geometry);
        let mcu_chip = processor(true).cloned().unwrap_or_default();
        let linux_chip = processor(false).and_then(|p| p.chip.clone());
        Ok(Self {
            engine,
            news,
            read_out: false,
            ending: None,
            fitted: parts
                .removable
                .map(|slot| slot.is_some_and(|s| s.fitted_at_start)),
            parts,
            config,
            capture,
            geometry,
            board: robot.board.clone(),
            scene,
            reference: Reference::default(),
            live: LiveRow::default(),
            sensed: None,
            truth: TruthRow::default(),
            motion,
            soft: Vec::new(),
            map: RobotMap::default(),
            power: Power::default(),
            consoles,
            transfers: Transfers::default(),
            rays: Vec::new(),
            cloud,
            trail: Vec::new(),
            revisions: Revisions::default(),
            names: Default::default(),
            samples_lost: 0,
            events_lost: 0,
            core: BTreeMap::new(),
            counters: Vec::new(),
            progress: ProgressRow::default(),
            led: None,
            mcu_chip,
            linux_chip,
            emulated,
            mcu: McuRow::default(),
            registers: Vec::new(),
            refused: String::new(),
            tracing: true,
            begun: false,
            start_pressed: false,
            paused: bench,
            turns: 0,
            turned: 0,
            stopping: false,
            status: None,
            error: String::new(),
            dismissed: String::new(),
            stepping: false,
            under_way: 0,
            stepped_to: 0,
            awaiting: false,
            drove: None,
            speed,
            controls,
        })
    }

    /// The run's newest true place, for another thread to ask for.
    pub fn watch(&self) -> Watch {
        self.news.watch()
    }

    /// The scanner has given samples, not only the preview of a turn.
    pub fn has_scanned(&self) -> bool {
        self.rays.iter().any(|ray| ray.preview == 0)
    }

    pub fn running(&self) -> bool {
        self.status.is_none()
    }

    /// The run goes on and has not been asked to end.
    pub(crate) fn takes_commands(&self) -> bool {
        self.running() && !self.stopping
    }

    /// The MCU's tick the run has reached.
    pub fn ticks(&self) -> u64 {
        crate::ticks(self.live.ns)
    }

    /// Transfers of the channel `source` since the start.
    pub fn transferred(&self, source: Source) -> u64 {
        self.transfers.counts[source as usize]
    }

    /// Record the MCU's transfers only while a view that draws them is on
    /// screen, or while the user records the run. Call with what the frontend
    /// shows; a bench always records.
    pub fn set_tracing(&mut self, on_screen: bool) {
        let on = on_screen || !self.config.record.as_os_str().is_empty();
        if self.config.bench() || on == self.tracing {
            return;
        }
        if self.send(Command::Trace(on)) {
            let now = self.ticks().max(self.transfers.newest());
            self.transfers.mark_tracing(on, now);
            self.tracing = on;
        }
    }

    /// Hand `command` to the run; false once it is to end.
    fn send(&mut self, command: Command) -> bool {
        if !self.takes_commands() {
            return false;
        }
        self.stopping = matches!(command, Command::Stop);
        self.turns += u32::from(matches!(command, Command::Pause | Command::Resume));
        self.engine.send(command);
        true
    }

    pub fn toggle(&mut self) {
        // A halted chip does not go on; Reset starts it again.
        if self.mcu.flags & MCU_HALTED != 0 {
            return;
        }
        let pause = !self.paused;
        if self.config.bench() {
            self.awaiting = false;
        }
        let command = if pause {
            Command::Pause
        } else {
            Command::Resume
        };
        if self.send(command) {
            self.paused = pause;
        }
    }

    pub fn advance(&mut self, ticks: u64) {
        if !self.controls.step {
            return;
        }
        if !self.paused && self.send(Command::Pause) {
            self.paused = true;
        }
        if !self.config.bench() {
            if self.send(Command::Step(choices::run_step())) {
                self.under_way += 1;
            }
            return;
        }
        self.paused = true;
        self.awaiting = false;
        if !self.stepping {
            let length = VirtualDuration(ticks * 1_000 / (HZ as u64 / 1_000_000));
            self.stepping = self.send(Command::Step(length));
        }
    }

    pub fn key(&mut self, key: PanelKey) {
        if self.config.bench() || !self.keys_act() {
            return;
        }
        if !self.parts.keys[key as usize] {
            return;
        }
        self.start_pressed |= key == PanelKey::Start;
        self.send(Command::Input(Input::Button {
            id: key.button().into(),
            hold: KEY_HOLD,
        }));
    }

    /// Give the robot one of [`Parts::commands`], as its phone app would.
    pub fn command(&mut self, id: &str) {
        if !self.keys_act() {
            return;
        }
        self.send(Command::Input(Input::Command { id: id.into() }));
    }

    /// The robot's removable parts, in the order of [`Removable::ALL`].
    pub fn removable(&self) -> [Option<Item>; 3] {
        Removable::ALL.map(|part| {
            let slot = self.parts.removable[part as usize]?;
            Some(Item {
                part,
                fitted: self.fitted[part as usize],
                enabled: slot.settable && self.takes_commands(),
            })
        })
    }

    /// Which removable parts are on, in the order of [`Removable::ALL`].
    pub fn fitted(&self) -> [bool; 3] {
        self.fitted
    }

    /// Put `part` on the robot or take it off, as a hand would.
    pub fn fit(&mut self, part: Removable, fitted: bool) {
        let settable = self.parts.removable[part as usize].is_some_and(|slot| slot.settable);
        if settable && self.send(Command::Input(Input::fit(part, fitted))) {
            self.fitted[part as usize] = fitted;
        }
    }

    /// Whether the Linux console shows a field to type into; the bench has one
    /// with nothing behind it.
    pub fn shows_input(&self) -> bool {
        self.parts.console_input || self.config.bench()
    }

    /// The field takes what is typed only while Linux is running.
    pub fn takes_input(&self) -> bool {
        self.parts.console_input && self.takes_commands() && !self.paused
    }

    /// The file of the run's events; the MCU alone has none.
    pub fn log_file(&self) -> Option<PathBuf> {
        self.capture.events_path()
    }

    pub fn console_title(&self, linux: bool) -> String {
        match (linux, self.config.board(), self.config.bench()) {
            (true, false, false) => s::panel_firmware_console(),
            (true, ..) => s::panel_linux_console(),
            (false, true, _) => s::panel_mcu_console(),
            (false, ..) => s::term_mcu(),
        }
    }

    pub fn uart(&mut self, text: &str) {
        if self.takes_input() {
            self.send(Command::Type(format!("{text}\r").into_bytes()));
        }
    }

    /// Take what the run has told since the last call. Never waits.
    pub fn poll(&mut self) {
        // Asked for after the end too.
        self.cloud.take();
        if self.status.is_some() {
            return;
        }
        let (news, read_out) = self.news.take();
        // The answers are taken after the news, so that whatever was answered
        // before a row of it was told is known when the row is read.
        self.take_updates();
        self.take(news);
        self.read_out = read_out;
        self.finish();
        self.live.ns = self.live.ns.max(self.stepped_to);
        if self
            .config
            .start_at
            .is_some_and(|t| self.live.sequence > 0 && self.ticks() as f64 >= t * HZ)
        {
            self.config.start_at = None;
            self.key(PanelKey::Start);
        }
    }

    fn take_updates(&mut self) {
        while let Ok(update) = self.engine.updates.try_recv() {
            match update {
                Update::Refused(why) => {
                    self.refused.clone_from(&why);
                    self.error = why;
                }
                Update::Done => self.clear_refusal(),
                Update::Drove(drive) => self.drove = Some(drive),
                Update::Stepped(ns) => {
                    self.stepping = false;
                    if !self.config.bench() {
                        self.under_way = self.under_way.saturating_sub(1);
                        self.stepped_to = ns;
                    }
                }
                Update::Turned {
                    pause,
                    marks,
                    refused,
                } => {
                    self.turns = self.turns.saturating_sub(1);
                    self.turned = marks;
                    // The run is as it was before what it refused.
                    if refused && self.turns == 0 {
                        self.paused = !pause;
                    }
                }
                Update::Reached => {
                    self.awaiting = false;
                    self.paused = true;
                }
                Update::Ended(why) => self.ending = Some(why),
            }
        }
    }

    /// The run is over once its end is known and everything of it was taken.
    fn finish(&mut self) {
        if let Some(why) = self.ending.clone().filter(|_| self.read_out) {
            self.status = Some(i32::from(why.is_some()));
            if let Some(why) = why.filter(|_| self.error.is_empty()) {
                self.error = why;
            }
        }
        if self.error == self.dismissed {
            self.error.clear();
        }
    }

    fn clear_refusal(&mut self) {
        let refused = std::mem::take(&mut self.refused);
        if !refused.is_empty() && self.error == refused {
            self.error.clear();
        }
    }

    fn take(&mut self, news: News) {
        for row in &news.names {
            let list = &mut self.names[(row.list == CHANNEL_NAMES) as usize];
            let id = row.id as usize;
            if list.len() <= id {
                list.resize(id + 1, String::new());
            }
            list[id] = text(&row.name).into_owned();
        }
        let channels = &self.names[CHANNEL_NAMES as usize];
        // Silence must not stand for loss: the analyzer shows what is missing.
        for &(from, to) in &news.unrecorded {
            self.transfers.lost(crate::ticks(from), crate::ticks(to));
        }
        self.transfers.take(&news.pins, channels);
        // The MCU alone tells its terminal byte by byte, a prompt included;
        // the console rows of the others are its lines.
        if self.config.bench() {
            self.consoles.take_bytes(&news.pins, channels);
        } else {
            self.consoles.take(&news.console, channels);
        }
        self.samples_lost += news.samples_lost;
        self.events_lost += news.events_lost;
        let first = news.marks_end.saturating_sub(news.marks.len() as u64);
        for (at, mark) in (first..).zip(&news.marks) {
            let current = self.turns == 0 && at >= self.turned;
            match mark.kind {
                MARK_RUNNING if !self.config.bench() => {
                    self.begun = true;
                    // A step's own mark may come after the step was told to be
                    // over: it is older than where the step came to.
                    if current && self.under_way == 0 && mark.ns >= self.stepped_to {
                        self.paused = false;
                    }
                }
                MARK_PAUSED if !self.config.bench() && self.begun && current => self.paused = true,
                MARK_STOPPED | MARK_FAILED => {
                    self.send(Command::Stop);
                }
                // What the engine itself lost, shown with what the reader did.
                MARK_LOSS => self.events_lost += mark.value as u64,
                _ => {}
            }
        }
        for row in &news.signals {
            if self.names[SIGNAL_NAMES as usize]
                .get(row.signal as usize)
                .is_some_and(|n| n.ends_with(".led.pwm_pct"))
            {
                self.led = Some(row.value);
            }
        }
        self.motion.take(&news.physics);
        if let Some(trail) = news.trail {
            self.trail = trail;
            self.revisions.trail += 1;
        }
        if let Some(rays) = news.scan {
            self.rays = rays;
            self.revisions.scan += 1;
        }
        self.map.take(news.map, news.path);
        if let Some(soft) = news.soft {
            self.soft = soft;
            self.revisions.soft += 1;
        }
        for t in news.truth {
            self.motion
                .observe(seconds(t.ns), t.pose, [t.floor_z + t.z, t.roll, t.pitch]);
            self.truth = t;
        }
        let bench = self.config.bench();
        if let Some(live) = news.live {
            if bench {
                self.sensed = Some(live);
            } else {
                self.live = live;
                self.revisions.live += 1;
            }
        }
        let bench_moved = news.mcu.is_some() && bench;
        if let Some(mcu) = news.mcu {
            self.take_mcu(mcu);
        }
        if bench && (bench_moved || news.live.is_some()) {
            self.live = mcu_live::live_row(&self.mcu, self.sensed.as_ref());
            self.revisions.live += 1;
        }
        if let Some(registers) = news.registers {
            self.registers = registers;
            self.revisions.registers += 1;
        }
        if bench {
            self.live.rays = self.rays.len() as u64;
            if bench_moved {
                self.motion
                    .observe(seconds(self.live.ns), self.live.pose, [0.; 3]);
            }
        }
        if let Some(counters) = news.counters {
            self.counters = counters;
            self.revisions.counters += 1;
        }
        if let Some(progress) = news.progress {
            self.progress = progress;
        }
        let core = self.counted();
        if core != self.core {
            self.core = core;
            self.revisions.core += 1;
        }
    }

    /// The state of an MCU alone. A row tells why the chip halted, and the
    /// first one why the robot could not be put into its scene. A command's
    /// refusal is told by its answer alone: the row that says it too may be read
    /// after the next command has succeeded.
    fn take_mcu(&mut self, row: McuRow) {
        let halted = row.flags & MCU_HALTED != 0;
        let tells = if halted {
            self.mcu.flags & MCU_HALTED == 0
        } else {
            // No row has been taken yet.
            self.mcu.tick_hz == 0
        };
        let why = text(&row.why);
        if tells && !why.is_empty() {
            self.error = why.into_owned();
            if !halted {
                self.refused.clone_from(&self.error);
            }
        }
        self.mcu = row;
        self.paused |= halted;
    }

    /// The counters of a board, and what its drawings say beside them.
    fn counted(&self) -> BTreeMap<String, String> {
        let mut core = BTreeMap::new();
        if self.config.board() {
            for row in &self.counters {
                core.insert(text(&row.name).into_owned(), row.value.to_string());
            }
        }
        let gap = (self.progress.flags & PROGRESS_GAP != 0).then_some((
            self.progress.gap_ms,
            self.progress.flags & PROGRESS_LAGGING != 0,
        ));
        crate::sync::counted(&mut core, gap, self.led);
        core
    }

    /// The speed the run reaches, once the engine knows it.
    pub fn reached(&self) -> Option<f64> {
        (self.progress.flags & PROGRESS_SPEED != 0).then_some(self.progress.speed)
    }

    pub fn stop(&mut self) {
        if !self.error.is_empty() {
            self.dismissed = std::mem::take(&mut self.error);
        }
        self.send(Command::Stop);
    }

    pub fn set_speed(&mut self, index: usize) {
        if let Some(&v) = choices::speeds().get(index) {
            if self.controls.pace && self.speed != v {
                self.speed = v;
                self.progress.flags &= !PROGRESS_SPEED;
                self.send(Command::Pace(pace(v)));
            }
        }
    }

    pub fn refresh_view(&mut self, f: SceneView, tick: u64) {
        if self.parts.map_mode(f.map) == MAP_OVER_REFERENCE {
            self.request_reference()
        }
        if f.main_brush || f.side_brush {
            self.motion.coverage(tick)
        }
        self.cloud.show(f.cloud);
    }

    pub fn place(&mut self, x: f64, y: f64, yaw: f64) {
        if self.paused && self.config.bench() {
            self.send(Command::Input(Input::place(x, y, yaw)));
            self.trail.clear();
            self.revisions.trail += 1;
            self.motion.clear_coverage();
        }
    }

    /// Check only a finished session, without reading the whole recording into RAM.
    pub fn verify_recording(&mut self, require_compasses: bool) -> Result<()> {
        if self.running() || self.status != Some(0) {
            return Err(s::fault_incomplete_session());
        }
        self.capture.verify()?;
        if require_compasses {
            self.power.finish(&self.capture.path).map_err(err)?;
        }
        Ok(())
    }

    /// Follow the electrical channels of the recording, without waiting. A
    /// recording that cannot be followed becomes the run's fault.
    pub fn electrical(&mut self) {
        if !self.capture.power {
            return;
        }
        if let Err(why) = self.power.follow(&self.capture.path) {
            if self.error.is_empty() {
                self.error = why.to_string();
            }
        }
    }

    /// Whether the run has taken this setpoint last.
    pub fn drive_confirmed(&self, v: f64, yaw: f64) -> bool {
        self.drove
            .is_some_and(|[x, w]| (x - v / 1000.).abs() < 1e-5 && (w - yaw).abs() < 1e-5)
    }

    /// The pose of the MCU alone is changed while it is paused.
    pub fn pause_for_pose(&mut self) {
        if self.config.bench() {
            if !self.paused {
                self.send(Command::Pause);
            }
            self.paused = true;
            self.awaiting = false;
        }
    }

    /// The most a setpoint of the bench may ask for: mm/s and rad/s.
    pub fn drive_range(&self) -> (f64, f64) {
        self.geometry
            .drive_limits
            .map_or((300., 1.5), |[v, w]| (v * 1000., w))
    }

    /// The bench's setpoints, held to the robot's limits. A paused bench
    /// starts, since nothing moves otherwise.
    pub fn drive(&mut self, forward_mm_s: f64, yaw_rad_s: f64, brake: bool) {
        if !self.config.bench()
            || !self.running()
            || !forward_mm_s.is_finite()
            || !yaw_rad_s.is_finite()
        {
            return;
        }
        self.awaiting = false;
        let [v, w] = self.geometry.drive_limits.unwrap_or([f64::INFINITY; 2]);
        let (forward, yaw) = if brake {
            (0., 0.)
        } else {
            ((forward_mm_s / 1000.).clamp(-v, v), yaw_rad_s.clamp(-w, w))
        };
        self.send(Command::Input(Input::Drive {
            forward_m_s: forward,
            yaw_rad_s: yaw,
        }));
        if !brake && self.paused && (forward != 0. || yaw != 0.) {
            self.paused = false;
            self.send(Command::Resume);
        }
    }

    pub fn until_next(&mut self, version: bool) {
        if !self.config.bench() {
            return;
        }
        let milestone = if version {
            Milestone::McuReply
        } else {
            Milestone::ImuRead
        };
        if self.send(Command::RunUntil(milestone)) {
            self.awaiting = true;
            self.paused = false;
        }
    }

    pub fn console(&self, linux: bool) -> String {
        let console = if linux {
            &self.consoles.linux
        } else {
            &self.consoles.mcu
        };
        if !console.is_empty() {
            return console.lines().collect::<Vec<_>>().join("\n");
        }
        match (linux, self.config.board()) {
            (true, true) => s::console_waiting_linux(),
            (true, false) if self.config.bench() => s::console_linux_inactive(),
            (true, false) => s::console_firmware_silent(),
            (false, _) if self.consoles.mcu_channel.is_none() => s::console_no_mcu_console(),
            (false, _) => s::console_waiting(),
        }
        .into()
    }
}

impl Drop for Session {
    fn drop(&mut self) {
        self.send(Command::Stop);
    }
}

/// The engine's pace for the speed `v` of the speed list.
fn pace(v: f64) -> Pace {
    match std::num::NonZeroU64::new((v * 1000.).round() as u64) {
        Some(thousandths) if v != 1. => Pace::Factor(thousandths),
        _ => Pace::RealTime,
    }
}

fn seconds(ns: u64) -> f64 {
    ns as f64 / 1e9
}

mod held;
#[cfg(test)]
mod tests;
