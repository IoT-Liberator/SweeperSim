// SPDX-License-Identifier: Apache-2.0
//! One run of the engine as an app has it: starting it, commanding it, and what
//! the views draw, taken from the batches its reader hands on.
use crate::{
    catalog, choices,
    consoles::Consoles,
    electrical::Power,
    engine_run::{Command, EngineRun, Update},
    err,
    geometry::{self, Geometry},
    launch,
    map::RobotMap,
    mcu_live,
    motion::Motion,
    reading::{self, News},
    recording::Capture,
    reference::Reference,
    scene::Scene,
    scene_view::SceneView,
    settings::Settings,
    strings as s, text,
    transfers::Transfers,
    Result, HZ,
};
use std::{
    collections::BTreeMap,
    sync::{
        mpsc::{Receiver, TryRecvError},
        Arc,
    },
};
use sweepersim_engine::{
    host::{
        AppSession, LiveRow, McuRow, ProgressRow, RayRow, TruthRow, ValueRow, CHANNEL_NAMES,
        MARK_FAILED, MARK_KEY, MARK_LOSS, MARK_PAUSED, MARK_RUNNING, MARK_STOPPED, MCU_HALTED,
        PROGRESS_GAP, PROGRESS_LAGGING, PROGRESS_SPEED, SIGNAL_NAMES,
    },
    session::{Input, Milestone, Pace, VirtualDuration},
};

/// How long the MCU alone runs between two tellings of its state.
const BENCH_SAMPLE: VirtualDuration = VirtualDuration(20_000_000);
/// One control tick of firmware libraries.
const TICK: VirtualDuration = VirtualDuration(1_000_000);
/// How long a panel key is held.
const KEY_HOLD: VirtualDuration = VirtualDuration(250_000_000);
/// The most batches one poll takes: the one that waits and the one the reader
/// holds. A reader that keeps up with the drawing thread cannot keep it here.
const BATCHES: usize = 2;

pub struct Session {
    engine: EngineRun,
    news: Receiver<News>,
    /// The reader has ended: every row is in.
    read_out: bool,
    /// What the run came to, once the control thread has said.
    ending: Option<Option<String>>,
    pub config: Settings,
    pub(crate) capture: Capture,
    pub geometry: Geometry,
    pub scene: Scene,
    pub reference: Reference,
    /// What the firmware is given and commands, and where the robot stands.
    pub live: LiveRow,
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
    pub trail: Vec<[f64; 2]>,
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
    led: Option<f64>,
    /// The MCU alone and its registers.
    pub(crate) mcu: McuRow,
    pub(crate) registers: Vec<ValueRow>,
    /// Why the MCU alone last halted or refused, as its row says it.
    why: String,
    /// Whether the run is asked for the MCU's transfers.
    tracing: bool,
    /// The run has gone on once.
    begun: bool,
    pub paused: bool,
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
    /// The last drive the run took.
    drove: Option<[f64; 2]>,
    pub speed: f64,
    pub clean: bool,
}

impl Session {
    /// Open the run `config` asks for and start it. It may wait for the
    /// engine, the files and the robot's libraries.
    pub fn start(config: Settings) -> Result<Self> {
        let board = config.board();
        let bench = config.bench();
        config.check()?;
        let scene = Scene::read(&config.scene)?;
        let value = config.robot_value();
        let geometry = geometry::read(value)?;
        let robot = catalog::robot(value)?;
        let mut asked =
            AppSession::config(value, config.scene.clone(), launch::slots(&config, &robot)?)?;
        asked.board.map_saving = board && config.map_saving;
        if bench {
            asked.recording.signal_interval = Some(BENCH_SAMPLE);
        }
        let host = if board {
            launch::host()
        } else {
            Default::default()
        };
        let (mut capture, record) = Capture::create(&config)?;
        let run = Arc::new(AppSession::open(asked, host, record)?);
        let news = reading::start(run.clone(), scene.soft.is_some()).map_err(err)?;
        let engine = EngineRun::start(run, |run| {
            if !bench {
                run.set_trace(true)?;
                if board {
                    run.tell_robot_map(Some(2.));
                }
            }
            capture.record_events(run)?;
            run.start()?;
            // The bench waits at reset.
            if !bench {
                run.resume()?;
            }
            Ok(())
        })?;
        capture.started = true;
        Ok(Self {
            engine,
            news,
            read_out: false,
            ending: None,
            config,
            capture,
            geometry,
            scene,
            reference: Reference::default(),
            live: LiveRow::default(),
            truth: TruthRow::default(),
            motion: Motion::default(),
            soft: Vec::new(),
            map: RobotMap::default(),
            power: Power::default(),
            consoles: Consoles::default(),
            transfers: Transfers::default(),
            rays: Vec::new(),
            trail: Vec::new(),
            names: Default::default(),
            samples_lost: 0,
            events_lost: 0,
            core: BTreeMap::new(),
            counters: Vec::new(),
            progress: ProgressRow::default(),
            led: None,
            mcu: McuRow::default(),
            registers: Vec::new(),
            why: String::new(),
            tracing: true,
            begun: false,
            paused: bench,
            stopping: false,
            status: None,
            error: String::new(),
            dismissed: String::new(),
            stepping: false,
            under_way: 0,
            stepped_to: 0,
            awaiting: false,
            drove: None,
            speed: 1.,
            clean: false,
        })
    }

    /// The scanner has given samples, not only the preview of a turn.
    pub fn has_scanned(&self) -> bool {
        self.rays.iter().any(|ray| ray.preview == 0)
    }

    pub fn running(&self) -> bool {
        self.status.is_none()
    }

    /// The MCU's tick the run has reached.
    pub fn ticks(&self) -> u64 {
        crate::ticks(self.live.ns)
    }

    /// Transfers of each analyzer channel since the start.
    pub fn counts(&self) -> &[u64] {
        &self.transfers.counts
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
        if self.stopping || self.status.is_some() {
            return false;
        }
        self.stopping = matches!(command, Command::Stop);
        self.engine.send(command);
        true
    }

    pub fn toggle(&mut self) {
        // A run's marks say whether it is paused; the bench's do not.
        let pause = !self.paused;
        if self.config.bench() {
            self.awaiting = false;
            self.paused = pause;
        }
        self.send(if pause {
            Command::Pause
        } else {
            Command::Resume
        });
    }

    pub fn advance(&mut self, ticks: u64) {
        if self.config.board() {
            return;
        }
        if !self.paused {
            self.send(Command::Pause);
        }
        if !self.config.bench() {
            if self.send(Command::Step(TICK)) {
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

    pub fn key(&mut self, key: char) {
        if self.config.bench() {
            return;
        }
        let button = match key {
            'A' => "start",
            'B' => "dock",
            'C' => "spot",
            _ => return,
        };
        self.send(Command::Input(Input::Button {
            id: button.into(),
            hold: KEY_HOLD,
        }));
    }

    pub fn uart(&mut self, text: &str) {
        if self.config.board() {
            self.send(Command::Type(format!("{text}\r").into_bytes()));
        }
    }

    /// Take what the run has told since the last call. Never waits.
    pub fn poll(&mut self) {
        if self.status.is_some() {
            return;
        }
        for _ in 0..BATCHES {
            match self.news.try_recv() {
                Ok(news) => self.take(news),
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    self.read_out = true;
                    break;
                }
            }
        }
        self.take_updates();
        self.live.ns = self.live.ns.max(self.stepped_to);
        if self
            .config
            .start_at
            .is_some_and(|t| self.live.sequence > 0 && self.ticks() as f64 >= t * HZ)
        {
            self.config.start_at = None;
            self.key('A');
        }
    }

    fn take_updates(&mut self) {
        while let Ok(update) = self.engine.updates.try_recv() {
            match update {
                Update::Refused(why) => self.error = why,
                Update::Drove(drive) => self.drove = Some(drive),
                Update::Stepped(ns) => {
                    self.stepping = false;
                    if !self.config.bench() {
                        self.under_way = self.under_way.saturating_sub(1);
                        self.stepped_to = ns;
                    }
                }
                Update::Reached => {
                    self.awaiting = false;
                    self.paused = true;
                }
                Update::Ended(why) => self.ending = Some(why),
            }
        }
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
        for mark in &news.marks {
            match mark.kind {
                MARK_RUNNING if !self.config.bench() => {
                    self.begun = true;
                    if self.under_way == 0 {
                        self.paused = false;
                    }
                }
                MARK_PAUSED if !self.config.bench() && self.begun => self.paused = true,
                MARK_STOPPED | MARK_FAILED => {
                    self.send(Command::Stop);
                }
                MARK_KEY if mark.value > 0.5 => {
                    let name = self.names[CHANNEL_NAMES as usize].get(mark.id as usize);
                    let code = match name.and_then(|name| name.strip_prefix("panel.key.")) {
                        Some("start") => 1,
                        Some("dock") => 2,
                        Some("spot") => 3,
                        _ => 0,
                    };
                    if let Some(clean) = self.motion.clean(code) {
                        self.clean = clean;
                    }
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
        }
        if let Some(rays) = news.scan {
            self.rays = rays;
        }
        self.map.take(news.map, news.path);
        if let Some(soft) = news.soft {
            self.soft = soft;
        }
        if let Some(truth) = news.truth {
            self.truth = truth;
        }
        if let Some(live) = news.live {
            self.live = live;
        }
        let bench_moved = news.mcu.is_some() && self.config.bench();
        if let Some(mcu) = news.mcu {
            self.take_mcu(mcu);
        }
        if let Some(registers) = news.registers {
            self.registers = registers;
        }
        if self.config.bench() {
            self.live.rays = self.rays.len() as u64;
            if bench_moved {
                self.motion
                    .observe(seconds(self.live.ns), self.live.pose, [0.; 3]);
            }
        } else if (news.truth.is_some() || news.live.is_some()) && self.truth.sequence > 0 {
            let t = self.truth;
            self.motion
                .observe(seconds(t.ns), t.pose, [t.floor_z + t.z, t.roll, t.pitch]);
        }
        if let Some(counters) = news.counters {
            self.counters = counters;
        }
        if let Some(progress) = news.progress {
            self.progress = progress;
        }
        self.core = self.counted();
    }

    /// The state of an MCU alone, which has no live row of its own. A refusal
    /// is told when it is new; a halted chip pauses however often it says so.
    fn take_mcu(&mut self, row: McuRow) {
        self.mcu = row;
        self.live = mcu_live::live_row(&row);
        let why = text(&row.why);
        if why != self.why {
            self.why = why.into_owned();
            if !self.why.is_empty() {
                self.error.clone_from(&self.why);
            }
        }
        self.paused |= row.flags & MCU_HALTED != 0;
    }

    /// The counters of a board, and what its diagrams say beside them.
    fn counted(&self) -> BTreeMap<String, String> {
        let mut core = BTreeMap::new();
        if self.config.board() {
            for row in &self.counters {
                core.insert(text(&row.name).into_owned(), row.value.to_string());
            }
        }
        if self.progress.flags & PROGRESS_GAP != 0 {
            let state = if self.progress.flags & PROGRESS_LAGGING != 0 {
                s::status_sync_lagging()
            } else {
                s::status_sync_in_sync()
            };
            core.insert(
                "clock_gap".into(),
                format!("{:.3} ms · {state}", self.progress.gap_ms),
            );
        }
        if let Some(pct) = self.led {
            core.insert("led_pwm".into(), format!("{pct:.1} %"));
        }
        core
    }

    /// The speed the run reaches, once the engine knows it.
    pub(crate) fn reached(&self) -> Option<f64> {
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
            if !self.config.board() && self.speed != v {
                self.speed = v;
                self.progress.flags &= !PROGRESS_SPEED;
                let thousandths = std::num::NonZeroU64::new((v * 1000.).round() as u64);
                let pace = match thousandths {
                    Some(n) if v != 1. => Pace::Factor(n),
                    _ => Pace::RealTime,
                };
                self.send(Command::Pace(pace));
            }
        }
    }

    pub fn refresh_view(&mut self, f: SceneView, tick: u64) {
        if f.map == 3 {
            self.request_reference()
        }
        if f.coverage {
            self.motion.coverage(tick)
        }
    }

    pub fn place(&mut self, x: f64, y: f64, yaw: f64) {
        if self.paused && self.config.bench() {
            self.send(Command::Input(Input::place(x, y, yaw)));
            self.trail.clear();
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

    /// Follow the electrical channels of the recording, without waiting.
    pub fn electrical(&mut self) -> Result<()> {
        if self.capture.power {
            self.power.follow(&self.capture.path).map_err(err)?;
        }
        Ok(())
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
            &self.consoles.stm
        };
        if !console.is_empty() {
            return console.lines().collect::<Vec<_>>().join("\n");
        }
        match (linux, self.config.board(), self.config.bench()) {
            (true, true, _) => s::console_waiting_linux(),
            (true, _, _) => s::console_linux_inactive(),
            (false, false, false) => s::console_no_mcu_console(),
            _ => s::console_waiting(),
        }
        .into()
    }
}

impl Drop for Session {
    fn drop(&mut self) {
        self.send(Command::Stop);
    }
}

fn seconds(ns: u64) -> f64 {
    ns as f64 / 1e9
}

#[cfg(test)]
mod tests;
