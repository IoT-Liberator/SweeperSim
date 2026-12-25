// SPDX-License-Identifier: Apache-2.0
//! One run of the engine: starting it, commanding it and collecting what it prints.
use crate::strings as s;
use crate::{
    background::Pending,
    bench,
    catalog::{self, Robot},
    choices,
    engine_run::{Command, EngineRun, Update},
    engine_view::View,
    err, ffi, geometry, output, reference, root, scene,
    scene::Scene,
    scene_view::SceneView,
    settings::Settings,
    speed::Speed,
    stream, trace, Live, Result, HZ,
};
use serde_json::Value;
use std::{
    collections::{BTreeMap, VecDeque},
    fs,
    io::{Read, Seek, SeekFrom},
    path::PathBuf,
    time::Instant,
};
use sweepersim_engine::{
    host::{AppSession, HostSettings, Recording},
    session::{ImageArtifacts, Input, Milestone, Pace, SlotId, SlotImage, VirtualDuration},
};

/// How long the MCU alone runs between two tellings of its state.
const BENCH_SAMPLE: VirtualDuration = VirtualDuration(20_000_000);
/// One control tick of firmware libraries.
const TICK: VirtualDuration = VirtualDuration(1_000_000);
/// How long a panel key is held.
const KEY_HOLD: VirtualDuration = VirtualDuration(250_000_000);

#[derive(Clone, Copy, Debug, serde::Deserialize)]
pub struct Event(pub u64, pub usize, pub u64, pub u64);
#[derive(Clone, Copy, Default)]
pub struct Ray {
    pub tick: u64,
    pub bin: usize,
    pub points: [f64; 5],
}
pub struct Session {
    engine: EngineRun,
    partial: Vec<u8>,
    before: u32,
    pub config: Settings,
    pub(crate) capture: RunCapture,
    pub geometry: geometry::Geometry,
    pub scene: Scene,
    pub reference: reference::Reference,
    pub live: Live,
    pub view: View,
    pub linux: VecDeque<String>,
    pub stm: VecDeque<String>,
    /// Lines the two consoles have been given, also those they dropped.
    pub(crate) printed: u64,
    stream: stream::Stream,
    trace: trace::Trace,
    pub events: VecDeque<Event>,
    pub counts: [u64; 13],
    /// Whether the run is asked for the MCU's transfers, and the spans
    /// (MCU ticks) in which it was not.
    tracing: bool,
    pub gaps: Vec<(u64, Option<u64>)>,
    pub rays: BTreeMap<usize, Ray>,
    pub scans: u64,
    pub bins: usize,
    pub core: BTreeMap<String, String>,
    pub trail: VecDeque<(f64, f64)>,
    pub paused: bool,
    pub stopping: bool,
    pub status: Option<i32>,
    pub error: String,
    /// The fault the user ended: the ending run's telling of it is not shown.
    dismissed: String,
    pub bench: Value,
    pub(crate) bench_view: Option<bench::Bench>,
    /// A step of the MCU alone has been asked and not yet taken.
    pub stepping: bool,
    /// The MCU tick the last step of a run of libraries came to.
    stepped_to: u64,
    /// The MCU alone runs until a reply or data byte.
    pub awaiting: bool,
    pub speed: f64,
    pub(crate) rate: Speed,
    pub clean: bool,
}
/// A session that has started, and the display mesh of its scene.
pub struct Opened {
    pub session: Session,
    pub mesh: Result<Vec<[f32; 9]>>,
}

/// A session starting off the thread that draws.
pub struct Opening {
    work: Pending<(Settings, Result<Opened>)>,
    stop: bool,
}

impl Opening {
    /// Read the robots again, fill in the offered libraries and start.
    pub fn new(mut cfg: Settings) -> Self {
        let work = Pending::run(move || {
            let opened = catalog::read(cfg.robot_value()).and_then(|()| {
                cfg.fill_offered();
                let session = Session::start(cfg.clone())?;
                let mesh = scene::mesh(&session.config.scene, &session.scene);
                Ok(Opened { session, mesh })
            });
            (cfg, opened)
        });
        Self { work, stop: false }
    }
    /// The session is to end as soon as it has started.
    pub fn stop(&mut self) {
        self.stop = true;
    }
    /// The settings as they were started with and the session or why there is
    /// none, once; `None` while it starts.
    pub fn take(&self) -> Option<(Settings, Result<Opened>)> {
        let (cfg, mut opened) = self.work.take()?;
        if let (true, Ok(opened)) = (self.stop, &mut opened) {
            opened.session.stop();
        }
        Some((cfg, opened))
    }
}

#[cfg(test)]
mod opening_tests {
    use super::*;
    use std::thread;

    #[test]
    fn a_session_that_cannot_start_says_why_and_has_its_libraries() {
        let opening = Opening::new(Settings {
            scene: PathBuf::from("no-such-scene.json"),
            ..Settings::default_scene()
        });
        let (cfg, opened) = std::iter::repeat_with(|| {
            thread::sleep(std::time::Duration::from_millis(10));
            opening.take()
        })
        .take(6000)
        .flatten()
        .next()
        .expect("the start never finished");
        assert!(opened.is_err());
        assert!(!cfg.offer);
    }
}

fn mark_tracing(gaps: &mut Vec<(u64, Option<u64>)>, on: bool, now: u64) {
    match gaps.last_mut() {
        Some(gap) if on && gap.1.is_none() => gap.1 = Some(now.max(gap.0)),
        Some(gap) if !on && gap.1.is_none() => {}
        last if !on => {
            let from = last.and_then(|g| g.1).unwrap_or(0).max(now);
            gaps.push((from, None));
        }
        _ => {}
    }
}
pub(crate) unsafe extern "C" fn collect(user: usize, p: *const u8, n: usize) {
    if n != 0 && !p.is_null() {
        unsafe {
            (&mut *(user as *mut Vec<u8>)).extend_from_slice(std::slice::from_raw_parts(p, n))
        }
    }
}
fn snapshot() -> Live {
    let mut r = Live {
        size: size_of::<Live>() as u32,
        ..Default::default()
    };
    if unsafe { ffi::robot_live(&mut r) } == 0 && r.abi == 1 {
        r
    } else {
        Live::default()
    }
}
/// What fills each processor slot of `robot` for the choices of `config`.
fn slots(config: &Settings, robot: &Robot) -> Result<BTreeMap<SlotId, SlotImage>> {
    let motion = robot.processors.iter().find(|p| p.role == "motion");
    let linux = robot
        .processors
        .iter()
        .find(|p| p.role != "motion" && p.role != "neither");
    let library = |path: &PathBuf| SlotImage::RegisterLibrary { path: path.clone() };
    let vendor = |artifacts| SlotImage::Vendor { artifacts };
    let raw = |path: &PathBuf| vendor(ImageArtifacts::Raw(path.clone()));
    let mut slots = BTreeMap::new();
    let mut fill = |slot: &str, image: SlotImage| {
        slots.insert(SlotId(slot.into()), image);
    };
    if config.board() {
        if let Some(p) = linux {
            let image = if config.linux_library {
                library(&config.nav)
            } else if !config.linux_image.as_os_str().is_empty() {
                vendor(ImageArtifacts::FlashImage(config.linux_image.clone()))
            } else {
                // Another kernel than the one of the boot directory.
                let kernel = (!config.kernel.as_os_str().is_empty()
                    && config.kernel != config.boot.join("Image"))
                .then(|| config.kernel.clone());
                vendor(ImageArtifacts::BootDirectory {
                    root: config.boot.clone(),
                    kernel,
                })
            };
            fill(&p.slot, image);
        }
        if let Some(p) = motion {
            let image = if config.flash.as_os_str().is_empty() {
                library(&config.mcu)
            } else {
                raw(&config.flash)
            };
            fill(&p.slot, image);
        }
    } else if config.bench() {
        if let Some(p) = motion {
            fill(&p.slot, raw(&config.flash));
        }
    } else {
        let firmware = |path: &PathBuf| SlotImage::FirmwareLibrary { path: path.clone() };
        if !config.whole.as_os_str().is_empty() {
            fill("all", firmware(&config.whole));
        } else {
            for p in robot.processors.iter().filter(|p| p.role != "neither") {
                let path = if p.role == "motion" {
                    &config.mcu
                } else {
                    &config.nav
                };
                fill(&p.slot, firmware(path));
            }
        }
    }
    Ok(slots)
}
/// Where the emulated Linux finds its ARM emulator and worker.
fn host() -> HostSettings {
    let dir = if cfg!(windows) || output().join("worker").is_dir() {
        output().join("worker")
    } else {
        root().join(".work/unicorn/linux")
    };
    let (unicorn, worker) = if cfg!(windows) {
        ("unicorn.dll", "sweepersim-unicorn-worker.exe")
    } else {
        ("libunicorn.so.2", "sweepersim-unicorn-worker")
    };
    HostSettings {
        unicorn_library: Some(dir.join(unicorn)),
        shim_dir: Some(dir),
        unicorn_worker: Some(output().join(worker)),
    }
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
        let bins = geometry.lidar.as_ref().map_or(0, |l| l.samples);
        let mut asked = AppSession::config(value, config.scene.clone(), slots(&config, &robot)?)?;
        asked.board.map_saving = board && config.map_saving;
        if bench {
            asked.recording.signal_interval = Some(BENCH_SAMPLE);
        }
        let host = if board { host() } else { Default::default() };
        let (capture, record) = RunCapture::create(&config)?;
        let before = snapshot().run;
        let run = AppSession::open(asked, host, record)?;
        let engine = EngineRun::start(run, |run| {
            if !bench {
                run.set_trace(true)?;
                if board {
                    run.tell_robot_map(Some(2.));
                }
            }
            run.start()?;
            // The bench waits at reset.
            if !bench {
                run.resume()?;
            }
            Ok(())
        })?;
        Ok(Self {
            engine,
            partial: vec![],
            before,
            view: View::new(scene.soft.is_some()),
            scene,
            reference: reference::Reference::default(),
            config,
            capture,
            geometry,
            live: Live::default(),
            linux: Default::default(),
            stm: Default::default(),
            printed: 0,
            stream: stream::Stream::new(bins)?,
            trace: trace::Trace::new()?,
            events: Default::default(),
            counts: [0; 13],
            tracing: true,
            gaps: Vec::new(),
            rays: Default::default(),
            scans: 0,
            bins,
            core: Default::default(),
            trail: Default::default(),
            paused: bench,
            stopping: false,
            status: None,
            error: String::new(),
            dismissed: String::new(),
            bench: Value::Null,
            bench_view: bench.then(bench::Bench::new).transpose()?,
            stepping: false,
            stepped_to: 0,
            awaiting: false,
            speed: 1.,
            rate: Speed::default(),
            clean: false,
        })
    }
    pub fn running(&self) -> bool {
        self.status.is_none()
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
            let now = self.live.ticks.max(self.events.back().map_or(0, |e| e.0));
            mark_tracing(&mut self.gaps, on, now);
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
        // A run's text says whether it is paused; the bench's does not.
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
            self.send(Command::Step(TICK));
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
        let (button, code) = match key {
            'A' => ("start", 1),
            'B' => ("dock", 2),
            'C' => ("spot", 3),
            _ => return,
        };
        let input = Input::Button {
            id: button.into(),
            hold: KEY_HOLD,
        };
        // A board's own text says which brushes a key starts.
        self.send(if self.config.board() {
            Command::Input(input)
        } else {
            Command::Key(input, code)
        });
    }
    pub fn uart(&mut self, text: &str) {
        if self.config.board() {
            self.send(Command::Type(format!("{text}\r").into_bytes()));
        }
    }
    /// Take what the run has told since the last call.
    pub fn poll(&mut self) {
        if self.status.is_some() {
            return;
        }
        self.take_updates();
        let bench = self.config.bench();
        if !bench {
            let r = snapshot();
            if r.run != 0 && r.run != self.before && r.sequence != self.live.sequence {
                if self.live.sequence != 0 && r.epoch != self.live.epoch {
                    match stream::Stream::new(self.bins) {
                        Ok(stream) => self.stream = stream,
                        Err(e) => {
                            self.error = e;
                            return;
                        }
                    }
                    self.trail.clear();
                    self.rays.clear();
                }
                self.live = r;
            }
        }
        // The published row is of the last span of physics; a step may have gone
        // on past it.
        self.live.ticks = self.live.ticks.max(self.stepped_to);
        self.view.poll(bench, &self.live);
        // An emulated board's own text says what it reaches.
        if !self.config.board() {
            if self.running() && !self.paused && !self.stopping {
                self.rate.sample(Instant::now(), self.live.ticks);
            } else {
                self.rate.rest();
            }
        }
        if self
            .config
            .start_at
            .is_some_and(|t| self.live.sequence > 0 && self.live.ticks as f64 >= t * HZ)
        {
            self.config.start_at = None;
            self.key('A');
        }
    }
    fn take_updates(&mut self) {
        while let Ok(update) = self.engine.updates.try_recv() {
            match update {
                Update::Text(bytes) => self.take_text(bytes),
                Update::TextEnded => self.engine.send(Command::Finish),
                Update::Refused(why) => self.error = why,
                Update::Accepted(code) => match self.view.accepted(code) {
                    Ok(clean) => self.clean = clean,
                    Err(e) => self.error = e,
                },
                Update::Stepped(ns) => {
                    self.stepping = false;
                    if !self.config.bench() {
                        self.stepped_to = ns * (HZ as u64 / 1_000_000) / 1_000;
                    }
                }
                Update::Reached => {
                    self.awaiting = false;
                    self.paused = true;
                }
                Update::Ended(why) => {
                    self.status = Some(i32::from(why.is_some()));
                    if let Some(why) = why.filter(|_| self.error.is_empty()) {
                        self.error = why;
                    }
                }
            }
        }
        if self.error == self.dismissed {
            self.error.clear();
        }
    }
    fn take_text(&mut self, bytes: Vec<u8>) {
        self.partial.extend(bytes);
        let mut start = 0;
        while let Some(n) = self.partial[start..].iter().position(|b| *b == b'\n') {
            let text = String::from_utf8_lossy(&self.partial[start..start + n]).into_owned();
            self.line(text.trim_end_matches('\r'));
            start += n + 1;
        }
        if start > 0 {
            self.partial.drain(..start);
        }
    }
    fn line(&mut self, line: &str) {
        if self.config.bench() && line.starts_with('{') {
            if let Ok(data) = serde_json::from_str::<Value>(line) {
                if let Some(msg) = data["error"].as_str() {
                    self.error = msg.into();
                    self.paused = true;
                    // The first line of a run that could not be put into its
                    // scene still holds the chip.
                    if !self.bench.is_null() {
                        return;
                    }
                }
                let r = &mut self.live;
                let m = &data["motion"];
                r.ticks = data["ticks"].as_u64().unwrap_or(0);
                r.sequence = r.ticks + 1;
                // Scene attachment changes the chassis-to-scene transform, not odometry.
                let world = &data["lidar"]["pose"];
                let pose = if world.as_array().is_some_and(|p| p.len() == 3) {
                    world
                } else {
                    &m["pose"]
                };
                r.x = pose[0].as_f64().unwrap_or(0.);
                r.y = pose[1].as_f64().unwrap_or(0.);
                r.yaw = pose[2].as_f64().unwrap_or(0.);
                r.left = m["pulses"][0].as_u64().unwrap_or(0);
                r.right = m["pulses"][1].as_u64().unwrap_or(0);
                if let Ok(rows) = serde_json::from_value::<Vec<[u64; 4]>>(data["events"].clone()) {
                    self.trace.stage(rows);
                    if let Err(message) =
                        self.trace
                            .publish(&mut self.events, &mut self.counts, Some(&mut self.stm))
                    {
                        self.error = message;
                    }
                }
                if let Some(projection) = self.bench_view.as_mut() {
                    match projection.update(&data, r, self.bins, &mut self.rays, &mut self.trail) {
                        Ok(advanced) => self.scans += u64::from(advanced),
                        Err(message) => self.error = message,
                    }
                }
                self.bench = data;
            }
            return;
        }
        if let Err(message) = self.dispatch(line) {
            self.error = message;
        }
    }
    fn dispatch(&mut self, line: &str) -> Result<()> {
        let packet = self.stream.feed(line)?;
        if packet.clock() {
            // View::line sends the clock update first, then the optional map update.
            self.view.line(line, packet.map());
        }
        if let Some(beams) = packet.sweep() {
            self.rays.clear();
            for beam in beams {
                let bin = beam.bin as usize;
                self.rays.insert(
                    bin,
                    Ray {
                        tick: beam.tick,
                        bin,
                        points: beam.points,
                    },
                );
            }
            self.scans += 1;
        }
        if let Some(points) = packet.trail() {
            self.trail.clear();
            self.trail.extend(points.iter().map(|p| (p[0], p[1])));
        }
        match packet.kind() {
            kind @ (1 | 2) => {
                let lines = if kind == 1 {
                    &mut self.linux
                } else {
                    &mut self.stm
                };
                bounded(lines, packet.text().into(), 500);
                self.printed += 1;
            }
            3 => {
                self.core.extend(
                    packet
                        .fields()
                        .map(|(key, value)| (key.into(), value.into())),
                );
                self.core.remove("clock_gap");
                match packet.speed() {
                    Some(speed) => self.rate.told(speed),
                    None => self.rate.rest(),
                }
                if let Some((gap, lagging)) = packet.sync() {
                    let state = if lagging {
                        &s::status_sync_lagging()
                    } else {
                        &s::status_sync_in_sync()
                    };
                    self.core
                        .insert("clock_gap".into(), format!("{gap:.3} ms · {state}"));
                }
            }
            7 | 8 => {
                self.trace.copy_events(packet.events());
                self.trace
                    .publish(&mut self.events, &mut self.counts, None)?;
            }
            12 => {
                if let Some(pct) = packet.led() {
                    self.core.insert("led_pwm".into(), format!("{pct:.1} %"));
                }
            }
            13 if self.config.board() && packet.brush() != 0 => {
                self.clean = self.view.accepted(packet.brush())?;
            }
            14 => self.paused = packet.paused(),
            16 => self.error = packet.text().to_owned(),
            _ => {}
        }
        Ok(())
    }
}
pub(crate) fn bounded<T>(queue: &mut VecDeque<T>, value: T, limit: usize) {
    if queue.len() >= limit {
        queue.pop_front();
    }
    queue.push_back(value);
}
impl Drop for Session {
    fn drop(&mut self) {
        self.send(Command::Stop);
    }
}

/// The file and electrical option of the run's recording.
pub(crate) struct RunCapture {
    path: PathBuf,
    pub(crate) power: bool,
}
impl RunCapture {
    fn magic(&self) -> &'static [u8; 8] {
        if self.power {
            b"RSimTLM2"
        } else {
            b"RSimTLM1"
        }
    }
    /// Make the new file where one is asked for.
    fn create(config: &Settings) -> Result<(Self, Option<Recording>)> {
        let power = config.board() && config.power;
        let path = config.record.clone();
        let mut record = None;
        if !path.as_os_str().is_empty() {
            let file = fs::OpenOptions::new()
                .create_new(true)
                .write(true)
                .open(&path)
                .map_err(err)?;
            record = Some(Recording { file, power });
        }
        Ok((Self { path, power }, record))
    }
}
impl RunCapture {
    pub(super) fn verify(&self) -> Result<()> {
        if self.path.as_os_str().is_empty() {
            return Err(s::fault_no_recording());
        }
        let mut f = std::fs::File::open(&self.path).map_err(crate::err)?;
        let mut magic = [0; 8];
        let mut footer = [0; 8];
        f.read_exact(&mut magic).map_err(crate::err)?;
        f.seek(SeekFrom::End(-8)).map_err(crate::err)?;
        f.read_exact(&mut footer).map_err(crate::err)?;
        let expected = self.magic();
        if &magic != expected || &footer != b"RSimIDX1" {
            return Err(s::fault_missing_recording_header_or_index());
        }
        Ok(())
    }
}
impl Session {
    /// Check only a finished session, without reading the whole recording into RAM.
    pub fn verify_recording(&mut self, require_compasses: bool) -> Result<()> {
        if self.running() || self.status != Some(0) {
            return Err(s::fault_incomplete_session());
        }
        self.capture.verify()?;
        if require_compasses {
            self.view
                .finish_power(&self.capture.path)
                .map_err(crate::err)?;
        }
        Ok(())
    }
    pub fn electrical(&mut self) -> Result<()> {
        if self.capture.power {
            self.view
                .read_power(&self.capture.path)
                .map_err(crate::err)?;
        }
        Ok(())
    }
    // All bench state transitions live here, independent of the toolkit.
    pub fn drive_confirmed(&self, v: f64, yaw: f64) -> bool {
        let cmd = &self.bench["motion"]["command"];
        cmd[0]
            .as_f64()
            .is_some_and(|x| (x - v / 1000.).abs() < 1e-5)
            && cmd[1].as_f64().is_some_and(|x| (x - yaw).abs() < 1e-5)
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
        let lines = if linux { &self.linux } else { &self.stm };
        if !lines.is_empty() {
            return lines
                .iter()
                .map(String::as_str)
                .collect::<Vec<_>>()
                .join("\n");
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
impl Session {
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
                self.rate.rest();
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
            self.view.coverage(tick)
        }
    }
    pub fn place(&mut self, x: f64, y: f64, yaw: f64) {
        if self.paused && self.config.bench() {
            self.send(Command::Input(Input::place(x, y, yaw)));
            self.trail.clear();
            self.view.clear_coverage();
        }
    }
}
#[cfg(test)]
mod trace_demand_tests {
    use super::mark_tracing;

    #[test]
    fn unrecorded_spans_open_and_close_once() {
        let mut gaps = Vec::new();
        mark_tracing(&mut gaps, true, 1);
        mark_tracing(&mut gaps, false, 5);
        mark_tracing(&mut gaps, false, 7);
        mark_tracing(&mut gaps, true, 9);
        mark_tracing(&mut gaps, false, 3);
        assert_eq!(gaps, [(5, Some(9)), (9, None)]);
    }
}

#[cfg(test)]
mod run_tests {
    use super::*;
    use crate::self_test::{Act, Script, Test};
    use crate::test_libraries::built;
    use std::{
        thread,
        time::{Duration, Instant},
    };

    fn repository(file: &str) -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../..")
            .join(file)
    }

    fn in_room(cfg: Settings) -> Settings {
        Settings {
            scene: repository("scenes/room.json"),
            ..cfg
        }
    }

    /// Poll until `done`, as an app's timer does.
    fn wait(s: &mut Session, done: impl Fn(&Session) -> bool) {
        let begun = Instant::now();
        while !done(s) {
            assert!(begun.elapsed() < Duration::from_secs(60), "{}", s.error);
            thread::sleep(Duration::from_millis(5));
            s.poll();
        }
    }

    fn end(s: &mut Session) {
        s.stop();
        wait(s, |s| !s.running());
    }

    fn bench() -> Session {
        let cfg = crate::settings::fixture("bench").unwrap();
        Session::start(in_room(cfg)).unwrap()
    }

    #[test]
    fn a_status_line_without_a_speed_leaves_no_speed_on_the_label() {
        let mut s = bench();
        s.line("CORE virtual=1 wall=1");
        s.line("CORE virtual=1.5 wall=2.5");
        assert!(s.rate.known());
        s.line("CONTROL_PAUSE on");
        s.line("CORE virtual=1.5 wall=3");
        assert!(!s.rate.known());
        end(&mut s);
    }

    /// The test the apps run on themselves, through the session alone.
    #[test]
    fn the_bench_steps_places_drives_and_brakes() {
        let mut s = bench();
        let mut script = Script::new(Test::Bench);
        let begun = Instant::now();
        loop {
            assert!(
                begun.elapsed() < Duration::from_secs(60),
                "step {}: {}",
                script.step,
                s.error
            );
            thread::sleep(Duration::from_millis(50));
            s.poll();
            assert_eq!(s.error, "", "step {}", script.step);
            match script.next(&mut s, false) {
                Some(Act::Step(size)) => s.advance(choices::STEPS[size]),
                Some(Act::Place([x, y, yaw])) => {
                    s.pause_for_pose();
                    s.place(x, y, yaw);
                }
                Some(Act::Drive(speed)) => s.drive(speed, 0., false),
                Some(Act::Brake) => s.drive(0., 0., true),
                Some(Act::Stop) => s.stop(),
                Some(Act::Pass(_)) => break,
                _ => {}
            }
        }
        assert_eq!(s.status, Some(0));
    }

    #[test]
    fn a_bench_waits_for_a_data_byte_and_pauses() {
        let mut s = bench();
        wait(&mut s, Session::has_registers);
        s.until_next(false);
        assert!(s.awaiting && !s.paused);
        // This image reads nothing: pausing ends the wait.
        s.toggle();
        wait(&mut s, |s| s.paused && !s.awaiting);
        end(&mut s);
    }

    #[test]
    fn a_command_does_not_wait_for_the_run_and_a_dropped_run_neither() {
        let mut s = bench();
        wait(&mut s, Session::has_registers);
        // The engine takes nothing more until it is released, which happens
        // only after the calls have returned.
        let (release, held) = std::sync::mpsc::channel();
        s.engine.send(Command::Hold(held));
        let (returned, calls) = std::sync::mpsc::channel();
        thread::spawn(move || {
            for _ in 0..4 {
                s.advance(choices::STEPS[5]);
            }
            s.drive(100., 0., false);
            s.toggle();
            s.set_speed(0);
            drop(s);
            let _ = returned.send(());
        });
        calls
            .recv_timeout(Duration::from_secs(60))
            .expect("a call waited for the engine");
        drop(release);
    }

    fn libraries() -> Settings {
        in_room(Settings {
            whole: built("minimal_universal"),
            ..Settings::default()
        })
    }

    #[test]
    fn a_run_of_libraries_records_pauses_steps_and_takes_a_key() {
        let file = std::env::temp_dir()
            .join(std::process::id().to_string())
            .with_extension("tlm");
        let mut s = Session::start(Settings {
            record: file.clone(),
            ..libraries()
        })
        .unwrap();
        wait(&mut s, |s| s.live.sequence > 0);
        s.toggle();
        wait(&mut s, |s| s.paused);
        s.advance(1);
        s.toggle();
        wait(&mut s, |s| !s.paused);
        s.key('A');
        s.set_speed(4);
        end(&mut s);
        assert_eq!((s.status, s.error.as_str()), (Some(0), ""));
        s.verify_recording(false).unwrap();
        fs::remove_file(file).unwrap();
    }

    #[test]
    fn a_board_of_register_libraries_takes_console_text_and_stops() {
        let cfg = in_room(Settings {
            linux_library: true,
            nav: built("s50_ap_registers"),
            mcu: built("s50_mcu_registers"),
            ..Settings::default()
        });
        let mut s = Session::start(cfg).unwrap();
        wait(&mut s, |s| s.live.sequence > 0);
        s.uart("help");
        s.toggle();
        wait(&mut s, |s| s.paused);
        s.toggle();
        wait(&mut s, |s| !s.paused);
        end(&mut s);
        assert_eq!((s.status, s.error.as_str()), (Some(0), ""));
    }

    #[test]
    fn a_run_that_fails_ends_and_says_why() {
        // Reset vectors and a branch to itself: an MCU that never gets ready
        // cannot take a panel key.
        let idle = std::env::temp_dir()
            .join(std::process::id().to_string())
            .with_extension("idle");
        fs::write(&idle, [0, 0, 1, 0x20, 9, 0, 0, 8, 0xfe, 0xe7]).unwrap();
        let mut s = Session::start(in_room(Settings {
            linux_library: true,
            nav: built("s50_ap_registers"),
            flash: idle.clone(),
            ..Settings::default()
        }))
        .unwrap();
        s.key('A');
        wait(&mut s, |s| !s.running());
        assert_eq!(s.status, Some(1));
        assert!(s.error.contains("the MCU was not ready"), "{}", s.error);
        fs::remove_file(idle).unwrap();
    }

    #[test]
    fn the_time_follows_every_step() {
        let mut s = Session::start(libraries()).unwrap();
        wait(&mut s, |s| s.live.sequence > 0);
        s.toggle();
        wait(&mut s, |s| s.paused);
        // The first step sets out from where the run really stands.
        s.advance(1);
        wait(&mut s, |s| s.stepped_to > 0);
        for _ in 0..5 {
            let before = s.stepped_to;
            s.advance(1);
            wait(&mut s, |s| s.stepped_to > before);
            assert_eq!(s.stepped_to, before + 72_000);
            // The published rows are the process's, so other runs of the tests
            // may add theirs.
            assert!(s.live.ticks >= s.stepped_to);
        }
        end(&mut s);
    }

    #[test]
    fn a_stop_takes_the_fault_with_it() {
        let mut s = Session::start(libraries()).unwrap();
        s.error = "fault".into();
        s.stop();
        assert_eq!(s.error, "");
        // What the ending run says of it again is not shown again.
        s.error = "fault".into();
        wait(&mut s, |s| !s.running());
        assert_eq!(s.error, "");
    }

    #[test]
    fn nothing_of_one_run_reaches_the_next() {
        let mut first = Session::start(libraries()).unwrap();
        wait(&mut first, |s| s.live.sequence > 0);
        // The first run goes on, telling its text, while the next one runs.
        let mut next = bench();
        wait(&mut next, Session::has_registers);
        let begun = Instant::now();
        wait(&mut next, |_| begun.elapsed() > Duration::from_secs(1));
        assert!(next.running() && next.paused, "{}", next.error);
        assert_eq!((next.live.ticks, next.scans, next.printed), (0, 0, 0));
        assert!(next.core.is_empty(), "{:?}", next.core);
        end(&mut next);
        end(&mut first);
    }

    #[test]
    fn a_run_stopped_before_it_has_opened_ends() {
        let mut opening = Opening::new(libraries());
        opening.stop();
        let (_, opened) = std::iter::repeat_with(|| {
            thread::sleep(Duration::from_millis(5));
            opening.take()
        })
        .take(6000)
        .flatten()
        .next()
        .expect("the start never finished");
        let mut session = opened.unwrap().session;
        wait(&mut session, |s| !s.running());
    }
}
