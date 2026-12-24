// SPDX-License-Identifier: Apache-2.0
//! Portable desktop session and view adapters for Rust frontends.
mod assets;
mod bench;
pub mod catalog;
pub mod dashboard;
pub mod desktop;
pub mod diagrams;
mod ffi;
pub mod geometry;
pub mod model;
pub mod readings;
pub mod reference;
pub mod setup;
mod stream;
mod trace;
pub mod view;
pub use ffi::{Electrical, Live, Map, Mark, Physics, Signals, Truth};
use serde_json::Value;
use std::{
    collections::{BTreeMap, VecDeque},
    ffi::CString,
    fs,
    path::{Path, PathBuf},
    sync::mpsc,
    thread,
};
use view::View;
pub const HZ: f64 = 72_000_000.;
pub const CHANNEL_COUNT: usize = 13;
/// The name of an analyzer channel; 0 is none.
pub fn channel_name(channel: usize) -> String {
    match channel {
        1 => "USART1 TX".into(),
        2 => "USART2 TX".into(),
        3 => "USART2 RX".into(),
        4 => "SPI2 MOSI / MISO".into(),
        5 => s::analyzer_channel_drdy(),
        6 => s::analyzer_channel_encoder_left(),
        7 => s::analyzer_channel_encoder_right(),
        8 => s::analyzer_channel_buttons(),
        9 => s::analyzer_channel_bumper(),
        10 => "UART0 TX".into(),
        11 => "UART0 RX".into(),
        12 => s::analyzer_channel_scanner(),
        _ => String::new(),
    }
}
pub mod strings;
use strings as s;
pub type Result<T> = std::result::Result<T, String>;
pub fn root() -> PathBuf {
    let dir = std::env::current_exe().unwrap();
    let dir = dir.parent().unwrap();
    if dir.join("robots/s50/robot").is_dir() {
        return dir.to_owned();
    }
    std::env::current_exe()
        .unwrap()
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_owned()
}
/// The installed application tree is read-only under Flatpak.
pub fn check_output() -> PathBuf {
    if cfg!(target_os = "linux") && Path::new("/.flatpak-info").exists() {
        std::env::temp_dir().join("sweepersim-probes")
    } else {
        root().join("target")
    }
}
pub fn output() -> PathBuf {
    std::env::current_exe()
        .unwrap()
        .parent()
        .unwrap()
        .to_owned()
}
pub fn example() -> PathBuf {
    root().join("scenes/room.json")
}
/// The example firmware libraries the apps bring; the engine says which of
/// them a robot is offered.
const EXAMPLES: [&str; 2] = ["sweep_firmware", "minimal_universal"];
/// The smallest example: one library that is the whole robot, for any robot.
pub fn library() -> PathBuf {
    beside(&output(), "minimal_universal")
}
/// The shared library `name` in `folder`, as this platform names it.
fn beside(folder: &Path, name: &str) -> PathBuf {
    folder.join(format!(
        "{}{name}{}",
        std::env::consts::DLL_PREFIX,
        std::env::consts::DLL_SUFFIX
    ))
}

#[derive(Clone, Default, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Settings {
    pub scene: PathBuf,
    pub flash: PathBuf,
    pub boot: PathBuf,
    pub kernel: PathBuf,
    /// A flash image the emulated Linux boots in place of its boot directory.
    pub linux_image: PathBuf,
    /// The navigation library takes the Linux processor's place on the
    /// emulated board.
    pub linux_library: bool,
    /// The robot's "Map saving" setting on its fresh data partition; off
    /// unless asked for.
    #[serde(skip)]
    pub map_saving: bool,
    /// One firmware library that is the whole robot, in place of `mcu` and
    /// `nav`.
    pub whole: PathBuf,
    pub mcu: PathBuf,
    pub nav: PathBuf,
    #[serde(skip)]
    pub record: PathBuf,
    #[serde(skip)]
    pub power: bool,
    #[serde(skip)]
    pub start_at: Option<f64>,
    /// What `--robot` takes; empty means the default robot.
    pub robot: String,
}
/// The scenes that ship with the simulator.
pub fn scenes() -> [(String, PathBuf); 2] {
    [
        (
            s::settings_scene_default(),
            root().join("scenes/default/house.json"),
        ),
        (s::settings_scene_room(), example()),
    ]
}
impl Settings {
    /// What the engine is given for the chosen robot.
    pub fn robot_value(&self) -> &str {
        if self.robot.is_empty() {
            sweepersim_robots::default_robot().name
        } else {
            &self.robot
        }
    }
    /// The default scene, the robot with the firmware it is offered.
    pub fn default_scene() -> Self {
        let mut cfg = Self {
            scene: root().join("scenes/default/house.json"),
            ..Self::default()
        };
        if let Ok(robot) = catalog::robot(cfg.robot_value()) {
            let offered = |slot: &str| robot.offered.get(slot).cloned().unwrap_or_default();
            cfg.whole = offered("all");
            for processor in &robot.processors {
                let library = if processor.role == "motion" {
                    &mut cfg.mcu
                } else {
                    &mut cfg.nav
                };
                *library = offered(&processor.slot);
            }
        }
        cfg
    }
    /// The smallest example firmware in the example room.
    pub fn example() -> Self {
        Self {
            scene: example(),
            whole: library(),
            ..Self::default()
        }
    }
    /// Linux is emulated, from a boot directory or a flash image.
    fn emulated_linux(&self) -> bool {
        !self.boot.as_os_str().is_empty() || !self.linux_image.as_os_str().is_empty()
    }
    pub fn board(&self) -> bool {
        self.emulated_linux() || self.linux_library
    }
    pub fn bench(&self) -> bool {
        !self.board() && !self.flash.as_os_str().is_empty()
    }
    /// The files of a board: what boots Linux or stands in for it, and the
    /// MCU's image or library.
    pub fn validate_board(&self) -> Result<()> {
        let linux = if self.linux_library {
            self.nav.is_file()
        } else if self.linux_image.as_os_str().is_empty() {
            self.boot.is_dir()
        } else {
            self.linux_image.is_file()
        };
        let mcu = if self.flash.as_os_str().is_empty() {
            self.mcu.is_file()
        } else {
            self.flash.is_file()
        };
        let kernel = self.kernel.as_os_str().is_empty() || self.kernel.is_file();
        if !self.scene.is_file() || !linux || !mcu || !kernel {
            return Err(s::error_no_files());
        }
        Ok(())
    }
    pub fn load(path: &Path) -> Result<Self> {
        let s: Self = serde_json::from_slice(&fs::read(path).map_err(err)?).map_err(err)?;
        s.validate_board()?;
        Ok(s)
    }
    pub fn save(&self, path: &Path) -> Result<()> {
        self.validate_board()?;
        fs::create_dir_all(path.parent().ok_or(s::fault_missing_profile_folder())?).map_err(err)?;
        use std::io::Write;
        let tmp = path.with_extension(format!("tmp-{}", std::process::id()));
        let mut opts = fs::OpenOptions::new();
        opts.write(true).create_new(true);
        #[cfg(unix)]
        {
            use std::os::unix::fs::OpenOptionsExt;
            opts.mode(0o600);
        }
        let mut f = opts.open(&tmp).map_err(err)?;
        f.write_all(&serde_json::to_vec(self).map_err(err)?)
            .map_err(err)?;
        drop(f);
        fs::rename(tmp, path).map_err(err)
    }
}
pub(crate) fn err(e: impl ToString) -> String {
    e.to_string()
}
fn cpath(p: &Path) -> Result<CString> {
    CString::new(p.to_str().ok_or(s::fault_path_is_not_utf_8())?).map_err(err)
}
#[derive(serde::Deserialize)]
pub struct Plan {
    pub name: Option<String>,
    pub grid: String,
    pub width: usize,
    pub height: usize,
    pub cell: f64,
    pub mesh: Option<String>,
    pub soft: Option<String>,
    pub view: Option<String>,
    pub dock: Option<Vec<f64>>,
    pub segments: Option<Vec<Room>>,
}
#[derive(serde::Deserialize)]
pub struct Room {
    pub name: String,
    pub x: f64,
    pub y: f64,
}
impl Plan {
    pub fn read(path: &Path) -> Result<Self> {
        let plan: Self = serde_json::from_slice(&fs::read(path).map_err(err)?).map_err(err)?;
        if plan.width.checked_mul(plan.height) != Some(plan.grid.len())
            || plan.grid.is_empty()
            || plan.cell <= 0.
        {
            return Err(s::fault_invalid_scene());
        }
        Ok(plan)
    }
    pub fn extent(&self) -> (f64, f64) {
        (
            self.width as f64 * self.cell,
            self.height as f64 * self.cell,
        )
    }
}
#[derive(Clone, Copy, Debug, serde::Deserialize)]
pub struct Event(pub u64, pub usize, pub u64, pub u64);
#[derive(Clone, Copy, Default)]
pub struct Ray {
    pub tick: u64,
    pub bin: usize,
    pub points: [f64; 5],
}
pub struct Session {
    ctx: usize,
    worker: Option<thread::JoinHandle<i32>>,
    rx: mpsc::Receiver<Vec<u8>>,
    partial: Vec<u8>,
    before: u32,
    pub config: Settings,
    capture: RunCapture,
    pub geometry: geometry::Geometry,
    pub plan: Plan,
    pub reference: reference::Reference,
    pub scene_command: String,
    pub live: Live,
    pub view: View,
    pub linux: VecDeque<String>,
    pub stm: VecDeque<String>,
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
    pub step: u64,
    pub bench: Value,
    bench_view: Option<bench::Bench>,
    pub pending: usize,
    pub until: Option<(&'static str, u64)>,
    pub speed: f64,
    pub clean: bool,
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
unsafe extern "C" fn receive(user: usize, p: *const u8, n: usize) {
    if n != 0 && !p.is_null() {
        let sink = unsafe { &*(user as *const mpsc::Sender<Vec<u8>>) };
        let _ = sink.send(unsafe { std::slice::from_raw_parts(p, n) }.to_vec());
    }
}
unsafe extern "C" fn collect(user: usize, p: *const u8, n: usize) {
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
struct Context(usize);
impl Drop for Context {
    fn drop(&mut self) {
        unsafe { ffi::free(self.0) }
    }
}
/// What the board takes besides the boot directory and the MCU's image.
fn select_board_files(ctx: usize, config: &Settings) -> Result<()> {
    // Roles and kinds of `sweepersim_native_processor_v1` (native-options.h).
    const MCU: u32 = 1;
    const LINUX: u32 = 2;
    const LIBRARY: u32 = 2;
    let mut status = 0;
    if config.linux_library {
        status |= unsafe { ffi::processor(ctx, LINUX, LIBRARY, cpath(&config.nav)?.as_ptr()) };
    }
    if config.flash.as_os_str().is_empty() {
        status |= unsafe { ffi::processor(ctx, MCU, LIBRARY, cpath(&config.mcu)?.as_ptr()) };
    }
    if !config.linux_image.as_os_str().is_empty() {
        status |= unsafe { ffi::board_flash(ctx, cpath(&config.linux_image)?.as_ptr()) };
    }
    if status != 0 {
        return Err(s::error_processor_files_rejected());
    }
    Ok(())
}
/// Each processor slot that a session without a board fills, and its library.
fn firmware_slots(config: &Settings) -> Result<Vec<(CString, CString)>> {
    let slot = |name: &str, library: &Path| Ok((CString::new(name).map_err(err)?, cpath(library)?));
    if !config.whole.as_os_str().is_empty() {
        return Ok(vec![slot("all", &config.whole)?]);
    }
    let robot = catalog::robot(config.robot_value())?;
    robot
        .processors
        .iter()
        .filter(|p| p.role != "neither")
        .map(|p| {
            let library = if p.role == "motion" {
                &config.mcu
            } else {
                &config.nav
            };
            slot(&p.slot, library)
        })
        .collect()
}
impl Session {
    pub fn start(config: Settings) -> Result<Self> {
        let board = config.board();
        let bench = config.bench();
        config.check()?;
        let plan = Plan::read(&config.scene)?;
        let value = config.robot_value();
        let geometry = geometry::read(value)?;
        let robot = CString::new(value).map_err(err)?;
        let description = sweepersim_robots::by_name(value).map_or_else(
            || PathBuf::from(value),
            |r| root().join("robots").join(r.dir).join("robot.sdf"),
        );
        let bins = assets::lidar_samples(&description)?;
        let mut bytes = Vec::<u8>::new();
        if unsafe {
            ffi::scene_command(
                cpath(&config.scene)?.as_ptr(),
                collect,
                (&mut bytes as *mut Vec<u8>) as usize,
            )
        } != 0
        {
            return Err(String::from_utf8_lossy(&bytes).into_owned());
        }
        let command = String::from_utf8(bytes).map_err(err)?;
        let scene = CString::new(command.as_bytes()).map_err(err)?;
        let root_dir = cpath(&config.boot)?;
        let kernel =
            if config.kernel.as_os_str().is_empty() || config.kernel == config.boot.join("Image") {
                None
            } else {
                Some(cpath(&config.kernel)?)
            };
        let flash = cpath(&config.flash)?;
        let libraries = if board || bench {
            Vec::new()
        } else {
            firmware_slots(&config)?
        };
        let image = if bench {
            fs::read(&config.flash).map_err(err)?
        } else {
            vec![]
        };
        let dir = if cfg!(windows) || output().join("worker").is_dir() {
            output().join("worker")
        } else {
            root().join(".work/unicorn/linux")
        };
        let lib = cpath(&dir.join(if cfg!(windows) {
            "unicorn.dll"
        } else {
            "libunicorn.so.2"
        }))?;
        let shims = cpath(&dir)?;
        let ctx = unsafe { ffi::create() };
        if ctx == 0 {
            return Err(s::fault_cannot_allocate_session());
        }
        let guard = Context(ctx);
        if board || bench {
            if unsafe { ffi::board_robot(ctx, robot.as_ptr()) } != 0 {
                return Err(s::error_board_robot_rejected());
            }
        } else if unsafe { ffi::firmware_robot(ctx, robot.as_ptr()) } != 0 {
            return Err(s::error_native_robot_rejected());
        }
        if board {
            select_board_files(ctx, &config)?;
        }
        if board && config.map_saving && unsafe { ffi::board_map_saving(ctx, 1) } != 0 {
            return Err(s::error_map_saving_rejected());
        }
        let capture = RunCapture::attach(&guard, &config)?;
        let (tx, rx) = mpsc::channel::<Vec<u8>>();
        let mut s = Self {
            ctx,
            worker: None,
            rx,
            partial: vec![],
            before: snapshot().run,
            view: View::new(plan.soft.is_some()),
            plan,
            reference: reference::Reference::default(),
            config,
            capture,
            geometry,
            scene_command: command.clone(),
            live: Live::default(),
            linux: Default::default(),
            stm: Default::default(),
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
            step: 0,
            bench: Value::Null,
            bench_view: bench.then(bench::Bench::new).transpose()?,
            pending: 0,
            until: None,
            speed: 1.,
            clean: false,
        };
        std::mem::forget(guard);
        s.send(if bench { &command } else { "trace on" });
        if board {
            s.send("robot-map 2");
        }
        s.worker = Some(
            thread::Builder::new()
                .name("SweeperSim".into())
                .spawn(move || {
                    let user = (&tx as *const mpsc::Sender<Vec<u8>>) as usize;
                    unsafe {
                        if board {
                            ffi::run_oem(
                                ctx,
                                root_dir.as_ptr(),
                                kernel.as_ref().map_or(std::ptr::null(), |p| p.as_ptr()),
                                flash.as_ptr(),
                                scene.as_ptr(),
                                lib.as_ptr(),
                                shims.as_ptr(),
                                0.,
                                0,
                                receive,
                                user,
                            )
                        } else if bench {
                            ffi::run_bench(ctx, image.as_ptr(), image.len(), 64, receive, user)
                        } else {
                            let slots: Vec<_> = libraries.iter().map(|(s, _)| s.as_ptr()).collect();
                            let files: Vec<_> = libraries.iter().map(|(_, f)| f.as_ptr()).collect();
                            ffi::run_firmware(
                                ctx,
                                slots.as_ptr(),
                                files.as_ptr(),
                                slots.len() as u32,
                                scene.as_ptr(),
                                0.,
                                receive,
                                user,
                            )
                        }
                    }
                })
                .map_err(err)?,
        );
        Ok(s)
    }
    pub fn running(&self) -> bool {
        self.worker.is_some()
    }
    /// Record the MCU's transfers only while a view that draws them is on
    /// screen, or while the user records the run. Call with what the frontend
    /// shows; a bench always records.
    pub fn set_tracing(&mut self, on_screen: bool) {
        let on = on_screen || !self.config.record.as_os_str().is_empty();
        if self.config.bench() || on == self.tracing || !self.running() {
            return;
        }
        if self.send(if on { "trace on" } else { "trace off" }) {
            let now = self.live.ticks.max(self.events.back().map_or(0, |e| e.0));
            mark_tracing(&mut self.gaps, on, now);
            self.tracing = on;
        }
    }
    fn send(&mut self, cmd: &str) -> bool {
        if self.stopping || self.status.is_some() {
            return false;
        }
        let code = unsafe { ffi::send(self.ctx, cmd.as_ptr(), cmd.len()) };
        if code != 0 {
            if code != 3 {
                self.error = s::error_command_rejected(&code.to_string());
            }
            return false;
        }
        self.stopping = cmd == "quit";
        if self.config.bench() && !self.stopping {
            self.pending += 1;
        }
        true
    }
    pub fn toggle(&mut self) {
        if self.config.bench() {
            self.until = None;
            self.paused = !self.paused;
        } else {
            self.send(if self.paused { "resume" } else { "pause" });
        }
    }
    pub fn advance(&mut self, ticks: u64) {
        if self.config.bench() {
            self.paused = true;
            self.until = None;
            if self.pending == 0 {
                self.send(&format!("step {ticks}"));
            }
        } else if !self.config.board() {
            if !self.paused {
                self.send("pause");
            }
            self.send("step");
        }
    }
    pub fn key(&mut self, key: char) {
        if self.config.bench() {
            return;
        }
        let board = self.config.board();
        if self.send(&format!("key {key}{}", if board { "" } else { " 250" })) && !board {
            let code = match key {
                'A' => 1,
                'B' => 2,
                'C' => 3,
                _ => return,
            };
            match self.view.accepted(code) {
                Ok(clean) => self.clean = clean,
                Err(e) => self.error = e,
            }
        }
    }
    pub fn uart(&mut self, text: &str) {
        if self.config.board() {
            for bytes in format!("{text}\r").as_bytes().chunks(480) {
                let hex: String = bytes.iter().map(|b| format!("{b:02x}")).collect();
                self.send(&format!("uart0 {hex}"));
            }
        }
    }
    pub fn poll(&mut self) {
        if self.status.is_some() {
            return;
        }
        self.drain();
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
        self.view.poll(bench, &self.live);
        if self
            .config
            .start_at
            .is_some_and(|t| self.live.sequence > 0 && self.live.ticks as f64 >= t * HZ)
        {
            self.config.start_at = None;
            self.key('A');
        }
        if bench && self.pending == 0 && !self.paused && self.error.is_empty() {
            if self.until.is_some_and(|(k, v)| {
                self.bench[k].as_u64().unwrap_or(0) > v
                    && (k != "replies" || self.bench["version"] == true)
            }) {
                self.paused = true;
                self.until = None;
            } else {
                self.send(&format!("step {}", (2400000. * self.speed) as u64));
            }
        }
        if self.worker.as_ref().is_some_and(|w| w.is_finished()) {
            self.finish();
        }
    }
    fn finish(&mut self) {
        if let Some(worker) = self.worker.take() {
            let code = worker.join().unwrap_or(-1);
            self.status = Some(code);
            self.drain();
            if code != 0 && self.error.is_empty() {
                self.error = s::error_engine_stopped(&code.to_string());
            }
        }
    }
    fn drain(&mut self) {
        while let Ok(bytes) = self.rx.try_recv() {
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
    }
    fn line(&mut self, line: &str) {
        if self.config.bench() && line.starts_with('{') {
            if let Ok(data) = serde_json::from_str::<Value>(line) {
                self.pending = self.pending.saturating_sub(1);
                if let Some(msg) = data["error"].as_str() {
                    self.error = msg.into();
                    self.paused = true;
                    return;
                }
                let r = &mut self.live;
                let m = &data["motion"];
                r.ticks = data["ticks"].as_u64().unwrap_or(0);
                r.sequence = r.ticks + 1;
                // Scene attachment changes the chassis-to-room transform, not odometry.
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
            1 => bounded(&mut self.linux, packet.text().into(), 500),
            2 => bounded(&mut self.stm, packet.text().into(), 500),
            3 => {
                self.core.extend(
                    packet
                        .fields()
                        .map(|(key, value)| (key.into(), value.into())),
                );
                self.core.remove("run_speed");
                self.core.remove("clock_gap");
                if let Some(speed) = packet.speed() {
                    self.core.insert("run_speed".into(), format!("{speed:.2}×"));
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
            15 => self.step = packet.step(),
            16 => self.error = packet.text().to_owned(),
            _ => {}
        }
        Ok(())
    }
}
fn bounded<T>(queue: &mut VecDeque<T>, value: T, limit: usize) {
    if queue.len() >= limit {
        queue.pop_front();
    }
    queue.push_back(value);
}
impl Drop for Session {
    fn drop(&mut self) {
        self.send("quit");
        self.finish();
        unsafe { ffi::free(self.ctx) }
    }
}

/// Snapshot the file and electrical option before starting the background run.
struct RunCapture {
    path: PathBuf,
    power: bool,
}
impl RunCapture {
    fn magic(&self) -> &'static [u8; 8] {
        if self.power {
            b"RSimTLM2"
        } else {
            b"RSimTLM1"
        }
    }
    fn attach(context: &Context, config: &Settings) -> Result<Self> {
        let power = config.board() && config.power;
        let worker = config
            .board()
            .then(|| {
                cpath(&output().join(if cfg!(windows) {
                    "sweepersim-unicorn-worker.exe"
                } else {
                    "sweepersim-unicorn-worker"
                }))
            })
            .transpose()?;
        // native-options.h copies the path into this session. The process
        // environment and other runs are unaffected.
        let ptr = worker.as_ref().map_or(std::ptr::null(), |s| s.as_ptr());
        let rc = unsafe { ffi::run_options(context.0, u32::from(power), ptr) };
        if rc != 0 {
            return Err(s::error_options_rejected(&rc.to_string()));
        }
        let path = config.record.clone();
        if !path.as_os_str().is_empty() {
            let file = fs::OpenOptions::new()
                .create_new(true)
                .write(true)
                .open(&path)
                .map_err(err)?;
            #[cfg(unix)]
            let rc = {
                use std::os::fd::AsRawFd;
                unsafe { ffi::record(context.0, file.as_raw_fd()) }
            };
            #[cfg(windows)]
            let rc = {
                use std::os::windows::io::AsRawHandle;
                unsafe { ffi::record_handle(context.0, file.as_raw_handle() as usize) }
            };
            if rc != 0 {
                return Err(s::error_cannot_attach_recording());
            }
        }
        Ok(Self { path, power })
    }
}
#[cfg(test)]
mod recording_tests {
    use super::*;
    #[test]
    fn standard_board_recording_is_tlm1() {
        let cfg = Settings {
            boot: "board".into(),
            ..Settings::default()
        };
        let ctx = Context(unsafe { ffi::create() });
        let capture = RunCapture::attach(&ctx, &cfg).unwrap();
        assert_eq!(capture.magic(), b"RSimTLM1");
    }

    #[test]
    fn concurrent_captures_keep_start_options() {
        let env =
            || ["SWEEPERSIM_TELEMETRY_POWER", "SWEEPERSIM_UNICORN_WORKER"].map(std::env::var_os);
        let before = env();
        let both = std::sync::Barrier::new(2);
        let run = |power| {
            both.wait();
            let root = std::env::temp_dir().join(format!(
                "desktop-options-{}-{power}-{}",
                std::process::id(),
                std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .unwrap()
                    .as_nanos()
            ));
            fs::create_dir(&root).unwrap();
            let mut cfg = Settings {
                boot: root.clone(),
                record: root.join("test.tlm"),
                power,
                ..Settings::default()
            };
            let ctx = Context(unsafe { ffi::create() });
            let capture = RunCapture::attach(&ctx, &cfg).unwrap();
            cfg.power = !power;
            cfg.record.clear();
            // The native recorder opens before the board validates duration.
            // Rejection here precedes boot input access and worker creation.
            let invalid = c"missing".as_ptr();
            let mut diagnostic = Vec::<u8>::new();
            let rc = unsafe {
                ffi::run_oem(
                    ctx.0,
                    invalid,
                    std::ptr::null(),
                    invalid,
                    c"lidar 2 2 1 1 1 0 ....".as_ptr(),
                    invalid,
                    invalid,
                    1.0e10,
                    0,
                    collect,
                    (&mut diagnostic as *mut Vec<u8>) as usize,
                )
            };
            assert_ne!(rc, 0);
            assert!(String::from_utf8_lossy(&diagnostic).contains("invalid virtual duration"));
            drop(ctx);
            let bytes = fs::read(&capture.path).unwrap();
            assert_eq!(
                capture.magic(),
                if power { b"RSimTLM2" } else { b"RSimTLM1" }
            );
            assert_eq!(&bytes[..8], capture.magic());
            assert!(bytes.ends_with(b"RSimIDX1"));
            capture.verify().unwrap();
            let wrong = RunCapture {
                path: capture.path.clone(),
                power: !power,
            };
            assert!(wrong.verify().is_err());
            fs::remove_file(capture.path).unwrap();
            fs::remove_dir(root).unwrap();
        };
        std::thread::scope(|s| {
            s.spawn(|| run(false));
            s.spawn(|| run(true));
        });
        assert_eq!(env(), before);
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
