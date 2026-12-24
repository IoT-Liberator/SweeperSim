// SPDX-License-Identifier: Apache-2.0
//! Native, trusted-local-plugin SIL; no MCU emulator or Linux guest is booted.
//!
//! Launch the bundled helper directly with --sil --mcu-library FILE
//! --navigation-library FILE [--seconds N] [--control-stdin]. The first stdin
//! line must be the existing `lidar W H CELL X Y YAW GRID [AX AY BX BY]
//! [mesh=PATH] [surface=PATH]` command. Subsequent lines accept `key A|B|C MS`, `button MS`,
//! `lds-bumper MS`, `drive MPS RAD_S`, `pause`, `resume`, `step` (one control tick while
//! paused), `speed FACTOR`, `trace on|off` and `quit`. Time advances autonomously,
//! paced to wall time, in 1 ms controller increments; the shared physics
//! steps every 2.5 ms with the duty the MCU plugin last returned.
//! With --control-stdin, EOF stops the runner; otherwise EOF is ignored.
//! Only `POSE x=... y=... yaw=... rays=...` (200 ms) and `SCAN_RAYS [...]`
//! (40 ms) observer lines expose truth.
//!
//! The same [`native::Engine`] also backs headless sessions, which step it
//! one control tick at a time at any pace and read its typed results; the
//! text above is then only a projection of those results.
//!
//! ABI v1 (native C ABI, native endianness/alignment; declarations below are
//! the contract). Each dylib exports these three unmangled C symbols:
//!
//!     void *s50_sil_v1_create(uint32_t abi, uint32_t role);
//!     int32_t s50_sil_v1_step(void *ctx, const Sensors *sensors,
//!                           const Actuation *request, Actuation *result);
//!     void s50_sil_v1_destroy(void *ctx);
//!
//! abi=1. Role 1 controls the MCU, 2 is navigation, 3 is a direct AP.
//! A direct AP consumes the drive request and alone drives physics.
//! An optional sweepersim_fw_profile_v1() -> u32 returns the profile number.
//! NULL create or nonzero step fails
//! the run. Every successful create has exactly one destroy before dlclose.
//! Inputs are borrowed only during step; callbacks are serial on this thread.
//! Plugins must not unwind, retain pointers, or write stdout (use stderr).
//! These are trusted native libraries, NOT a security sandbox.
//!
//! All structs are repr(C), fixed-size POD; C arrays have the stated lengths.
//! `abi` and `size` are uint32_t headers. Outputs start as zero actuation with
//! valid headers; plugins must preserve those headers. Unknown flags fail.
//! Actuation flags: bit 0 = duty[2] valid (left/right, -1..1), bit 1 = velocity
//! valid (linear m/s, angular rad/s). Both may be provided. No flags means no
//! setpoint. Navigation receives the optional stdin drive request; MCU receives
//! navigation's result. MCU duty alone drives physics; absent duty means stop.
//! The host does not substitute a controller for either plugin.
//!
//! Sensors contains simulation ticks (72 MHz), dt seconds, cumulative encoder
//! pulses, measured wheel m/s, IMU SI accel/gyro and Bosch raw values, bumper
//! and cliff bitmasks, panel keys (A/B/C bits 0/1/2), and LDS bumper bit 0.
//! Rays are actual incremental shared-Lidar measurements, not a synthetic
//! summary: tick, bin 0..359, metres (0 = no return), and robot-relative angle
//! in radians, clockwise from -98.4 degrees. The scanner's turntable sits where
//! the robot's body carries it, nominally +0.031 m forward of the axle.
//! Only ray_count entries are valid. No map, placement, or other ground truth is
//! passed to plugins. Sensors are from the end of the previous interval; both
//! plugins see the identical measurement batch.

pub(crate) mod board;
pub(crate) mod codec;
#[cfg(any(unix, windows))]
pub(crate) mod firmware;
pub(crate) mod link;
pub mod names;
pub mod register_library;
pub(crate) mod recording;
pub fn run(robot: std::sync::Arc<crate::robot::Robot>) -> Result<(), String> {
    native::run(robot)
}

/// Run SIL on the calling thread. `control` polls for the next command;
/// `None` means no command is ready. Send `quit` to stop a continuous run.
pub(super) fn run_in_process(
    graph: &native::Graph,
    scene: &str,
    seconds: Option<f64>,
    recorder: Option<crate::observe::telemetry::Recorder>,
    out: &mut dyn std::io::Write,
    control: &mut dyn FnMut() -> Option<String>,
) -> Result<(), String> {
    native::worker(graph, scene, seconds, recorder, out, &mut |paused| {
        let command = control();
        if paused && command.is_none() {
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        Ok(command)
    })
}

pub(crate) mod native {
    use crate::{
    sensors::lidar::{self, Lidar},
    physics::{PhysicsHandle, Reply, Request, TickReply, SPAN},
};
    use std::{
        ffi::c_void,
        fmt::Write as _,
        io::{self, BufRead, BufReader, Write},
        path::{Path, PathBuf},
        sync::mpsc,
        time::{Duration, Instant},
    };

    /// Board ticks (72 MHz) per control tick of 1 ms.
    pub(crate) const TICK: u64 = sweepersim_sil::TICKS_PER_MS;
    /// Observer cadence of the legacy text: rays every 40 ms, pose every 200 ms.
    pub(crate) const SCAN_MS: u64 = 40;
    pub(crate) const POSE_MS: u64 = 200;

    pub use sweepersim_sil::{Actuation, Ray, Sensors};
    use sweepersim_sil::{self as abi, io as io_abi, v2, Topology};
    use crate::sil::link::{Link, LinkConfig};
    use sweepersim_sil::tape;
    use crate::sil::recording::Tape;
    use std::sync::Arc;

    /// Immutable wiring for one robot in one world. Launching/resetting
    /// opens a fresh context for each role even if paths are identical.
    #[derive(Clone)]
    pub(crate) struct Graph {
        pub robot: Arc<crate::robot::Robot>,
        pub topology: Topology,
        mcu: Option<PathBuf>,
        navigation: PathBuf,
        /// `navigation` is one firmware library that is the whole robot.
        whole: bool,
        /// The processor link instead of same-step delivery.
        pub link: Option<LinkConfig>,
        /// Record what each library is given and returns.
        pub record: Option<crate::host::RecordInputs>,
        /// Header lines of a recording that only the host knows.
        pub identity: Vec<(&'static str, String)>,
        /// Each processor gets only what it has on the real board.
        pub strict: bool,
        /// Directory of the slots' persistent storage, kept between sessions.
        pub storage: Option<PathBuf>,
        /// Mixed into the IMU noise and told to v2 libraries.
        pub seed: u64,
    }

    impl Graph {
        pub(crate) fn resolve(name: Option<&str>) -> Result<Arc<crate::robot::Robot>, String> {
            let name = name.unwrap_or(crate::robot::default_id());
            let model = crate::robot::resolve_value(name)?;
            Ok(Arc::new(model.robot))
        }

        pub(crate) fn new(
            robot: Arc<crate::robot::Robot>, mcu: Option<PathBuf>, navigation: PathBuf,
        ) -> Result<Self, String> {
            let topology = robot.topology();
            match (topology, mcu.is_some()) {
                (Topology::Distributed, false) => return Err("--mcu-library FILE is required".into()),
                (Topology::Direct, true) => return Err("direct AP owns traction, omit --mcu-library".into()),
                _ => {}
            }
            Ok(Self { whole: false, robot, topology, mcu, navigation, link: None, record: None, identity: Vec::new(), strict: false, storage: None, seed: 0 })
        }
    }

    impl Graph {
        /// A library in each processor's slot, or one in the slot `all`, as
        /// the engine's rules take them.
        pub(crate) fn of(robot: Arc<crate::robot::Robot>, libraries: &[(String, PathBuf)]) -> Result<Self, String> {
            let filled = libraries.iter().map(|(slot, _)| (slot.as_str(), crate::robot::ImageKind::FirmwareLibrary)).collect();
            crate::robot::check(&robot, &filled).map_err(|refusal| refusal.detail)?;
            let in_slot = |name: &str| libraries.iter().find(|(slot, _)| slot == name).map(|(_, file)| file.clone());
            if let Some(library) = in_slot(crate::robot::ALL) {
                return Ok(Self::whole(robot, library));
            }
            let of_slot = |role: fn(&crate::robot::ProcessorSpec) -> bool| {
                robot.processors.iter().find(|p| role(p)).and_then(|p| in_slot(&p.name))
            };
            let navigation = of_slot(|p| p.navigates()).ok_or("no library for the navigating processor")?;
            let mcu = of_slot(|p| p.role == crate::robot::Role::Motion);
            Self::new(robot, mcu, navigation)
        }

        /// One firmware library as the whole robot.
        fn whole(robot: Arc<crate::robot::Robot>, library: PathBuf) -> Self {
            let topology = robot.topology();
            Self { whole: true, robot, topology, mcu: None, navigation: library, link: None, record: None, identity: Vec::new(), strict: false, storage: None, seed: 0 }
        }

        /// Each processor that runs a library of the firmware interface, the
        /// navigating one first: its name, its role and the file. `None` for
        /// libraries of the software-in-the-loop interfaces.
        fn firmware(&self) -> Result<Option<Vec<(String, Role, &Path)>>, String> {
            if self.whole {
                return Ok(Some(vec![(crate::robot::ALL.into(), Role::Both, self.navigation.as_path())]));
            }
            let speaks = firmware::exported(&self.navigation)?;
            let other = self.mcu.as_deref().map(firmware::exported).transpose()?;
            if other.is_some_and(|other| other != speaks) {
                return Err("both processors' libraries must be built for the same interface".into());
            }
            if !speaks {
                return Ok(None);
            }
            let files = std::iter::once(&self.navigation).chain(&self.mcu);
            let named = crate::robot::lanes(&self.robot.processors).into_iter().zip(files);
            Ok(Some(
                named
                    .map(|(name, file)| {
                        let of_name = self.robot.processors.iter().find(|p| p.name == name);
                        let role = of_name.map_or(Role::Neither, |p| p.role);
                        (name, role, file.as_path())
                    })
                    .collect(),
            ))
        }
    }

    #[cfg(unix)]
    use std::{ffi::{c_char, CStr, CString}, os::unix::ffi::OsStrExt};

    #[cfg(unix)]
    #[cfg_attr(target_os = "linux", link(name = "dl"))]
    extern "C" {
        fn dlopen(path: *const c_char, flags: i32) -> *mut c_void;
        fn dlsym(handle: *mut c_void, name: *const c_char) -> *mut c_void;
        fn dlclose(handle: *mut c_void) -> i32;
        fn dlerror() -> *const c_char;
    }

    #[cfg(unix)]
    fn loader_error() -> String {
        unsafe {
            let p = dlerror();
            if p.is_null() {
                "dynamic loader failure".into()
            } else {
                CStr::from_ptr(p).to_string_lossy().into_owned()
            }
        }
    }

    #[cfg(unix)]
    pub(crate) struct Library(*mut c_void);

    #[cfg(unix)]
    impl Library {
        pub(crate) fn open(path: &Path) -> Result<Self, String> {
            let path = std::fs::canonicalize(path).map_err(|e| format!("{}: {e}", path.display()))?;
            let name = CString::new(path.as_os_str().as_bytes()).map_err(|e| e.to_string())?;
            let handle = unsafe { dlopen(name.as_ptr(), 2) }; // RTLD_NOW | RTLD_LOCAL
            if handle.is_null() {
                Err(format!("{}: {}", path.display(), loader_error()))
            } else {
                Ok(Self(handle))
            }
        }

        pub(crate) fn symbol(&self, name: &[u8]) -> Result<*mut c_void, String> {
            unsafe {
                dlerror();
                let symbol = dlsym(self.0, name.as_ptr().cast());
                if symbol.is_null() { Err(loader_error()) } else { Ok(symbol) }
            }
        }
    }

    #[cfg(windows)]
    pub(crate) struct Library(libloading::Library);

    #[cfg(windows)]
    impl Library {
        pub(crate) fn open(path: &Path) -> Result<Self, String> {
            let path = path.canonicalize().map_err(|e| format!("{}: {e}", path.display()))?;
            // Only the two user-selected SIL plugins use this loader.
            unsafe { libloading::Library::new(&path) }.map(Self)
                .map_err(|e| format!("{}: {e}", path.display()))
        }

        pub(crate) fn symbol(&self, name: &[u8]) -> Result<*mut c_void, String> {
            unsafe { self.0.get::<*mut c_void>(name) }.map(|s| *s)
                .map_err(|e| format!("{}: {e}", String::from_utf8_lossy(name)))
        }
    }

    #[cfg(unix)]
    impl Drop for Library {
        fn drop(&mut self) {
            unsafe { dlclose(self.0); }
        }
    }

    mod plugin;
    use plugin::*;
    use crate::robot::Role;
    use crate::sil::{firmware::{self, Firmware, PORT_BYTES}, names::Sink};

    fn number<T: std::str::FromStr>(s: Option<&str>) -> Result<T, String> {
        s.and_then(|s| s.parse().ok()).ok_or_else(|| "missing or invalid command argument".into())
    }

    fn finite(s: Option<&str>) -> Result<f64, String> {
        let n: f64 = number(s)?;
        if n.is_finite() { Ok(n) } else { Err("non-finite number".into()) }
    }

    /// The `lidar W H CELL X Y YAW GRID [AX AY BX BY] [mesh=PATH]
    /// [surface=PATH]` scene command.
    #[derive(Clone, Debug, PartialEq)]
    pub(crate) struct SceneSpec {
        pub width: usize,
        pub height: usize,
        pub cell: f64,
        /// Start pose of the axle in scene metres and radians.
        pub start: [f64; 3],
        pub grid: String,
        /// Step edge: floor to the right of A->B, within the tread, is missing.
        pub edge: Option<[f64; 4]>,
        /// Geometry beside the grid (see `ground`).
        pub ground: crate::scene::geometry_files::GroundSpec,
    }

    impl SceneSpec {
        pub(crate) fn parse(scene: &str) -> Result<Self, String> {
            let (scene, ground) = crate::scene::geometry_files::GroundSpec::split(scene)?;
            let mut words = scene.split_ascii_whitespace();
            if words.next() != Some("lidar") { return Err("first stdin line must attach lidar".into()); }
            let width: usize = number(words.next())?;
            let height: usize = number(words.next())?;
            let cell = finite(words.next())?;
            let start = [finite(words.next())?, finite(words.next())?, finite(words.next())?];
            let grid = words.next().ok_or("missing lidar grid")?.to_owned();
            let edge = if let Some(ax) = words.next() {
                Some([finite(Some(ax))?, finite(words.next())?, finite(words.next())?, finite(words.next())?])
            } else { None };
            if words.next().is_some() { return Err("extra lidar arguments".into()); }
            Ok(Self { width, height, cell, start, grid, edge, ground })
        }
    }

    /// The header of a recording: what a replay must know and what identifies
    /// the run.
    fn header(graph: &Graph, spec: &crate::host::RecordInputs, soc: Option<f64>) -> Result<Vec<(String, String)>, String> {
        let hash = |bytes: &[u8]| format!("fnv1a64:{:016x}", tape::fnv1a64(bytes));
        let library = |path: &Path| -> Result<String, String> {
            std::fs::read(path).map(|b| hash(&b)).map_err(|e| format!("{}: {e}", path.display()))
        };
        let names = crate::robot::lanes(&graph.robot.processors);
        let slots = match &graph.mcu {
            Some(_) => format!("{}:{},{}:{}", names[0], graph.topology.ap_role(), names[1], abi::MCU),
            None => format!("{}:{}", names[0], graph.topology.ap_role()),
        };
        let link = graph.link.as_ref().map_or_else(|| "off".into(), |l| {
            format!("baud={},latency_us={},jitter_us={},seed={}", l.baud, l.latency_us, l.jitter_us, l.seed)
        });
        let fixed = [
            ("contract", format!("sil={} io={} v2={}", abi::ABI, io_abi::ABI, v2::ABI)),
            ("engine", env!("CARGO_PKG_VERSION").to_string()),
            ("step_ns", "1000000".into()),
            ("ticks_per_step", TICK.to_string()),
            ("config_bytes", std::mem::size_of::<v2::Config>().to_string()),
            ("input_bytes", std::mem::size_of::<v2::Input>().to_string()),
            ("output_bytes", std::mem::size_of::<v2::Output>().to_string()),
            ("robot", graph.robot.name.clone()),
            ("robot_id", graph.robot.model.profile.to_string()),
            ("slots", slots),
            ("strict", graph.strict.to_string()),
            ("link", link),
            ("from_step", spec.from_ms.to_string()),
        ];
        let mut header: Vec<(String, String)> = fixed.into_iter().map(|(key, value)| (key.into(), value)).collect();
        header.push((format!("library.{}", names[0]), library(&graph.navigation)?));
        if let Some(mcu) = &graph.mcu {
            header.push((format!("library.{}", names[1]), library(mcu)?));
        }
        if let Some(soc) = soc {
            header.push(("battery_soc".into(), soc.to_string()));
        }
        header.extend(graph.identity.iter().map(|(key, value)| (key.to_string(), value.clone())));
        Ok(header)
    }

    /// Host wall time spent in each part of a control tick, for profiling.
    /// Diagnostic only: nothing the libraries see depends on it.
    #[derive(Clone, Copy, Debug, Default)]
    pub(crate) struct Profile {
        pub ticks: u64,
        /// All firmware calls.
        pub libraries: Duration,
        /// Round trips to the physics thread: the steps that begin in the
        /// tick, the scanner advanced through its end, the IMU sample and
        /// the inputs at that instant, all inside the physics requests.
        pub physics: Duration,
        /// Conversion of the acquired rays for the libraries.
        pub lidar: Duration,
        /// Requests sent to the physics thread.
        pub requests: u64,
        /// Physics steps taken.
        pub steps: u64,
        pub rays: u64,
    }

    /// One control tick's results, valid until the next call to [`Engine::tick`].
    pub(crate) struct TickReport<'a> {
        /// Index of the completed tick; virtual time is now `(ms + 1)` ms.
        pub ms: u64,
        /// Inputs the libraries saw during this tick.
        pub seen: &'a Sensors,
        /// Measurements at the end of the tick: the next tick's inputs.
        pub sensors: &'a Sensors,
        pub navigation: Actuation,
        /// Duty applied to the motors during this tick.
        pub duty: [f64; 2],
        /// Axle pose in scene coordinates at the end of the tick, the height
        /// of the axle point, and the chassis roll and pitch.
        pub pose: [f64; 3],
        pub z_roll_pitch: [f64; 3],
        /// Rays acquired during the tick, in scene coordinates.
        pub rays: &'a [lidar::Ray],
    }

    type Transport = dyn FnMut(&Sensors, &Actuation) -> Result<Actuation, String> + Send;

    /// A graph has exactly one traction owner. The distributed AP publishes a
    /// request to the MCU in the same 1 ms cycle. The direct AP owns its PWM.
    enum Controllers {
        /// Libraries of the firmware interface, the navigating one first.
        Firmware(Vec<Firmware>),
        Distributed { navigation: Plugin, mcu: Plugin },
        Direct(Plugin),
        Stream(Box<Transport>),
    }

    /// What one control cycle decided. `board` holds the pin outputs when the
    /// owning slot uses the extension, `scanner` the AP's scanner duty.
    struct Decided {
        navigation: Actuation,
        motors: Actuation,
        board: Option<io_abi::Outputs>,
        scanner: Option<f64>,
    }

    /// What the outputs of the firmware drive; a sink nobody has stays at 0.
    fn commands(of: impl Fn(Sink) -> Option<f64>) -> Decided {
        let drive = |sink| of(sink).unwrap_or(0.0);
        let motors = Actuation {
            flags: 1,
            duty: [drive(Sink::WheelDuty(0)), drive(Sink::WheelDuty(1))],
            ..Actuation::default()
        };
        let board = io_abi::Outputs {
            flags: if drive(Sink::ChargerGate) >= 0.5 { io_abi::CHARGE_ENABLE } else { 0 },
            main_brush: drive(Sink::MainBrush),
            side_brush: drive(Sink::SideBrush),
            fan: drive(Sink::Fan),
            charge_current_a: drive(Sink::ChargerCurrent),
            led: std::array::from_fn(|i| drive(Sink::Led(i))),
            ..io_abi::Outputs::default()
        };
        Decided { navigation: Actuation::default(), motors, board: Some(board), scanner: of(Sink::Lidar) }
    }

    impl Controllers {
        fn extended(&self) -> bool {
            match self {
                Self::Distributed { navigation, mcu } => navigation.has_board() || mcu.has_board(),
                Self::Direct(ap) => ap.has_board(),
                Self::Stream(_) => false,
                Self::Firmware(_) => true,
            }
        }

        fn cycle(
            &mut self, wires: &mut Wires, sensors: &Sensors, board: Option<&io_abi::Board>, request: &Actuation,
        ) -> Result<Decided, String> {
            let none = io_abi::Outputs::default();
            let direct = match self {
                Self::Firmware(processors) => {
                    let (robot, view) = (wires.robot, board.expect("firmware always has a board"));
                    let mut link = wires.link.as_deref_mut();
                    let alone = processors.len() == 1;
                    for (slot, firmware) in processors.iter_mut().enumerate() {
                        // A halted processor is not called.
                        // One library for the whole robot holds for either.
                        firmware.halted = wires.halted[slot] || (alone && wires.halted.contains(&true));
                        // The wire's directions are named after its sender: the
                        // navigating processor, slot 0, receives direction 1.
                        let toward = 1 - slot;
                        if firmware.halted {
                            if let Some(link) = &mut link {
                                link.miss_bytes(toward, wires.tick);
                            }
                            continue;
                        }
                        let received = link.as_mut().map_or_else(Vec::new, |l| l.receive_bytes(toward, wires.tick));
                        let room = link.as_ref().map_or(0, |l| PORT_BYTES.saturating_sub(l.on_the_way(slot)));
                        let wire = firmware::Wire { received: &received, room };
                        let time_ns = wires.tick / TICK * 1_000_000;
                        let record = wires.tape.as_deref_mut().map(|tape| (tape, slot as u8));
                        firmware.step(robot, time_ns, sensors, view, wires.rays, wires.edges, wire, record)?;
                        if let Some(link) = &mut link {
                            link.send_bytes(slot, wires.tick, firmware.sent());
                        }
                    }
                    return Ok(commands(|sink| processors.iter().find_map(|p| p.output(sink))));
                }
                Self::Distributed { navigation, mcu } => {
                    let (nav, ap) = navigation
                        .call(0, abi::NAVIGATION, wires, sensors, board, request, &none)
                        .map_err(|e| format!("navigation: {e}"))?;
                    // In link mode nothing of the AP reaches the MCU here.
                    let (to_mcu, asked) = match wires.link {
                        Some(_) => (Actuation::default(), none),
                        None => (nav, ap.unwrap_or(none)),
                    };
                    let (motors, outputs) = mcu
                        .call(1, abi::MCU, wires, sensors, board, &to_mcu, &asked)
                        .map_err(|e| format!("MCU: {e}"))?;
                    return Ok(Decided { navigation: nav, motors, board: outputs, scanner: ap.map(|o| o.scanner) });
                }
                Self::Direct(ap) => {
                    let (out, outputs) = ap
                        .call(0, abi::DIRECT, wires, sensors, board, request, &none)
                        .map_err(|e| format!("direct AP: {e}"))?;
                    // The scanner motor of a direct-AP robot is not modelled.
                    return Ok(Decided { navigation: out, motors: out, board: outputs, scanner: None });
                }
                Self::Stream(step) => {
                    let out = step(sensors, request)?;
                    if !out.valid() { return Err("invalid stream actuation".into()); }
                    out
                }
            };
            Ok(Decided { navigation: direct, motors: direct, board: None, scanner: None })
        }
    }

    /// Drive one direct AP from the same world engine as the plugin graph.
    /// Each step consumes the previous observation at 1 ms cadence. Only the
    /// evaluator receives the final map pose [x_m, y_m, yaw_rad]. An error
    /// stops the session before physics can consume an old command.
    /// A supplied press_start_ms holds Start for that many milliseconds from tick zero.
    pub fn run_direct(
        robot: &str,
        scene: &str,
        ticks: u64,
        press_start_ms: Option<u64>,
        step: impl FnMut(&Sensors, &Actuation) -> Result<Actuation, String> + Send + 'static,
    ) -> Result<[f64; 3], String> {
        run_direct_at(robot, scene, ticks, press_start_ms.map(|hold| (0, hold)), step)
    }

    /// Schedule Start as (start_ms, hold_ms). A 1 ms controller tick at
    /// start_ms reads the pressed key. Its release instant is exclusive.
    pub fn run_direct_at(
        robot: &str,
        scene: &str,
        ticks: u64,
        press: Option<(u64, u64)>,
        step: impl FnMut(&Sensors, &Actuation) -> Result<Actuation, String> + Send + 'static,
    ) -> Result<[f64; 3], String> {
        let robot = Graph::resolve(Some(robot))?;
        if robot.topology() != Topology::Direct {
            return Err("stream transport requires a direct AP".into());
        }
        run_stream(&robot, scene, ticks, press, step)
    }

    pub(crate) mod replay;

    fn run_stream(
        robot: &Arc<crate::robot::Robot>,
        scene: &str,
        ticks: u64,
        press: Option<(u64, u64)>,
        step: impl FnMut(&Sensors, &Actuation) -> Result<Actuation, String> + Send + 'static,
    ) -> Result<[f64; 3], String> {
        let spec = SceneSpec::parse(scene)?;
        let mut engine = Engine::world(robot, &spec, None, Controllers::Stream(Box::new(step)), None)?;
        for ms in 0..ticks {
            if let Some((_, hold)) = press.filter(|(at, _)| *at == ms) {
                engine.press(0, hold)?;
            }
            engine.tick()?;
        }
        Ok(engine.pose())
    }

    /// The native robot: its controller graph and the shared physics, advanced one
    /// 1 ms control tick at a time by its owning thread. Virtual time is the
    /// tick count; nothing here reads the wall clock except the profile.
    pub(crate) struct Engine {
        // Declared first: the libraries are destroyed before physics stops.
        scanner: lidar::Sensor,
        controllers: Controllers,
        physics: PhysicsHandle,
        /// Present when a library asked for the board I/O extension.
        board: Option<crate::sil::board::SilBoard>,
        link: Option<Link>,
        tape: Option<Tape>,
        strict: bool,
        halted: [bool; 2],
        robot: Arc<crate::robot::Robot>,
        spindle: crate::allwinner_r16::Spindle,
        /// The wheels' drop switches, wall code and floor bits at the end of
        /// the last tick, for the board view.
        drops: [bool; 2],
        wall: Option<u16>,
        recorder: Option<crate::observe::telemetry::Recorder>,
        sensors: Sensors,
        seen: Sensors,
        request: Actuation,
        releases: [u64; 4],
        ms: u64,
        rays: Vec<lidar::Ray>,
        /// The same rays as firmware is given them.
        beams: Vec<sweepersim_firmware::c::Ray>,
        pose: [f64; 3],
        z_roll_pitch: [f64; 3],
        profile: Profile,
    }

    /// The physics world of a scene, with the initial input edges (for a
    /// board that observes transitions) and the station standing in it.
    #[allow(clippy::type_complexity)]
    fn open_world(robot: &Arc<crate::robot::Robot>, scene: &SceneSpec, record: bool)
        -> Result<(PhysicsHandle, Vec<crate::physics::Event>, Option<crate::dock::Dock>), String>
    {
        let scan = Lidar::new(scene.width, scene.height, scene.cell, &scene.grid, scene.start, 0, [0.0; 3])?
            .with_sensor(robot.scanner())
            .with_ground_for(&scene.ground, robot)?;
        if !scan.can_place_for(robot.shell([0.0; 3]), robot.radius, &robot.model) { return Err("scene start overlaps obstacle or boundary".into()); }
        let station = scan.dock.clone();
        let physics = PhysicsHandle::with_robot(robot.clone(), false);
        if record { physics.send(Request::Record); }
        physics.send(Request::LoadLidar(Box::new(scan)));
        physics.send(Request::SetEdge(scene.edge));
        let Reply::ContactUpdate(inputs) = physics.send(Request::ContactUpdate(0)) else { unreachable!() };
        physics.send(Request::LidarClearDelta);
        Ok((physics, inputs, station))
    }

    impl Engine {
        /// Load the graph's libraries into a world. `soc` is the pack's charge at
        /// time zero for the board model.
        pub(crate) fn open(graph: &Graph, scene: &SceneSpec, soc: Option<f64>) -> Result<Self, String> {
            Self::load(graph, scene, None, soc)
        }

        fn open_recorded(
            graph: &Graph,
            scene: &SceneSpec,
            recorder: Option<crate::observe::telemetry::Recorder>,
        ) -> Result<Self, String> {
            Self::load(graph, scene, recorder, None)
        }

        fn load(
            graph: &Graph,
            scene: &SceneSpec,
            recorder: Option<crate::observe::telemetry::Recorder>,
            soc: Option<f64>,
        ) -> Result<Self, String> {
            let model = graph.robot.model.profile;
            let two = graph.mcu.is_some();
            let flags = u32::from(graph.strict) * v2::STRICT + u32::from(graph.link.is_some()) * v2::LINK;
            if let Some(processors) = graph.firmware()? {
                return Self::load_firmware(graph, scene, recorder, soc, processors);
            }
            let configs = [
                config(&graph.robot, graph.topology.ap_role(), flags, graph.link.as_ref(), graph.seed),
                config(&graph.robot, abi::MCU, flags, graph.link.as_ref(), graph.seed),
            ];
            let mut ap = Plugin::load(&graph.navigation, &configs[0], model)?;
            let mut mcu = match &graph.mcu {
                Some(path) => Some(Plugin::load(path, &configs[1], model)?),
                None => None,
            };
            if graph.link.is_some() {
                let Some(mcu) = &mcu else { return Err("the processor link needs two processors".into()) };
                if !(ap.is_v2() && mcu.is_v2()) {
                    return Err("link mode: both libraries must export sweepersim_sil_v2_create/step/destroy".into());
                }
            }
            let mut tape = match &graph.record {
                Some(spec) => Some(Tape::open(spec, &header(graph, spec, soc)?)?),
                None => None,
            };
            if let Some(tape) = &mut tape {
                for (slot, config) in configs.iter().take(1 + usize::from(two)).enumerate() {
                    tape.preamble(slot as u8, tape::CONFIG, |f| f.config(config))?;
                }
            }
            for (slot, plugin) in [Some(&mut ap), mcu.as_mut()].into_iter().enumerate() {
                let Some(plugin) = plugin else { continue };
                let name = &crate::robot::lanes(&graph.robot.processors)[slot];
                let file = graph.storage.as_ref().map(|dir| dir.join(format!("{name}.bin")));
                let initial = match &file {
                    Some(file) if file.is_file() => {
                        std::fs::read(file).map_err(|e| format!("persistent storage: {e}"))?
                    }
                    _ => Vec::new(),
                };
                if let Some(bytes) = plugin.open_storage(&initial, file)? {
                    if let Some(tape) = &mut tape {
                        tape.preamble(slot as u8, tape::STORAGE, |f| f.bytes.extend_from_slice(bytes))?;
                    }
                }
            }
            let controllers = match mcu {
                Some(mcu) => Controllers::Distributed { navigation: ap, mcu },
                None => Controllers::Direct(ap),
            };
            let mut engine = Self::world(&graph.robot, scene, recorder, controllers, soc)?;
            if graph.seed != 0 {
                engine.physics.send(Request::Reseed(graph.seed));
            }
            engine.link = graph.link.clone().map(Link::new);
            engine.tape = tape;
            engine.strict = graph.strict;
            Ok(engine)
        }

        fn load_firmware(
            graph: &Graph,
            scene: &SceneSpec,
            recorder: Option<crate::observe::telemetry::Recorder>,
            soc: Option<f64>,
            processors: Vec<(String, Role, &Path)>,
        ) -> Result<Self, String> {
            // Two processors are wired to each other; one has nobody to talk to.
            let link = match processors.len() {
                2 => Some(graph.link.clone().unwrap_or_default()),
                _ if graph.link.is_some() => return Err("one processor has no processor link".into()),
                _ => None,
            };
            let names: Vec<String> = processors.iter().map(|p| p.0.clone()).collect();
            let mut loaded = Vec::new();
            for (slot, (processor, role, file)) in processors.into_iter().enumerate() {
                let kept = graph.storage.as_ref().map(|dir| dir.join(format!("{processor}.bin")));
                let initial = match &kept {
                    Some(kept) if kept.is_file() => std::fs::read(kept).map_err(|e| format!("persistent storage: {e}"))?,
                    _ => Vec::new(),
                };
                let seat = firmware::Seat {
                    robot: &graph.robot,
                    processor: &processor,
                    role,
                    seed: graph.seed,
                    step_ns: 1_000_000,
                    storage: &initial,
                    peer: link.as_ref().map(|link| (names[1 - slot].as_str(), link.baud)),
                };
                loaded.push(Firmware::start(file, &seat, kept)?);
            }
            let mut tape = None;
            if let Some(spec) = &graph.record {
                let robots: Vec<_> = loaded.iter().map(Firmware::told).collect();
                let mut header = header(graph, spec, soc)?;
                // What only the software-in-the-loop interfaces have.
                header.retain(|(key, _)| {
                    !["contract", "ticks_per_step", "strict"].contains(&key.as_str()) && !key.ends_with("_bytes")
                });
                let written = tape.insert(Tape::firmware(spec, &header, &robots)?);
                for (slot, firmware) in loaded.iter().enumerate() {
                    written.storage(slot as u8, firmware.storage())?;
                }
            }
            let mut engine = Self::world(&graph.robot, scene, recorder, Controllers::Firmware(loaded), soc)?;
            engine.tape = tape;
            engine.link = link.map(Link::new);
            if graph.seed != 0 {
                engine.physics.send(Request::Reseed(graph.seed));
            }
            Ok(engine)
        }

        fn world(
            robot: &Arc<crate::robot::Robot>, scene: &SceneSpec, recorder: Option<crate::observe::telemetry::Recorder>,
            controllers: Controllers, soc: Option<f64>,
        ) -> Result<Self, String> {
            let (physics, initial, station) = open_world(robot, scene, recorder.is_some())?;
            let board = controllers.extended().then(|| {
                let mut board = crate::sil::board::SilBoard::new(robot.clone(), station.as_ref(), soc);
                board.queue(&initial);
                board.advance(0);
                board
            });
            let sensors = Sensors {
                abi: 1, size: std::mem::size_of::<Sensors>() as u32,
                dt: 0.001, ..Sensors::default()
            };
            let mut engine = Self {
                scanner: robot.scanner(), controllers, physics, recorder, sensors, seen: sensors,
                board,
                link: None,
                tape: None,
                strict: false,
                halted: [false; 2],
                robot: robot.clone(),
                spindle: crate::allwinner_r16::Spindle::new(),
                drops: [false; 2],
                wall: None,
                request: Actuation::default(),
                releases: [0; 4],
                ms: 0,
                rays: Vec::new(),
                beams: Vec::new(),
                pose: scene.start,
                z_roll_pitch: [0.0; 3],
                profile: Profile::default(),
            };
            // The physics grid starts at time zero with the motors off; this
            // first span also gives the inputs of the first control tick.
            let first = engine.request(0, [0.0; 2], true);
            engine.absorb(&first);
            engine.take_board(0, [0.0; 2]);
            if let Some(board) = &mut engine.board {
                board.advance(0);
            }
            engine.rays = first.rays;
            deliver(&engine.rays, &mut engine.sensors, engine.scanner)?;
            Ok(engine)
        }

        /// A request with the board model integrated around a physics step.
        fn stepped(&mut self, now: u64, duty: [f64; 2], imu: bool) -> Box<TickReply> {
            let motor = self.robot.model.wheel_motor;
            let step = now % SPAN == 0 && self.board.is_some();
            if let Some(board) = &mut self.board {
                if step {
                    board.before_step(now);
                    let volts = board.supply_v(motor);
                    self.physics.send(Request::Supply(volts));
                } else {
                    board.advance(now);
                }
            }
            let reply = self.request(now, duty, imu);
            if step {
                self.take_board(now, duty);
            }
            reply
        }

        /// Hand the board what the step at `now` computed.
        fn take_board(&mut self, now: u64, duty: [f64; 2]) {
            let Some(board) = &mut self.board else { return };
            let Reply::Board(step) = self.physics.send(Request::TakeBoard) else {
                unreachable!("the physics thread answers TakeBoard with Board")
            };
            (self.drops, self.wall) = (step.wheel_drop, step.wall);
            board.after_step(now, duty, &step);
        }

        /// One `Tick` round trip to the physics thread.
        fn request(&mut self, now: u64, duty: [f64; 2], imu: bool) -> Box<TickReply> {
            self.profile.requests += 1;
            if now % SPAN == 0 {
                self.profile.steps += 1;
            }
            match self.physics.send(Request::Tick { now, duty, illuminated: true, imu }) {
                Reply::Tick(reply) => {
                    if let Some(record) = &mut self.recorder {
                        if let Some(((gyro, accel), _, _)) = reply.imu {
                            record.imu(now, gyro, accel);
                        }
                        if let Some(s) = &reply.captured {
                            record.sample(&s.physics, &s.truth, &s.live);
                        }
                    }
                    reply
                }
                _ => unreachable!("the physics thread answers Tick with Tick"),
            }
        }

        /// Inputs and observations of the instant a `Tick` reached.
        fn absorb(&mut self, reply: &TickReply) {
            let sensors = &mut self.sensors;
            sensors.pulses = reply.pulses;
            sensors.wheels = reply.wheels;
            sensors.bumper = reply.bumper.into();
            sensors.cliff = reply.cliff.into();
            if let Some(((gyro_raw, accel_raw), accel, gyro)) = reply.imu {
                sensors.accel = accel;
                sensors.gyro = gyro;
                sensors.raw_gyro = gyro_raw;
                sensors.raw_accel = accel_raw;
            }
            if let Some(pose) = reply.scene_pose {
                self.pose = pose;
            }
            self.z_roll_pitch = [reply.z, reply.roll, reply.pitch];
        }

        /// The robot's processor slots, the navigating one first.
        pub(crate) fn lanes(&self) -> Vec<String> {
            crate::robot::lanes(&self.robot.processors)
        }

        /// A change to the world or a fault, from this instant on.
        pub(crate) fn disturb(&mut self, d: crate::physics::disturbances::Disturbance) -> Result<(), String> {
            use crate::physics::disturbances::Disturbance::{Bin, Cap};
            match d {
                crate::physics::disturbances::Disturbance::Link { direction, kind, on } => {
                    let link = self.link.as_mut().ok_or("this session has no processor link")?;
                    // Target 2 is both directions.
                    for d in 0..2 {
                        if direction == d || direction == 2 {
                            link.disturb(d, kind, on);
                        }
                    }
                }
                crate::physics::disturbances::Disturbance::Halt { slot, on } => {
                    if slot == 1 && self.robot.topology() == Topology::Direct {
                        return Err("this robot has one processor".into());
                    }
                    self.halted[slot] = on;
                }
                Bin { .. } if self.robot.topology() == Topology::Direct && self.robot.switches.is_none() => {
                    return Err("the bin switch is not modelled for this robot".into());
                }
                Bin { removed } => {
                    let board = self.board.as_mut()
                        .ok_or("the bin switch reaches only a library with the board I/O extension")?;
                    board.switched.bin_removed = removed;
                }
                Cap { pressed } => self.releases[3] = if pressed { u64::MAX } else { 0 },
                other => {
                    self.physics.send(Request::Disturb(other));
                }
            }
            Ok(())
        }

        /// The lines firmware printed since the last call, with the processor;
        /// `end` says that the run is over.
        pub(crate) fn take_console(&mut self, end: bool) -> Vec<(String, Vec<u8>)> {
            let Controllers::Firmware(processors) = &mut self.controllers else { return Vec::new() };
            processors
                .iter_mut()
                .flat_map(|p| {
                    let name = p.processor().to_string();
                    p.take_lines(end).into_iter().map(move |line| (name.clone(), line))
                })
                .collect()
        }

        /// Frames sent since the last call, as JSON lines.
        pub(crate) fn take_link_log(&mut self) -> Vec<String> {
            self.link.as_mut().map_or_else(Vec::new, Link::take_log)
        }

        /// The link's counters so far.
        pub(crate) fn link_stats(&self) -> Vec<(String, u64)> {
            self.link.as_ref().map_or_else(Vec::new, |l| l.stats().collect())
        }

        /// The sensor view of the board at this instant; empty without the
        /// extension.
        pub(crate) fn board_signals(&self) -> Vec<crate::sil::names::Published> {
            self.board.as_ref().map_or_else(Vec::new, |b| b.signals(self.ms * TICK))
        }

        /// Control ticks completed: the virtual time in milliseconds.
        pub(crate) fn ms(&self) -> u64 {
            self.ms
        }

        pub(crate) fn profile(&self) -> Profile {
            self.profile
        }

        /// Current measurements, the inputs of the next tick.
        pub(crate) fn sensors(&self) -> &Sensors {
            &self.sensors
        }

        pub(crate) fn pose(&self) -> [f64; 3] {
            self.pose
        }

        /// Height of the axle point, roll and pitch at the end of the last tick.
        pub(crate) fn z_roll_pitch(&self) -> [f64; 3] {
            self.z_roll_pitch
        }

        /// Hold panel key `index` (0..3 = A, B, C; 3 = LDS bumper) from the
        /// start of the next tick for `duration_ms`, replacing any hold.
        pub(crate) fn press(&mut self, index: usize, duration_ms: u64) -> Result<(), String> {
            let tick = self.ms * TICK;
            let release = duration_ms.checked_mul(TICK).and_then(|n| tick.checked_add(n))
                .ok_or("key duration overflow")?;
            *self.releases.get_mut(index).ok_or("no such key")? = release;
            Ok(())
        }

        /// Board tick at which held key `index` is released.
        pub(crate) fn release_tick(&self, index: usize) -> u64 {
            self.releases[index]
        }

        /// Velocity request passed to navigation from the next tick on.
        pub(crate) fn drive(&mut self, linear: f64, angular: f64) {
            self.request.linear = linear;
            self.request.angular = angular;
            self.request.flags = 2;
        }

        /// One control tick. The libraries decide from the inputs at its
        /// start (the IMU sample included, taken after any step at that
        /// instant); their duty drives every physics span that begins
        /// after the start and up to the end of the tick. A boundary inside
        /// the tick (2.5 and 7.5 ms on the 5 ms cycle) gets its own `Tick`
        /// at that instant; the `Tick` at the end of the tick steps when a
        /// boundary falls there, and reads the inputs of the next tick.
        pub(crate) fn tick(&mut self) -> Result<TickReport<'_>, String> {
            let ms = self.ms;
            let tick = ms * TICK;
            let end = tick + TICK;
            let sensors = &mut self.sensors;
            sensors.tick = tick;
            sensors.keys = (0..3).fold(0, |mask, i| mask | (((self.releases[i] > tick) as u32) << i));
            sensors.lds_bumper = (self.releases[3] > tick) as u32;
            if let Some(record) = &mut self.recorder {
                record.digital(tick, sensors.keys | (sensors.bumper << 3)
                    | (sensors.lds_bumper << 9) | (sensors.cliff << 12));
            }
            let began = Instant::now();
            let view = self.board.as_mut().map(|board| {
                board.sample(tick, sensors.cliff as u8, self.wall, self.drops, sensors.lds_bumper != 0)
            });
            if let Some(tape) = &mut self.tape {
                tape.begin(ms)?;
            }
            self.beams.clear();
            if matches!(self.controllers, Controllers::Firmware(_)) {
                beams(&self.rays, self.scanner, self.spindle.rpm, &mut self.beams)?;
            }
            let mut wires = Wires {
                link: self.link.as_mut(), tape: self.tape.as_mut(), tick, strict: self.strict, halted: self.halted,
                robot: &self.robot,
                rays: &self.beams,
                edges: self.board.as_ref().map_or(&[], |b| &b.taken),
            };
            let Decided { navigation: nav, motors: output, board: outputs, scanner } =
                self.controllers.cycle(&mut wires, sensors, view.as_ref(), &self.request)?;
            let decided = Instant::now();
            if let Some(board) = &mut self.board {
                board.drive(tick, &outputs.unwrap_or_default());
                if let Some(duty) = scanner {
                    let was = (self.spindle.driven, self.spindle.rpm);
                    self.spindle.advance(tick / 3, (duty > 0.0).then_some(duty));
                    if (self.spindle.driven, self.spindle.rpm) != was || ms == 0 {
                        let table = lidar::Table { driven: self.spindle.driven, rpm: self.spindle.rpm };
                        self.physics.send(Request::SetTable { at: tick, table });
                    }
                }
            }
            self.seen = *sensors;
            let duty = if output.flags & 1 != 0 { output.duty } else { [0.0; 2] };
            self.rays.clear();
            let boundary = (tick + 1).next_multiple_of(SPAN);
            if boundary < end {
                let inside = self.stepped(boundary, duty, false);
                self.rays.extend_from_slice(&inside.rays);
            }
            let last = self.stepped(end, duty, true);
            self.absorb(&last);
            self.rays.extend_from_slice(&last.rays);
            if let Some(board) = &mut self.board {
                board.advance(end);
            }
            let moved = Instant::now();
            deliver(&self.rays, &mut self.sensors, self.scanner)?;
            let observed = Instant::now();
            let profile = &mut self.profile;
            profile.ticks += 1;
            profile.physics += moved - decided;
            profile.libraries += decided - began;
            profile.lidar += observed - moved;
            profile.rays += u64::from(self.sensors.ray_count);
            self.ms = ms + 1;
            Ok(TickReport {
                ms,
                seen: &self.seen,
                sensors: &self.sensors,
                navigation: nav,
                duty,
                pose: self.pose,
                z_roll_pitch: self.z_roll_pitch,
                rays: &self.rays,
            })
        }
    }

    /// The libraries' view of the rays: local bearing and range only.
    fn deliver(rays: &[lidar::Ray], sensors: &mut Sensors, scanner: lidar::Sensor) -> Result<(), String> {
        sensors.ray_count = 0;
        sensors.rays = [Ray::default(); 8];
        for ray in rays {
            if sensors.ray_count as usize == sensors.rays.len() {
                return Err("invalid lidar ray batch".into());
            }
            let metres = ray.distance;
            if ray.bin >= scanner.bins || ray.bin > u32::MAX as u64 || !(0.0..=scanner.range).contains(&metres) {
                return Err("invalid lidar measurement".into());
            }
            sensors.rays[sensors.ray_count as usize] = Ray {
                tick: ray.tick, bin: ray.bin as u32, reserved: 0, metres,
                // v1 reports nominal bearing. Preserve the S50 convention (no sector correction).
                angle: -98.4_f64.to_radians() - std::f64::consts::TAU * ray.bin as f64 / scanner.bins as f64,
            };
            sensors.ray_count += 1;
        }
        Ok(())
    }

    /// The rays as firmware is given them: from the lens, with the beam's real
    /// direction in the body frame at the turret's speed.
    fn beams(
        rays: &[lidar::Ray],
        scanner: lidar::Sensor,
        rpm: f64,
        out: &mut Vec<sweepersim_firmware::c::Ray>,
    ) -> Result<(), String> {
        let spin = rpm.max(0.0) * std::f64::consts::TAU / 60.0;
        for ray in rays {
            if ray.bin >= scanner.bins || !(0.0..=scanner.range).contains(&ray.distance) {
                return Err("invalid lidar measurement".into());
            }
            out.push(sweepersim_firmware::c::Ray {
                time_ns: crate::sil::link::ns(ray.tick),
                bin: ray.bin as u32,
                scanner: 0,
                metres: ray.distance,
                angle: scanner.beam_angle(ray.bin, spin),
            });
        }
        Ok(())
    }

    /// World-space ray row of the observer text, as the scanner formats it.
    pub(crate) fn ray_row(ray: &lidar::Ray, out: &mut String) {
        let [ox, oy] = ray.origin;
        let [x, y] = ray.end;
        let _ = write!(out, "[{},{},{ox:.8},{oy:.8},{x:.8},{y:.8},{}]", ray.tick, ray.bin, ray.distance);
    }

    /// The observer lines of the text protocol: the latest world-space ray of
    /// every bin each 40 ms, and the pose with the ray count each 200 ms.
    #[derive(Default)]
    pub(crate) struct LegacyText {
        observer_rays: std::collections::BTreeMap<u64, String>,
        rays: u64,
    }

    impl LegacyText {
        pub(crate) fn after_tick(&mut self, report: &TickReport, out: &mut dyn Write) -> Result<(), String> {
            for ray in report.rays {
                let mut row = String::with_capacity(96);
                ray_row(ray, &mut row);
                // Keep world-space rows only on the observer side. Plugins receive
                // just the local angle and range above, including zero for misses.
                self.observer_rays.insert(ray.bin, row);
            }
            self.rays += report.rays.len() as u64;
            let elapsed = report.ms + 1;
            if elapsed % SCAN_MS == 0 {
                // Emit the latest world-space measurement for every bin
                // observed in this interval, including misses.
                let recent: Vec<&str> = self.observer_rays.values().map(String::as_str).collect();
                writeln!(out, "SCAN_RAYS [{}]", recent.join(","))
                    .map_err(|e| e.to_string())?;
                out.flush().map_err(|e| e.to_string())?;
                self.observer_rays.clear();
            }
            if elapsed % POSE_MS == 0 {
                let [x, y, yaw] = report.pose;
                writeln!(out, "POSE x={x:.4} y={y:.4} yaw={yaw:.4} rays={}", self.rays)
                    .map_err(|e| e.to_string())?;
                out.flush().map_err(|e| e.to_string())?;
                self.rays = 0;
            }
            Ok(())
        }
    }

    pub fn run(robot: Arc<crate::robot::Robot>) -> Result<(), String> {
        let mut args = std::env::args().skip(1);
        let (mut mcu_path, mut nav_path) = (None, None);
        let mut seconds = 900.0;
        let mut control = false;
        while let Some(arg) = args.next() {
            match arg.as_str() {
                "--sil" => {},
                "--robot" => { args.next().ok_or("--robot ID|FILE")?; },
                "--mcu-library" => mcu_path = Some(PathBuf::from(args.next().ok_or("--mcu-library FILE")?)),
                "--navigation-library" => nav_path = Some(PathBuf::from(args.next().ok_or("--navigation-library FILE")?)),
                "--control-stdin" => control = true,
                "--seconds" => seconds = finite(args.next().as_deref())?,
                _ => return Err(format!("unknown SIL option {arg}")),
            }
        }
        if !(0.0..=86400.0).contains(&seconds) { return Err("--seconds must be in 0..86400".into()); }
        let nav_path = nav_path.ok_or("--navigation-library FILE required")?;
        let graph = Graph::new(robot, mcu_path, nav_path)?;
        let mut input = BufReader::new(io::stdin());
        let mut line = String::new();
        input.read_line(&mut line).map_err(|e| e.to_string())?;

        let (tx, rx) = mpsc::channel();
        std::thread::Builder::new().name("sweepersim-sil-input".into()).spawn(move || {
            for line in input.lines() {
                if tx.send(Some(line.map_err(|e| e.to_string()))).is_err() { return; }
            }
            let _ = tx.send(None);
        }).map_err(|e| e.to_string())?;
        let mut next_command = |paused: bool| {
            let message = if paused {
                match rx.recv() {
                    Ok(message) => message,
                    Err(_) => return Ok(Some("quit".into())),
                }
            } else {
                match rx.try_recv() {
                    Ok(message) => message,
                    Err(_) => return Ok(None),
                }
            };
            match message {
                None if control || paused => Ok(Some("quit".into())),
                None => Ok(None),
                Some(line) => line.map(Some),
            }
        };
        worker(
            &graph, &line, Some(seconds), None,
            &mut io::stdout().lock(), &mut next_command,
        )
    }

    pub(super) fn worker(
        graph: &Graph,
        scene: &str,
        seconds: Option<f64>,
        recorder: Option<crate::observe::telemetry::Recorder>,
        out: &mut dyn Write,
        control: &mut dyn FnMut(bool) -> Result<Option<String>, String>,
    ) -> Result<(), String> {
        if let Some(seconds) = seconds {
            if !(0.0..=86400.0).contains(&seconds) {
                return Err("--seconds must be in 0..86400".into());
            }
        }
        let scene = SceneSpec::parse(scene)?;
        let mut engine = Engine::open_recorded(graph, &scene, recorder)?;
        let mut text = LegacyText::default();
        let mut wall = Instant::now();
        let mut origin = 0;
        let mut speed = 1.0;
        let mut paused = false;
        let mut trace = false;
        let mut last_inputs = (0, 0);
        let end = seconds.map(|seconds| (seconds * 1000.0).floor() as u64);
        for ms in 0u64.. {
            if end == Some(ms) { break; }
            loop {
                let line = match control(paused)? {
                    Some(line) => line,
                    None if paused => continue,
                    None => break,
                };
                let mut w = line.split_ascii_whitespace();
                match w.next() {
                    Some("quit") => return Ok(()),
                    Some("pause") => {
                        paused = true;
                        if trace { writeln!(out, "CONTROL_PAUSE on").map_err(|e| e.to_string())?; }
                    }
                    Some("resume") => {
                        if paused {
                            paused = false;
                            origin = ms;
                            wall = Instant::now();
                            if trace { writeln!(out, "CONTROL_PAUSE off").map_err(|e| e.to_string())?; }
                        }
                    }
                    Some("step") if paused && w.next().is_none() => break,
                    Some("speed") => {
                        speed = finite(w.next())?;
                        if !(0.1..=8.0).contains(&speed) { return Err("speed must be 0.1..8".into()); }
                        origin = ms;
                        wall = Instant::now();
                    }
                    Some("trace") => {
                        trace = match w.next() {
                            Some("on") => true,
                            Some("off") => false,
                            _ => return Err("trace on|off".into()),
                        };
                    }
                    Some("drive") => {
                        let linear = finite(w.next())?;
                        let angular = finite(w.next())?;
                        engine.drive(linear, angular);
                    }
                    Some(cmd @ ("key" | "button" | "lds-bumper")) => {
                        let index = match cmd {
                            "button" => 0,
                            "lds-bumper" => 3,
                            _ => match w.next() {
                                Some("A" | "a") => 0,
                                Some("B" | "b") => 1,
                                Some("C" | "c") => 2,
                                _ => return Err("key A|B|C MS".into()),
                            },
                        };
                        let duration: u64 = match w.next() {
                            Some(ms) => number(Some(ms))?,
                            None if cmd == "key" => 250,
                            None => return Err("button MS".into()),
                        };
                        engine.press(index, duration)?;
                        writeln!(out, "ACK {} {}ms", cmd, duration).map_err(|e| e.to_string())?;
                        out.flush().map_err(|e| e.to_string())?;
                    }
                    _ => return Err("expected key, button, lds-bumper, drive, pause, resume, step, speed, trace or quit".into()),
                }
                if w.next().is_some() { return Err("extra control arguments".into()); }
            }
            let report = engine.tick()?;
            text.after_tick(&report, out)?;
            // Observe the actual input mask read by both plugins. No synthetic
            // UART, GPIO or SPI transfers exist in this mode.
            let inputs = (report.seen.keys, report.seen.bumper);
            if trace {
                for (id, value, old) in [(8, inputs.0, last_inputs.0), (9, inputs.1, last_inputs.1)] {
                    if value != old {
                        writeln!(out, "MCU_EVENTS [[{},{id},{value},0]]", report.seen.tick)
                            .map_err(|e| e.to_string())?;
                    }
                }
            }
            last_inputs = inputs;
            if paused {
                if trace { writeln!(out, "CONTROL_STEP tick={}", (ms + 1) * TICK).map_err(|e| e.to_string())?; }
                continue;
            }
            let target = Duration::from_secs_f64((ms + 1 - origin) as f64 / (1000.0 * speed));
            if let Some(delay) = target.checked_sub(wall.elapsed()) { std::thread::sleep(delay); }
        }
        Ok(())
    }

    #[cfg(test)]
    mod tests;
}
