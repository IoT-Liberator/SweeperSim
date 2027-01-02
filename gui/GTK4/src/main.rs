// SPDX-License-Identifier: Apache-2.0
//! Native GTK4 front end. Simulation, telemetry and session state live in Rust outside the toolkit.
mod appended;
mod awake;
mod compare_window;
mod dock;
mod dots;
mod draw;
mod floor;
mod inspector;
mod map_windows;
mod mcu_page;
mod menu;
mod model_page;
mod opened;
mod physics_page;
mod refresh;
mod renderer;
mod scenes;
mod self_test;
mod setup;
mod simulation_page;
mod standing;
mod widgets;
mod window;
use adw::prelude::*;
use draw::SceneView;
use gtk::{gio, glib};
use renderer::Camera;
use std::borrow::Cow;
use std::{cell::RefCell, path::PathBuf, rc::Rc, sync::Arc};
use sweepersim_gui_shared::channels;
use sweepersim_gui_shared::parts::PanelKey;
use sweepersim_gui_shared::preferences::{Preferences, Saver};
use sweepersim_gui_shared::scene::Display;
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::{
    physics, robot_model, Opened, OpenedFile, Session, SessionHost, Settings,
};

pub(crate) type Shared = Rc<RefCell<State>>;
pub(crate) struct State {
    pub(crate) run: Option<Session>,
    /// The settings, the session that is starting and what went wrong.
    pub(crate) host: SessionHost,
    pub(crate) view: SceneView,
    pub(crate) camera: Camera,
    pub(crate) version: u64,
    pub(crate) mesh: Display,
    pub(crate) preview: robot_model::Preview,
    pub(crate) step: u64,
    /// The tick the physics history is shown at; `u64::MAX` for the newest.
    pub(crate) physics_tick: u64,
    /// The ticks the physics graphs span.
    pub(crate) physics_span: u64,
    /// The tick the analyzer's cursor stands on; `u64::MAX` for the newest.
    pub(crate) analyzer_cursor: u64,
    /// The seconds the analyzer spans.
    pub(crate) analyzer_span: f64,
    pub(crate) mcu: bool,
    pub(crate) linux: bool,
    pub(crate) bus: usize,
    /// The analyzer's chosen channel; all of them without one.
    pub(crate) lane: Option<usize>,
    pub(crate) inspector: Option<(adw::Window, gtk::DropDown, gtk::Scale, gtk::Label)>,
    pub(crate) drawn: u32,
    /// The robot shown on the 3D Model page has a rating plate.
    pub(crate) plate: bool,
    pub(crate) frames: u64,
    pub(crate) mesh_frames: u64,
}
impl State {
    /// `test`: a self-test, which ends where its session does not start.
    pub(crate) fn new(opts: Settings, test: bool) -> Self {
        let host = SessionHost::new(opts.clone());
        let mut s = State {
            run: None,
            host: if test {
                host
            } else {
                host.with_built_in(Settings::default_scene())
            },
            view: SceneView::opening(),
            camera: Default::default(),
            version: 0,
            mesh: Display::default(),
            preview: Default::default(),
            step: sweepersim_gui_shared::choices::STEPS
                [sweepersim_gui_shared::choices::STEP_AT_START],
            physics_tick: u64::MAX,
            physics_span: physics::span_ticks(physics::default_span()),
            analyzer_cursor: u64::MAX,
            analyzer_span: sweepersim_gui_shared::choices::span(
                sweepersim_gui_shared::choices::SPAN_AT_START,
            ),
            mcu: true,
            linux: true,
            bus: channels::default_row(),
            lane: None,
            inspector: None,
            drawn: 0,
            plate: false,
            frames: 0,
            mesh_frames: 0,
        };
        // A self-test reads and keeps nothing of the person's.
        if !test {
            s.host.keep_chip_ids_in(config_folder());
        }
        s.restart(opts);
        s
    }
    /// Start the session that waits, if nothing goes on any more.
    fn start_pending(&mut self) {
        if self.host.start_pending(self.run.as_ref()) {
            // Also an ended run's fault goes with it.
            if let Some(e) = &mut self.run {
                e.stop();
            }
        }
    }
    /// Show the session that was starting. Where there is none, the host says
    /// why and the run before stays in view.
    fn opened(&mut self, opened: Result<Opened, String>) {
        self.version += 1;
        let Ok(opened) = opened else { return };
        self.mesh = Display::default();
        self.physics_tick = u64::MAX;
        self.analyzer_cursor = u64::MAX;
        self.camera = Camera::default();
        self.preview.reset();
        self.drawn = 0;
        self.view.pan = (0., 0.);
        self.view.zoom = 1.;
        self.view.angle = 0.;
        match opened.mesh {
            Ok(mesh) => self.mesh = mesh,
            Err(why) => self.host.problem = format!("{} {why}", s::error_mesh_unavailable()),
        }
        self.run = Some(opened.session);
    }
    /// What went wrong, if anything did.
    pub(crate) fn warning(&self) -> Cow<'_, str> {
        self.host.warning(self.run.as_ref(), self.camera)
    }
    /// A run goes on or a session is starting.
    pub(crate) fn busy(&self) -> bool {
        self.host.busy(self.run.as_ref())
    }
    pub(crate) fn restart(&mut self, opts: Settings) {
        self.host.restart(opts, self.run.as_mut());
        self.start_pending();
    }
    pub(crate) fn open_scene(&mut self, scene: PathBuf) {
        self.host.open_scene(scene, self.run.as_mut());
        self.start_pending();
    }
    pub(crate) fn again(&mut self) {
        self.host.again(self.run.as_mut());
        self.start_pending();
    }
    pub(crate) fn play(&mut self) {
        self.host.play(self.run.as_mut());
        self.start_pending();
    }
    pub(crate) fn stop(&mut self) {
        self.host.stop(self.run.as_mut());
    }
    pub(crate) fn close(&mut self) {
        self.host.close(self.run.as_mut());
    }
    pub(crate) fn advance(&mut self) {
        if let Some(e) = &mut self.run {
            e.advance(self.step);
        }
    }
    pub(crate) fn key(&mut self, k: PanelKey) {
        if let Some(e) = &mut self.run {
            e.key(k);
        }
    }
    pub(crate) fn poll(&mut self, dt: f64) {
        if let Some(e) = &mut self.run {
            e.poll();
            e.refresh_view(self.view, u64::MAX);
            if self.inspector.is_some() && e.config.power {
                e.electrical();
            }
            self.preview.advance(self.camera, e, dt);
        }
        if let Some(opened) = self.host.take_opened() {
            self.opened(opened);
        }
        self.start_pending();
    }
}
/// The app's own folder for what it keeps.
pub(crate) fn config_folder() -> PathBuf {
    PathBuf::from(glib::user_config_dir()).join("sweepersim")
}
fn preferences_file() -> PathBuf {
    Preferences::file_in(&config_folder())
}
pub(crate) fn board_file() -> PathBuf {
    Settings::board_file(&config_folder())
}
/// The command line: the settings, the self-test asked for and whether the
/// scene was named, which the last one must not replace then.
struct Asked {
    cfg: Settings,
    check: Option<String>,
    scene_named: bool,
    /// A robot's description named without an option.
    robot: Option<OpenedFile>,
}

fn parse() -> Result<Asked, String> {
    let mut args = std::env::args().skip(1);
    let mut cfg = Settings::default_scene();
    let mut check = None;
    let mut scene_named = false;
    let mut robot = None;
    while let Some(key) = args.next() {
        let mut value = || {
            args.next()
                .ok_or_else(|| format!("Missing value for {key}"))
        };
        match key.as_str() {
            "--last-board" => {
                cfg = Settings::load(&board_file())?;
                scene_named = true;
            }
            "--robot" => cfg.robot = value()?,
            "--scene" => {
                cfg.scene = value()?.into();
                scene_named = true;
            }
            "--library" => cfg.whole = value()?.into(),
            "--mcu" => cfg.mcu = value()?.into(),
            "--nav" => cfg.nav = value()?.into(),
            "--boot" | "--linux-root" => cfg.boot = value()?.into(),
            "--flash" | "--firmware" => cfg.flash = value()?.into(),
            "--linux-flash" => cfg.linux_image = value()?.into(),
            "--kernel" => cfg.kernel = value()?.into(),
            "--map-saving" => cfg.map_saving = true,
            "--power" => cfg.power = true,
            "--record" => cfg.record = value()?.into(),
            "--start-at" => {
                let v: f64 = value()?.parse().map_err(|_| "Expected time in seconds")?;
                if !(0.0..=86400.).contains(&v) {
                    return Err("Invalid time".into());
                }
                cfg.start_at = Some(v);
            }
            "--self-test" => check = Some(value()?),
            _ if !key.starts_with('-') => match OpenedFile::of(key.as_ref()) {
                Some(OpenedFile::Scene(path)) => {
                    cfg.scene = path;
                    scene_named = true;
                }
                Some(file) => robot = Some(file),
                None => return Err(format!("Unknown option {key}")),
            },
            _ => return Err(format!("Unknown option {key}")),
        }
    }
    if let Some(mode) = check.as_deref() {
        match mode {
            "native" | "bench" | "echo" => {
                cfg = self_test::fixture(mode)?;
            }
            "board" if cfg.board() => (),
            _ => {
                return Err(
                    "Use native, bench, echo or board with a valid board configuration.".into(),
                )
            }
        }
    }
    Ok(Asked {
        cfg,
        check,
        scene_named,
        robot,
    })
}
/// Translations lie in `share/locale` of the prefix the program is installed in.
#[cfg(target_os = "linux")]
fn translations() {
    let program = std::env::current_exe().ok();
    let prefix = program.as_deref().and_then(|p| p.ancestors().nth(3));
    let directory = prefix.map(|p| p.join("share/locale").into_os_string().into_encoded_bytes());
    if let Some(Ok(directory)) = directory.map(std::ffi::CString::new) {
        sweepersim_gui_shared::strings::init(&directory);
    }
}

fn main() -> glib::ExitCode {
    #[cfg(target_os = "linux")]
    translations();
    let asked = parse().unwrap_or_else(|e| {
        eprintln!("{e}");
        std::process::exit(2)
    });
    // GTK draws with Vulkan where it can. With Mesa's drivers for older NVIDIA cards
    // the tiles of a picture that OpenGL drew, as our 3D views are, then come out of
    // place; drawn with OpenGL throughout they do not.
    if std::env::var_os("GSK_RENDERER").is_none() {
        std::env::set_var("GSK_RENDERER", "gl");
    }
    let app = adw::Application::builder()
        .application_id("org.iot_liberator.SweeperSim")
        .flags(gio::ApplicationFlags::NON_UNIQUE)
        .build();
    // A self-test leaves what the person chose as it is.
    let saver = asked
        .check
        .is_none()
        .then(|| Arc::new(Saver::new(preferences_file())));
    let writer = saver.clone();
    app.connect_activate(move |app| {
        let held = app.hold();
        let (app, saver) = (app.clone(), writer.clone());
        let mut cfg = asked.cfg.clone();
        let (check, scene_named) = (asked.check.clone(), asked.scene_named);
        let robot = asked.robot.clone();
        widgets::off_thread(
            move || {
                let kept = match &check {
                    Some(_) => Preferences::default(),
                    None => Preferences::load(&preferences_file()),
                };
                if let Some(scene) = kept.start_scene().filter(|_| !scene_named) {
                    cfg.scene = scene;
                }
                // What was last applied runs; a self-test has nothing of it.
                (kept.chosen.start(cfg), check, kept)
            },
            move |(cfg, check, kept)| {
                window::build(&app, cfg, check, kept, saver, robot);
                drop(held);
            },
        );
    });
    let code = app.run_with_args(&["sweepersim-gtk"]);
    if let Some(saver) = saver {
        saver.finish();
    }
    sweepersim_gui_shared::leave_if_library_stuck(0);
    code
}
