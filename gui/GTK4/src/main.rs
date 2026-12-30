// SPDX-License-Identifier: Apache-2.0
//! Native GTK4 front end. Simulation, telemetry and session state live in Rust outside the toolkit.
mod appended;
mod compare_window;
mod controls;
mod dock;
mod dots;
mod draw;
mod floor;
mod inspector;
mod map_windows;
mod mcu_page;
mod menu;
mod model_page;
mod physics_page;
mod refresh;
mod renderer;
mod scenes;
mod self_test;
mod simulation_page;
mod standing;
mod widgets;
mod window;
use adw::prelude::*;
use draw::SceneView;
use gtk::{gio, glib};
use renderer::Camera;
use std::borrow::Cow;
use std::{cell::RefCell, path::PathBuf, rc::Rc};
use sweepersim_gui_shared::channels;
use sweepersim_gui_shared::parts::PanelKey;
use sweepersim_gui_shared::scene::Display;
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::{
    lacks_scene, physics, play, robot_model, Opened, Opening, Play, Session, Settings,
};

pub(crate) type Shared = Rc<RefCell<State>>;
pub(crate) struct State {
    pub(crate) run: Option<Session>,
    pub(crate) settings: Settings,
    pub(crate) view: SceneView,
    pub(crate) camera: Camera,
    pub(crate) pending: Option<Settings>,
    /// The session that is starting.
    pub(crate) opening: Option<Opening>,
    pub(crate) closing: bool,
    pub(crate) problem: String,
    /// The last start failed for want of a scene.
    pub(crate) lacks_scene: bool,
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
    pub(crate) fn new(opts: Settings) -> Self {
        let mut s = State {
            run: None,
            settings: opts.clone(),
            view: SceneView::opening(),
            camera: Default::default(),
            pending: None,
            opening: None,
            closing: false,
            problem: String::new(),
            lacks_scene: false,
            version: 0,
            mesh: Display::default(),
            preview: Default::default(),
            step: sweepersim_gui_shared::choices::STEPS[3],
            physics_tick: u64::MAX,
            physics_span: physics::span_ticks(physics::default_span()),
            analyzer_cursor: u64::MAX,
            analyzer_span: 0.02,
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
        s.start(opts);
        s
    }
    pub(crate) fn start(&mut self, opts: Settings) {
        self.settings = opts.repeat();
        self.problem.clear();
        self.lacks_scene = false;
        if let Some(e) = &mut self.run {
            // Also an ended run's fault goes with it.
            e.stop();
        }
        self.opening = Some(Opening::new(opts));
    }
    /// Show the session that was starting, or why there is none.
    fn opened(&mut self, cfg: Settings, opened: Result<Opened, String>) {
        self.opening = None;
        self.settings = cfg.repeat();
        self.mesh = Display::default();
        self.version += 1;
        self.physics_tick = u64::MAX;
        self.analyzer_cursor = u64::MAX;
        self.camera = Camera::default();
        self.preview.reset();
        self.drawn = 0;
        self.view.pan = (0., 0.);
        self.view.zoom = 1.;
        self.view.angle = 0.;
        match opened {
            Ok(opened) => {
                match opened.mesh {
                    Ok(mesh) => self.mesh = mesh,
                    Err(why) => self.problem = format!("{} {why}", s::error_mesh_unavailable()),
                }
                self.run = Some(opened.session);
            }
            Err(message) => {
                self.lacks_scene = lacks_scene(&message, &cfg);
                self.problem = message;
                self.run = None;
            }
        }
    }
    /// What went wrong, if anything did.
    pub(crate) fn warning(&self) -> Cow<'_, str> {
        let said = match &self.run {
            Some(run) if self.problem.is_empty() => &run.error,
            _ => &self.problem,
        };
        if !said.is_empty() {
            return said.into();
        }
        // A robot drawn without its mesh files.
        let run = self.run.as_ref();
        run.and_then(|run| robot_model::fault(run.config.robot_value()))
            .or_else(|| robot_model::fault(robot_model::drawn(self.camera, run)))
            .unwrap_or_default()
            .into()
    }
    /// A run goes on or a session is starting.
    pub(crate) fn busy(&self) -> bool {
        self.opening.is_some() || self.run.as_ref().is_some_and(|e| e.running())
    }
    pub(crate) fn restart(&mut self, opts: Settings) {
        if self.busy() {
            self.stop();
            self.pending = Some(opts);
        } else {
            self.start(opts)
        }
    }
    /// Start over, with the settings that wait for the run to end if any do.
    pub(crate) fn again(&mut self) {
        let next = self.pending.take();
        self.restart(next.unwrap_or_else(|| self.settings.clone()));
    }
    pub(crate) fn play(&mut self) {
        let next = self.pending.is_some() || self.closing;
        match play(self.opening.as_ref(), self.run.as_ref(), next) {
            Play::Toggle => {
                if let Some(e) = &mut self.run {
                    e.toggle()
                }
            }
            Play::Next => self.again(),
            Play::Nothing => {}
        }
    }
    pub(crate) fn stop(&mut self) {
        self.pending = None;
        if let Some(opening) = &mut self.opening {
            opening.stop();
        }
        if let Some(e) = &mut self.run {
            e.stop();
        }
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
            e.refresh_view(self.view, self.physics_tick);
            if self.inspector.is_some() && e.config.power {
                let _ = e.electrical();
            }
            self.preview.advance(self.camera, e, dt);
        }
        if let Some((cfg, opened)) = self.opening.as_ref().and_then(Opening::take) {
            self.opened(cfg, opened);
        }
        if !self.busy() {
            if let Some(opts) = self.pending.take() {
                self.start(opts);
            }
        }
    }
}
/// The app's own folder for what it keeps.
pub(crate) fn config_folder() -> PathBuf {
    PathBuf::from(glib::user_config_dir()).join("sweepersim")
}
pub(crate) fn board_file() -> PathBuf {
    Settings::board_file(&config_folder())
}
fn parse() -> Result<(Settings, Option<String>), String> {
    let mut args = std::env::args().skip(1);
    let mut cfg = Settings::default_scene();
    let mut check = None;
    while let Some(key) = args.next() {
        let mut value = || {
            args.next()
                .ok_or_else(|| format!("Missing value for {key}"))
        };
        match key.as_str() {
            "--last-board" => cfg = Settings::load(&board_file())?,
            "--robot" => cfg.robot = value()?,
            "--scene" => cfg.scene = value()?.into(),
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
    Ok((cfg, check))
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
    let (cfg, check) = parse().unwrap_or_else(|e| {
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
    app.connect_activate(move |app| window::build(app, cfg.clone(), check.clone()));
    let code = app.run_with_args(&["sweepersim-gtk"]);
    sweepersim_gui_shared::leave_if_library_stuck(0);
    code
}
