// SPDX-License-Identifier: Apache-2.0
#![cfg_attr(target_os = "windows", windows_subsystem = "windows")]
//! Native WinUI 3 host. All session and device state belongs to sweepersim-gui-shared.
mod dock;
mod gpu;
mod input;
mod map_windows;
mod mcu_page;
mod model_page;
mod panels;
mod physics_page;
mod remembered;
mod scene_canvas;
mod self_test;
mod setup;
mod simulation_page;
mod stage;
mod tool_windows;
mod window;
use crate::panels::{MODEL, PHYSICS};
use crate::tool_windows::Tool;
use crate::window::{build, density, filled, set_icon};
use naui_core::{Color, Painter, Point, Rect};
use naui_windows::{Canvas, Ui, Window};
use naui_winui3::Microsoft::UI::{
    Dispatching::DispatcherQueueTimer,
    Xaml::{
        Controls::{Button, ComboBox, Grid, NumberBox, Slider, TextBlock, TextBox},
        Markup::XamlReader,
        RoutedEventHandler,
    },
};
use std::{cell::RefCell, time::Instant};
use sweepersim_gui_shared::parts::PanelKey;
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::{
    background::Pending, choices, lacks_scene, parts::Removable, play, refresh::Stands, Opened,
    Opening, Play, Session, Settings,
};
use windows_core::{IInspectable, Interface, Result, HSTRING};

/// Work done off the window's thread; true once its value has been taken.
pub(crate) type Job = Box<dyn FnMut(&mut Screen) -> Result<bool>>;

/// The toolbar's elements that the panels set. The bar takes its commands out
/// of the tree while it moves them to its "…" menu or back, and only what is
/// in the tree is found by its name: these are kept from the start.
const TOOLBAR: [&str; 8] = [
    "Scenes",
    "Viewer",
    "Play",
    "PlayIcon",
    "Step",
    "PartBin",
    "PartCloth",
    "PartTank",
];
thread_local! {static KEPT: RefCell<Vec<IInspectable>> = const{RefCell::new(Vec::new())};}
pub(crate) fn keep_toolbar(root: &Grid) -> Result<()> {
    let find = |name: &&str| root.FindName(&HSTRING::from(*name));
    KEPT.set(TOOLBAR.iter().map(find).collect::<Result<_>>()?);
    Ok(())
}
pub(crate) fn get<T: Interface>(root: &Grid, name: &str) -> Result<T> {
    if let Some(at) = TOOLBAR.iter().position(|&kept| kept == name) {
        return KEPT.with(|kept| kept.borrow()[at].cast());
    }
    root.FindName(&HSTRING::from(name))?.cast()
}
pub(crate) struct Screen {
    pub(crate) ui: Ui,
    pub(crate) inspector: Option<tool_windows::ToolWindow>,
    pub(crate) analyzer: Option<tool_windows::ToolWindow>,
    pub(crate) win: Window,
    pub(crate) root: Grid,
    pub(crate) canvas: Canvas,
    pub(crate) sim: Session,
    /// The settings last started with, also when they were refused.
    pub(crate) settings: Settings,
    pub(crate) view: usize,
    pub(crate) timer: DispatcherQueueTimer,
    pub(crate) test: Option<u32>,
    pub(crate) begin: Instant,
    pub(crate) closing: bool,
    pub(crate) pending: Option<Settings>,
    /// The session that is starting.
    pub(crate) opening: Option<Opening>,
    pub(crate) jobs: Vec<Job>,
    pub(crate) signals: Canvas,
    pub(crate) detail: Canvas,
    /// The tiles' tooltips as they were last set.
    pub(crate) told: RefCell<[String; 6]>,
    /// The layer switches' tooltips as they were last set.
    pub(crate) layer_help: RefCell<std::collections::HashMap<&'static str, String>>,
    /// The time the dock's analyzer shows: its end and its length, seconds.
    pub(crate) analyzer_range: (f64, f64),
    pub(crate) bus: usize,
    /// Where the dock's analyzer stands.
    pub(crate) analyzer_cursor: dock::AnalyzerCursor,
    pub(crate) lanes: Vec<sweepersim_gui_shared::timeline::Lane>,
    /// The settings page's choices and the picker lines last drawn.
    pub(crate) setup: RefCell<Option<sweepersim_gui_shared::setup::Setup>>,
    pub(crate) setup_options: RefCell<[(String, Vec<String>); 3]>,
    /// The house last seen on the settings page.
    pub(crate) setup_house: std::cell::Cell<usize>,
    /// The tick the physics history is shown at; `u64::MAX` for the newest.
    pub(crate) physics_tick: u64,
    pub(crate) scene_view: sweepersim_gui_shared::scene_view::SceneView,
    pub(crate) scene_canvas: scene_canvas::SceneCanvas,
    pub(crate) refresh: Instant,
    /// How the run stood when the panels last showed it.
    pub(crate) shown_run: Stands,
    pub(crate) frames: usize,
    pub(crate) stage: stage::Stage,
    pub(crate) drag: Option<Point>,
    pub(crate) shown: u64,
    /// The script of the bench, echo and board tests; none runs the native one.
    pub(crate) script: Option<sweepersim_gui_shared::self_test::Script>,
    pub(crate) preview: sweepersim_gui_shared::robot_model::Preview,
    pub(crate) last: Instant,
    pub(crate) problem: String,
    /// Why the last start failed, and whether for want of a scene.
    pub(crate) failed: Option<(bool, String)>,
    /// The appearance and the scenes opened, and whether they have been read.
    pub(crate) kept: sweepersim_gui_shared::preferences::Preferences,
    pub(crate) loaded_preferences: bool,
    pub(crate) followed: [dock::Followed; 2],
    pub(crate) compare: [Canvas; 3],
    pub(crate) compare_legend: Canvas,
    /// The window of the robot's map and that of the LiDAR scope.
    pub(crate) map_windows: [Option<map_windows::MapWindow>; 2],
}
thread_local! {static SCREEN: RefCell<Option<Screen>>=const{RefCell::new(None)};}
pub(crate) fn access(f: impl FnOnce(&mut Screen) -> Result<()>) -> Result<()> {
    SCREEN.with(|slot| {
        if let Ok(mut entry) = slot.try_borrow_mut() {
            if let Some(s) = entry.as_mut() {
                return f(s);
            }
        }
        Ok(())
    })
}
pub(crate) fn fail(e: impl std::fmt::Display) -> windows_core::Error {
    windows_core::Error::new(windows_core::HRESULT(0x80004005u32 as i32), e.to_string())
}
impl Screen {
    pub(crate) fn replace(&mut self, cfg: Settings) {
        self.stop();
        self.pending = Some(cfg);
    }
    /// Start over, with the settings that wait for the run to end if any do.
    fn again(&mut self) {
        let next = self.pending.take();
        self.replace(next.unwrap_or_else(|| self.settings.repeat()));
    }
    pub(crate) fn stop(&mut self) {
        self.pending = None;
        if let Some(opening) = &mut self.opening {
            opening.stop();
        }
        self.sim.stop();
    }
    /// A run goes on or a session is starting.
    pub(crate) fn busy(&self) -> bool {
        self.opening.is_some() || self.sim.running()
    }
    /// Do `work` off the window's thread, then `then` with its value on it.
    pub(crate) fn off_thread<T: Send + 'static>(
        &mut self,
        work: impl FnOnce() -> T + Send + 'static,
        then: impl FnOnce(&mut Screen, T) -> Result<()> + 'static,
    ) {
        let pending = Pending::run(work);
        let mut then = Some(then);
        self.jobs.push(Box::new(move |screen| {
            let Some(value) = pending.take() else {
                return Ok(false);
            };
            if let Some(then) = then.take() {
                then(screen, value)?;
            }
            Ok(true)
        }));
    }
    fn finish_jobs(&mut self) -> Result<()> {
        for mut job in std::mem::take(&mut self.jobs) {
            if job(self)? {
                self.show_changes()?;
            } else {
                self.jobs.push(job);
            }
        }
        Ok(())
    }
    pub(crate) fn click(&mut self, cmd: &str) -> Result<()> {
        match cmd {
            "Play" => {
                let next = self.pending.is_some() || self.closing;
                match play(self.opening.as_ref(), Some(&self.sim), next) {
                    Play::Toggle => self.sim.toggle(),
                    Play::Next => self.again(),
                    Play::Nothing => {}
                }
            }
            "Stop" => self.stop(),
            "Step" => self
                .sim
                .advance(sweepersim_gui_shared::choices::STEPS[self.pick("Duration")?]),
            "Drive" | "Brake" => {
                let v = get::<Slider>(&self.root, "Velocity")?;
                let w = get::<Slider>(&self.root, "Turn")?;
                self.show("Placement", false)?;
                if cmd == "Brake" {
                    v.SetValue2(0.)?;
                    w.SetValue2(0.)?;
                }
                self.sim.drive(v.Value()?, w.Value()?, cmd == "Brake");
            }
            "Pose" => {
                self.sim.pause_for_pose();
                let (w, h) = self.sim.scene.extent();
                let r = self.sim.live;
                for (id, max, value) in [
                    ("PosX", w, r.pose[0]),
                    ("PosY", h, r.pose[1]),
                    ("Heading", 360., r.pose[2].to_degrees()),
                ] {
                    let field = get::<NumberBox>(&self.root, id)?;
                    field.SetMaximum(max)?;
                    field.SetValue2(value)?;
                }
                self.show("Placement", true)?;
            }
            "Place" => {
                let read = |key| get::<NumberBox>(&self.root, key)?.Value();
                let (x, y, angle) = (read("PosX")?, read("PosY")?, read("Heading")?);
                if [x, y, angle].iter().all(|n| n.is_finite()) {
                    self.sim.pause_for_pose();
                    self.sim.place(x, y, angle.to_radians());
                    self.show("Placement", false)?;
                    self.problem.clear();
                } else {
                    self.problem = s::error_place_missing();
                }
            }
            "DismissPose" => {
                self.show("Placement", false)?;
                self.problem.clear();
            }
            "InspectWindow" | "FullCpu" | "ModelInspect" => {
                self.open_tool_window(Tool::Inspector)?;
                if let Some(panel) = &self.inspector {
                    panel.choose_inspector(choices::inspector_page(match cmd {
                        "FullCpu" => "processors",
                        "ModelInspect" => "chassis",
                        _ => "motors",
                    }) as usize)?;
                }
            }
            "OpenScene" => self.click("Sim")?,
            "OpenFile" => self.open_chooser()?,
            "Viewer" => self.open_viewer(),
            "StandingOpen" => self.open_chooser()?,
            "StandingRobot" => self.click("Settings")?,
            "AnalyzerWindow" => self.open_tool_window(Tool::Analyzer)?,
            "KeyStart" => self.sim.key(PanelKey::Start),
            "KeyDock" => self.sim.key(PanelKey::Dock),
            "KeySpot" => self.sim.key(PanelKey::Spot),
            "Restart" => self.again(),
            "PartBin" | "PartCloth" | "PartTank" => {
                let at = panels::PARTS.iter().position(|&item| item == cmd);
                let part = Removable::ALL[at.expect("an item of a part")];
                self.sim.fit(part, self.checked(cmd)?);
            }
            "Send" => {
                let input = get::<TextBox>(&self.root, "Input")?;
                if self.sim.takes_input() {
                    self.sim.uart(&input.Text()?.to_string());
                    input.SetText(&HSTRING::new())?;
                }
            }
            "Live" => self.analyzer_cursor.live(&self.root)?,
            "Previous" | "Next" => {
                let span = sweepersim_gui_shared::choices::span(self.pick("Span")?);
                self.analyzer_cursor
                    .step(&self.root, &self.sim, span, cmd == "Next")?;
            }
            "LinuxFollow" => self.followed[0] = dock::Followed::START,
            "StmFollow" => self.followed[1] = dock::Followed::START,
            "LogFile" => self.show_log_file(),
            "PlotLive" => get::<Slider>(&self.root, "Seek")?.SetValue2(1000.)?,
            "UntilReply" | "UntilImu" => self.sim.until_next(cmd == "UntilReply"),
            "Minus" => self.scene_view.zoom = choices::zoom(self.scene_view.zoom * 0.8),
            "Plus" => self.scene_view.zoom = choices::zoom(self.scene_view.zoom * 1.25),
            "TurnLeft" | "TurnRight" => {
                let quarter = std::f64::consts::FRAC_PI_2;
                let sign = if cmd == "TurnLeft" { 1. } else { -1. };
                self.scene_view.angle += sign * quarter;
                self.scene_view.pan = (0., 0.);
            }
            "MapWindow" | "LidarScope" => self.open_map_window(cmd == "LidarScope")?,
            "CollapseMap" => self.scene_view.map_collapsed ^= true,
            "Options" | "CloseOptions" => {
                let open =
                    get::<naui_winui3::Microsoft::UI::Xaml::UIElement>(&self.root, "Extras")?
                        .Visibility()?
                        == naui_winui3::Microsoft::UI::Xaml::Visibility::Visible;
                self.show("Extras", !open)?;
            }
            "CompareOpen" | "CompareClose" => {
                self.show("Compare", cmd == "CompareOpen")?;
                self.show("CompareOpen", cmd != "CompareOpen")?;
            }
            "FitScene" => {
                self.scene_view.reset();
                self.stop_following()?;
            }
            "Top" => self.stage.camera.preset(1),
            "Under" => self.stage.camera.preset(2),
            "Label" if self.stage.has_plate() => self.stage.camera.preset(3),
            "Fit" => self.stage.camera.preset(0),
            "RotateLeft" => self.stage.camera.turn(-1, 0),
            "RotateRight" => self.stage.camera.turn(1, 0),
            "TiltUp" => self.stage.camera.turn(0, 1),
            "TiltDown" => self.stage.camera.turn(0, -1),
            "ModelMinus" => self.stage.camera.scale(0.8),
            "ModelPlus" => self.stage.camera.scale(1.25),
            "Sim" | "Focus" | "Model" | "Physics" => {
                self.view = panels::VIEWS
                    .iter()
                    .position(|view| *view == cmd)
                    .expect("a view");
                self.select_view()?;
                self.update_panels()?;
            }
            _ => self.settings_action(cmd)?,
        }
        Ok(())
    }
    pub(crate) fn draw(&mut self, p: &mut Painter) {
        if self.view == 1 {
            self.wiring(p);
            return;
        }
        if self.view == PHYSICS {
            self.physics_plots(p);
            return;
        }
        let s = &self.sim;
        if self.view == MODEL {
            let dark = self
                .root
                .ActualTheme()
                .is_ok_and(|t| t == naui_winui3::Microsoft::UI::Xaml::ElementTheme::Dark);
            let density = density(&self.root);
            if let Err(e) = self.stage.render(p, s, self.preview, dark, density) {
                self.problem = e;
            }
            return;
        }
        let ink = self.ink();
        self.scene_canvas
            .paint(p, s, self.scene_view, ink, density(&self.root));
        self.frames += 1;
    }
    pub(crate) fn update(&mut self) -> Result<bool> {
        self.sim.poll();
        let delta = self.last.elapsed().as_secs_f64().min(0.1);
        self.last = Instant::now();
        if self.view == MODEL {
            self.update_preview(delta)?;
        }
        if self.closing && !self.busy() {
            return Ok(true);
        }
        self.finish_jobs()?;
        self.start_pending()?;
        if Stands::of(&self.sim) != self.shown_run || self.refresh.elapsed().as_millis() > 145 {
            self.show_changes()?;
        }
        if let Some(step) = self.test {
            return self.test_step(step);
        }
        Ok(false)
    }
    /// The panels, the other windows and the title, as they are now.
    pub(crate) fn show_changes(&mut self) -> Result<()> {
        if self.view == MODEL {
            self.update_preview(0.)?;
        }
        self.refresh = Instant::now();
        self.shown_run = Stands::of(&self.sim);
        self.update_panels()?;
        self.refresh_tool_windows()?;
        self.refresh_map_windows()?;
        self.block("Notice", &self.warning())?;
        self.show("Notice", !self.warning().is_empty())?;
        self.block("Status", &self.sim.status_line())?;
        self.block("Clock", &self.sim.clock_line())?;
        self.take_appearance()?;
        self.show_standing()
    }
    /// What went wrong, if anything did.
    fn warning(&self) -> std::borrow::Cow<'_, str> {
        use sweepersim_gui_shared::robot_model;
        let said = if self.problem.is_empty() {
            &self.sim.error
        } else {
            &self.problem
        };
        if !said.is_empty() {
            return said.into();
        }
        // A robot drawn without its mesh files.
        robot_model::fault(self.sim.config.robot_value())
            .or_else(|| robot_model::fault(robot_model::drawn(self.stage.camera, Some(&self.sim))))
            .unwrap_or_default()
            .into()
    }
    /// Starts the session that waits for the stopped one and shows the one
    /// that has started.
    pub(crate) fn start_pending(&mut self) -> Result<()> {
        if !self.busy() {
            if let Some(cfg) = self.pending.take() {
                self.problem.clear();
                self.failed = None;
                self.opening = Some(Opening::new(cfg));
            }
        }
        if let Some((cfg, opened)) = self.opening.as_ref().and_then(Opening::take) {
            self.opening = None;
            self.settings = cfg;
            match opened {
                Ok(opened) => self.show_session(opened)?,
                Err(e) => {
                    self.failed = Some((lacks_scene(&e, &self.settings), e.clone()));
                    self.problem = e;
                    // Check the scene that was asked for; it can be taken off.
                    self.list_scenes()?;
                }
            }
        }
        Ok(())
    }
    fn show_session(&mut self, opened: Opened) -> Result<()> {
        self.sim = opened.session;
        self.show("Placement", false)?;
        self.drive_sliders()?;
        self.scene_view = sweepersim_gui_shared::scene_view::SceneView::opening();
        self.scene_canvas.load(opened.mesh);
        if self.sim.config.bench() {
            self.click("Focus")?;
        }
        self.scene_opened()
    }
    /// Both setpoints at rest, within what the session's robot takes.
    pub(crate) fn drive_sliders(&self) -> Result<()> {
        let (forward, turn) = self.sim.drive_range();
        for (id, most) in [("Velocity", forward), ("Turn", turn)] {
            let slider = get::<Slider>(&self.root, id)?;
            slider.SetValue2(0.)?;
            slider.SetMinimum(-most)?;
            slider.SetMaximum(most)?;
        }
        Ok(())
    }
}

/// The part of the main screen that the taskbar leaves, in pixels.
pub(crate) fn work_area() -> Option<windows::Win32::Foundation::RECT> {
    use windows::Win32::UI::WindowsAndMessaging::{
        SystemParametersInfoW, SPI_GETWORKAREA, SYSTEM_PARAMETERS_INFO_UPDATE_FLAGS,
    };
    let mut area = windows::Win32::Foundation::RECT::default();
    let read = unsafe {
        SystemParametersInfoW(
            SPI_GETWORKAREA,
            0,
            Some(std::ptr::from_mut(&mut area).cast()),
            SYSTEM_PARAMETERS_INFO_UPDATE_FLAGS(0),
        )
    };
    read.is_ok().then_some(area)
}

/// The work area of the main screen in layout units, less a title bar.
fn screen_room() -> (f64, f64) {
    use windows::Win32::UI::HiDpi::GetDpiForSystem;
    let scale = f64::from(unsafe { GetDpiForSystem() }.max(96)) / 96.;
    work_area().map_or((f64::INFINITY, f64::INFINITY), |area| {
        (
            f64::from(area.right - area.left) / scale,
            f64::from(area.bottom - area.top) / scale - 32.,
        )
    })
}

fn main() -> naui_core::Result<()> {
    let test = std::env::args().find_map(|s| match s.as_str() {
        "--self-test" => Some("native"),
        "--bench-test" => Some("bench"),
        "--echo-test" => Some("echo"),
        "--board-test" => Some("board"),
        _ => None,
    });
    naui_windows::run(naui_core::Settings::new("SweeperSim"), move |ui| {
        // The Mac app's size and minimum, each within what the screen leaves.
        let (width, height) = screen_room();
        let win = ui.window("SweeperSim", width.min(1440.), height.min(900.))?;
        win.set_min_size(width.min(1100.), height.min(700.));
        let canvas = ui.canvas()?;
        build(ui, win, canvas, test)
            .map_err(|e| naui_core::Error::new("start WinUI", e.to_string()))
    })
}
