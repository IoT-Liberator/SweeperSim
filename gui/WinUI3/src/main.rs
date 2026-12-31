// SPDX-License-Identifier: Apache-2.0
#![cfg_attr(target_os = "windows", windows_subsystem = "windows")]
//! Native WinUI 3 host. All session and device state belongs to sweepersim-gui-shared.
mod appended;
mod awake;
mod constant_buffers;
mod dock;
mod gpu;
mod input;
mod map_windows;
mod mcu_page;
mod model_page;
mod opened;
mod outside;
mod panels;
mod physics_page;
mod refresh;
mod remembered;
mod scene_canvas;
mod self_test;
mod setup;
mod simulation_page;
mod stage;
mod standing;
mod tool_windows;
mod window;
use crate::panels::{FOCUS, MODEL, PHYSICS};
use crate::tool_windows::Tool;
use crate::window::{build, density, filled, set_icon};
use naui_core::{Color, Painter, Point, Rect};
use naui_windows::{Canvas, Ui, Window};
use naui_winui3::Microsoft::UI::{
    Dispatching::DispatcherQueueTimer,
    Xaml::{
        Controls::{Button, ComboBox, Grid, Slider, TextBlock, TextBox},
        Markup::XamlReader,
        RoutedEventHandler,
    },
};
use std::{cell::RefCell, time::Instant};
use sweepersim_gui_shared::parts::PanelKey;
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::{
    background::Pending, choices, parts::Removable, refresh::Due, Opened, Session, SessionHost,
    Settings,
};
use windows_core::{IInspectable, Interface, Result, HSTRING};

/// Work done off the window's thread; true once its value has been taken.
pub(crate) type Job = Box<dyn FnMut(&mut Screen) -> Result<bool>>;

/// The toolbar's elements that the panels set. The bar takes its commands out
/// of the tree while it moves them to its "…" menu or back, and only what is
/// in the tree is found by its name: these are kept from the start.
const TOOLBAR: [&str; 9] = [
    "Scenes",
    "Viewer",
    "Play",
    "PlayIcon",
    "Stop",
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
/// Gives the text block `name` under `root` its text, only when that changes:
/// set anew, a selection in it goes.
pub(crate) fn set_text(root: &Grid, name: &str, text: &str) -> Result<()> {
    let block = get::<TextBlock>(root, name)?;
    let text = HSTRING::from(text);
    if block.Text()? != text {
        block.SetText(&text)?;
    }
    Ok(())
}
/// The chosen line of the picker `name` under `root`; the first while none is.
pub(crate) fn selected(root: &Grid, name: &str) -> Result<usize> {
    Ok(get::<ComboBox>(root, name)?.SelectedIndex()?.max(0) as usize)
}
pub(crate) struct Screen {
    pub(crate) ui: Ui,
    pub(crate) inspector: Option<tool_windows::ToolWindow>,
    pub(crate) analyzer: Option<tool_windows::ToolWindow>,
    pub(crate) win: Window,
    pub(crate) awake: awake::Awake,
    pub(crate) root: Grid,
    pub(crate) canvas: Canvas,
    pub(crate) sim: Session,
    /// The settings, the session that is starting and what went wrong.
    pub(crate) host: SessionHost,
    pub(crate) view: usize,
    pub(crate) timer: DispatcherQueueTimer,
    pub(crate) test: Option<u32>,
    pub(crate) begin: Instant,
    pub(crate) jobs: Vec<Job>,
    pub(crate) signals: Canvas,
    pub(crate) detail: Canvas,
    /// The tiles' tooltips as they were last set.
    pub(crate) tile_help: RefCell<[String; 6]>,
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
    /// What the disk was last asked for the chip ID field.
    pub(crate) chip_id_asked: Option<sweepersim_gui_shared::chip_id::Ask>,
    /// The place the physics history is shown at.
    pub(crate) physics_cursor: sweepersim_gui_shared::timeline::Cursor,
    pub(crate) scene_view: sweepersim_gui_shared::scene_view::SceneView,
    pub(crate) scene_canvas: scene_canvas::SceneCanvas,
    /// When the panels were last shown.
    pub(crate) refreshed: Instant,
    pub(crate) drawing: refresh::Drawing,
    pub(crate) frames: usize,
    pub(crate) stage: stage::Stage,
    pub(crate) drag: Option<Point>,
    /// The system asks for reduced motion.
    pub(crate) still: bool,
    /// The model pictures drawn when the self-test last acted.
    pub(crate) frames_at_last_step: u64,
    /// The script of the bench, echo and board tests; none runs the native one.
    pub(crate) script: Option<sweepersim_gui_shared::self_test::Script>,
    pub(crate) preview: sweepersim_gui_shared::robot_model::Preview,
    pub(crate) last: Instant,
    /// The appearance, the window and the scenes opened.
    pub(crate) kept: sweepersim_gui_shared::preferences::Preferences,
    /// None in a self-test, which leaves them as they are.
    pub(crate) saver: Option<sweepersim_gui_shared::preferences::Saver>,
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
    /// End what goes on and start with `cfg` once it has ended.
    pub(crate) fn replace(&mut self, cfg: Settings) {
        self.host.restart(cfg, Some(&mut self.sim));
    }
    pub(crate) fn stop(&mut self) {
        self.host.stop(Some(&mut self.sim));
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
            // A job that fails is said and done with: an error returned from
            // the timer would end the program.
            match job(self) {
                Ok(false) => {
                    self.jobs.push(job);
                    continue;
                }
                Ok(true) => {}
                Err(why) => self.host.problem = why.message().to_string(),
            }
            self.show_changes()?;
            self.drawing.again();
        }
        Ok(())
    }
    pub(crate) fn click(&mut self, cmd: &str) -> Result<()> {
        match cmd {
            "Play" => self.host.play(Some(&mut self.sim)),
            "Stop" => self.stop(),
            "Step" => self
                .sim
                .advance(sweepersim_gui_shared::choices::STEPS[self.pick("Duration")?]),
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
            "Guide" => self.open_guide(),
            "Notices" => self.open_notices(),
            "StandingOpen" => self.open_chooser()?,
            "StandingRobot" => self.click("Settings")?,
            "KeyStart" => self.sim.key(PanelKey::Start),
            "KeyDock" => self.sim.key(PanelKey::Dock),
            "KeySpot" => self.sim.key(PanelKey::Spot),
            "Restart" => self.host.again(Some(&mut self.sim)),
            "PartBin" | "PartCloth" | "PartTank" => {
                let at = panels::PARTS.iter().position(|&item| item == cmd);
                let part = Removable::ALL[at.expect("an item of a part")];
                self.sim.fit(part, self.checked(cmd)?);
            }
            "PlotLive" => get::<Slider>(&self.root, "Seek")?.SetValue2(1000.)?,
            "Sim" | "Focus" | "Model" | "Physics" => {
                self.view = panels::VIEWS
                    .iter()
                    .position(|view| *view == cmd)
                    .expect("a view");
                self.select_view()?;
                self.update_panels()?;
            }
            _ => {
                let of_a_page = self.click_scene(cmd)?
                    || self.click_bench(cmd)?
                    || self.click_dock(cmd)?
                    || self.click_model(cmd)?;
                if !of_a_page {
                    self.settings_action(cmd)?;
                }
            }
        }
        Ok(())
    }
    pub(crate) fn draw(&mut self, p: &mut Painter) {
        if self.view == FOCUS {
            self.wiring(p);
            return;
        }
        if self.view == PHYSICS {
            self.physics_plots(p);
            return;
        }
        let s = &self.sim;
        if self.view == MODEL {
            let dark = self.dark();
            let density = density(&self.root);
            if let Err(e) = self.stage.render(p, s, self.preview, dark, density) {
                self.host.problem = e;
            }
            return;
        }
        let dark = self.dark();
        self.scene_canvas.paint(
            p,
            s,
            self.scene_view,
            (dark, self.contrast()),
            density(&self.root),
        );
        self.frames += 1;
    }
    /// One tick of the timer: returns what is to be drawn, and nothing once
    /// the window is to close.
    pub(crate) fn update(&mut self) -> Result<Option<Due>> {
        self.sim.poll();
        let delta = self.last.elapsed().as_secs_f64().min(0.1);
        self.last = Instant::now();
        if self.view == MODEL {
            self.update_preview(delta)?;
        }
        if self.host.closed(Some(&self.sim)) {
            self.awake.hold(false);
            return Ok(None);
        }
        self.finish_jobs()?;
        self.start_pending()?;
        if let Some(why) = self.saver.as_ref().and_then(|saver| saver.failure()) {
            self.host.problem = why;
        }
        self.awake.hold(self.host.keeps_awake(Some(&self.sim)));
        // Read while the inspector is open; what arrives is a change.
        if self.inspector.is_some() && self.sim.config.power {
            self.sim.electrical();
        }
        let Some(step) = self.test else {
            let due = self.due(Instant::now())?;
            if due.rest {
                self.show_changes()?;
            }
            return Ok(Some(due));
        };
        // A self-test counts pictures: it draws at every tick.
        if self.refreshed.elapsed().as_millis() > 145 {
            self.show_changes()?;
        }
        let over = self.test_step(step)?;
        Ok((!over).then_some(Due {
            scene: true,
            rest: true,
        }))
    }
    /// The panels, the other windows and the title, as they are now.
    pub(crate) fn show_changes(&mut self) -> Result<()> {
        if self.view == MODEL {
            self.update_preview(0.)?;
        }
        self.refreshed = Instant::now();
        self.update_panels()?;
        self.refresh_tool_windows()?;
        self.refresh_map_windows()?;
        self.block("Notice", &self.warning())?;
        self.show("Notice", !self.warning().is_empty())?;
        self.block("Status", &self.sim.status_line())?;
        self.block("Clock", &self.sim.clock_line())?;
        self.take_appearance()?;
        self.follow_motion()?;
        self.show_first_run()?;
        self.show_standing()
    }
    /// What went wrong, if anything did.
    fn warning(&self) -> std::borrow::Cow<'_, str> {
        self.host.warning(Some(&self.sim), self.stage.camera)
    }
    /// Starts the session that waits for the stopped one and shows the one
    /// that has started.
    pub(crate) fn start_pending(&mut self) -> Result<()> {
        self.host.start_pending(Some(&self.sim));
        match self.host.take_opened() {
            Some(Ok(opened)) => self.show_session(opened)?,
            // Check the scene that was asked for; it can be taken off.
            Some(Err(_)) => self.list_scenes()?,
            None => {}
        }
        Ok(())
    }
    fn show_session(&mut self, opened: Opened) -> Result<()> {
        self.sim = opened.session;
        self.drawing.sessions += 1;
        self.show("Placement", false)?;
        self.open_live()?;
        self.drive_sliders()?;
        self.scene_view = sweepersim_gui_shared::scene_view::SceneView::opening();
        self.scene_canvas.load(opened.mesh);
        if self.sim.config.bench() {
            self.click("Focus")?;
        }
        self.scene_opened()
    }
    /// Nothing of the run before stays in view: the cursors at the newest, the
    /// 3D Model and its preview as they open.
    fn open_live(&mut self) -> Result<()> {
        self.analyzer_cursor.live(&self.root)?;
        if let Some(window) = &mut self.analyzer {
            window.live()?;
        }
        get::<Slider>(&self.root, "Seek")?.SetValue2(1000.)?;
        self.physics_cursor = Default::default();
        if let Some(window) = &self.inspector {
            window.seek_newest()?;
        }
        get::<ComboBox>(&self.root, "Models")?.SetSelectedIndex(0)?;
        self.stage.camera = Default::default();
        self.preview.reset();
        Ok(())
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
    // SAFETY: `SPI_GETWORKAREA` writes one `RECT`, which `area` is.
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
    // SAFETY: no arguments.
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
