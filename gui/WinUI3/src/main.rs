// SPDX-License-Identifier: Apache-2.0
#![cfg_attr(target_os = "windows", windows_subsystem = "windows")]
//! Native WinUI 3 host. All session and device state belongs to sweepersim-gui-shared.
mod detached;
mod gpu;
mod panels;
mod scene_canvas;
mod setup;
mod stage;
use naui_core::{Color, Painter, Point, Rect};
use naui_windows::{Canvas, Ui, Window};
use naui_winui3::Microsoft::UI::{
    Dispatching::{DispatcherQueue, DispatcherQueueTimer},
    Xaml::{
        Controls::{Button, ComboBox, Grid, NumberBox, Slider, TextBlock, TextBox},
        Markup::XamlReader,
        RoutedEventHandler,
    },
};
use std::{cell::RefCell, time::Instant};
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::{Session, Settings, HZ};
use windows::Foundation::{TimeSpan, TypedEventHandler};
use windows_core::{IInspectable, Interface, Result, HSTRING};

/// The window's markup with the robots of the registry in the preview's list.
fn shell_markup() -> String {
    let items: String = sweepersim_gui_shared::robot_model::ROBOTS
        .iter()
        .map(|r| {
            let title = r
                .title
                .replace('&', "&amp;")
                .replace('<', "&lt;")
                .replace('"', "&quot;");
            format!("<ComboBoxItem Content=\"{title}\"/>")
        })
        .collect();
    filled(s::xaml(include_str!("shell.xaml"))).replace(
        "<!-- ROBOTS: one item per built-in robot, filled in when loaded. -->",
        &items,
    )
}
/// The markup with the shared lists in the pickers that offer them, and the
/// shared shortcuts where it names them.
fn filled(markup: String) -> String {
    use sweepersim_gui_shared::{choices, shortcuts};
    let items = |labels: Vec<String>| -> String {
        let item = |label| format!("<ComboBoxItem Content=\"{label}\"/>");
        labels.iter().map(item).collect()
    };
    let mut markup = markup
        .replace("<!-- SPEEDS -->", &items(choices::speed_labels()))
        .replace("<!-- SPANS -->", &items(choices::span_labels()))
        .replace("<!-- STEPS -->", &items(choices::step_labels()));
    for (name, accelerator) in [
        ("OPEN", shortcuts::OPEN_SCENE),
        ("STOP", shortcuts::STOP),
        ("RESTART", shortcuts::RESTART),
        ("STEP", shortcuts::STEP),
        ("SIMULATION", shortcuts::SIMULATION),
        ("MCU_FOCUS", shortcuts::MCU_FOCUS),
        ("MECHANICS", shortcuts::MECHANICS),
        ("KEY_A", shortcuts::PANEL_KEY_A),
        ("KEY_B", shortcuts::PANEL_KEY_B),
        ("KEY_C", shortcuts::PANEL_KEY_C),
        ("INSPECTOR", shortcuts::INSPECTOR),
        ("ANALYZER", shortcuts::ANALYZER_WINDOW),
    ] {
        // XAML calls Alt the menu key.
        let held: Vec<&str> = shortcuts::modifiers(accelerator)
            .map(|m| if m == "Alt" { "Menu" } else { m })
            .collect();
        let held = if held.is_empty() {
            "None".to_owned()
        } else {
            held.join(",")
        };
        markup = markup
            .replace(&format!("%{name}%"), &shortcuts::label(accelerator))
            .replace(&format!("%{name}.key%"), &shortcuts::key(accelerator))
            .replace(&format!("%{name}.modifiers%"), &held);
    }
    markup
}
fn get<T: Interface>(root: &Grid, name: &str) -> Result<T> {
    root.FindName(&HSTRING::from(name))?.cast()
}
struct Screen {
    ui: Ui,
    inspector: Option<detached::Detached>,
    analyzer: Option<detached::Detached>,
    win: Window,
    root: Grid,
    canvas: Canvas,
    sim: Session,
    view: usize,
    timer: DispatcherQueueTimer,
    test: Option<u32>,
    begin: Instant,
    closing: bool,
    pending: Option<Settings>,
    signals: Canvas,
    detail: Canvas,
    scale: (f64, f64),
    bus: usize,
    lanes: Vec<sweepersim_gui_shared::timeline::Lane>,
    /// The settings page's choices and the picker lines last drawn.
    setup: RefCell<Option<sweepersim_gui_shared::setup::Setup>>,
    setup_options: RefCell<[(String, Vec<String>); 3]>,
    /// The house last seen on the settings page.
    setup_house: std::cell::Cell<usize>,
    chart: bool,
    history: u64,
    scene_view: sweepersim_gui_shared::scene_view::SceneView,
    scene_canvas: scene_canvas::SceneCanvas,
    refresh: Instant,
    frames: usize,
    stage: stage::Stage,
    drag: Option<Point>,
    shown: u64,
    held: u64,
    board_probe: bool,
    origin: Option<(f64, f64, f64)>,
    motion: [bool; 2],
    milestone: u64,
    preview: sweepersim_gui_shared::robot_model::Preview,
    last: Instant,
    problem: String,
    /// The end each console had when it last followed its newest line.
    console_end: [f64; 2],
    compare: [Canvas; 3],
}
thread_local! {static SCREEN: RefCell<Option<Screen>>=const{RefCell::new(None)};}
fn access(f: impl FnOnce(&mut Screen) -> Result<()>) -> Result<()> {
    SCREEN.with(|slot| {
        if let Ok(mut entry) = slot.try_borrow_mut() {
            if let Some(s) = entry.as_mut() {
                return f(s);
            }
        }
        Ok(())
    })
}
fn fail(e: impl std::fmt::Display) -> windows_core::Error {
    windows_core::Error::new(windows_core::HRESULT(0x80004005u32 as i32), e.to_string())
}
impl Screen {
    fn replace(&mut self, cfg: Settings) {
        self.pending = Some(cfg);
        self.sim.stop();
    }
    fn click(&mut self, cmd: &str) -> Result<()> {
        match cmd {
            "Play" if !self.sim.running() => self.replace(self.sim.config.repeat()),
            "Play" => self.sim.toggle(),
            "Stop" => self.sim.stop(),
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
                    ("PosX", w, r.x),
                    ("PosY", h, r.y),
                    ("Heading", 360., r.yaw.to_degrees()),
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
            "InspectWindow" | "FullCpu" | "MechInspector" => {
                self.open_panel(false)?;
                if let Some(panel) = &self.inspector {
                    panel.choose_inspector(match cmd {
                        "FullCpu" => 4,
                        "InspectWindow" => 1,
                        _ => self.pick("Inspector")?,
                    })?;
                }
            }
            "OpenScene" => self.click("Sim")?,
            "ScopeWindow" => self.open_panel(true)?,
            "Start" => self.sim.key('A'),
            "Home" => self.sim.key('B'),
            "Spot" => self.sim.key('C'),
            "Restart" => self.replace(self.sim.config.repeat()),
            "Send" => {
                let input = get::<TextBox>(&self.root, "Input")?;
                self.sim.uart(&input.Text()?.to_string());
                input.SetText(&HSTRING::new())?;
            }
            "Live" => get::<Slider>(&self.root, "Review")?.SetValue2(1000.)?,
            "UntilReply" | "UntilImu" => self.sim.until_next(cmd == "UntilReply"),
            "Minus" => self.scene_view.zoom = (self.scene_view.zoom * 0.8).max(0.25),
            "Plus" => self.scene_view.zoom = (self.scene_view.zoom * 1.25).min(24.),
            "TurnLeft" => self.scene_view.angle += std::f64::consts::FRAC_PI_2,
            "TurnRight" => self.scene_view.angle -= std::f64::consts::FRAC_PI_2,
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
            "Label" => {
                get::<ComboBox>(&self.root, "Subject")?.SetSelectedIndex(0)?;
                self.stage.camera.preset(3);
            }
            "Fit" => self.stage.camera.preset(0),
            "Sim" | "Focus" | "Mech" => {
                self.view = match cmd {
                    "Sim" => 0,
                    "Focus" => 1,
                    _ => 2,
                };
                self.select_view()?;
                get::<ComboBox>(&self.root, "Inspector")?.SetSelectedIndex([1, 4, 0][self.view])?;
                self.update_panels()?;
            }
            _ => self.settings_action(cmd)?,
        }
        Ok(())
    }
    fn draw(&mut self, p: &mut Painter) {
        if self.view == 1 {
            self.wiring(p);
            return;
        }
        if self.view == 2 && self.chart {
            self.history_plots(p);
            return;
        }
        let s = &self.sim;
        if self.view == 2 {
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
    fn update(&mut self) -> Result<bool> {
        self.sim.poll();
        let delta = self.last.elapsed().as_secs_f64().min(0.1);
        self.last = Instant::now();
        if self.view == 2 {
            self.update_preview(delta)?;
        }
        if self.closing && !self.sim.running() {
            return Ok(true);
        }
        if !self.sim.running() {
            self.start_pending()?;
        }
        if self.refresh.elapsed().as_millis() > 145 {
            self.refresh = Instant::now();
            self.update_panels()?;
            self.refresh_panels()?;
        }
        if self.refresh.elapsed().as_millis() < 35 {
            self.show_title();
        }
        if let Some(step) = self.test {
            return self.test_step(step);
        }
        Ok(false)
    }
    /// The Mechanics page's choices and the preview's motion.
    fn update_preview(&mut self, delta: f64) -> Result<()> {
        let choice = get::<ComboBox>(&self.root, "Models")?
            .SelectedIndex()?
            .max(0) as usize;
        let idx = std::iter::once(0)
            .chain(
                sweepersim_gui_shared::robot_model::ROBOTS
                    .iter()
                    .map(|r| r.id),
            )
            .nth(choice)
            .unwrap_or(sweepersim_gui_shared::robot_model::MAX_ID);
        let subject = get::<ComboBox>(&self.root, "Subject")?
            .SelectedIndex()?
            .clamp(0, 2) as usize;
        if self.stage.camera.model != idx {
            self.stage.camera.model = idx;
            self.stage.camera.preset(0);
            self.preview.reset();
        }
        if self.stage.camera.subject != subject {
            self.stage.camera.subject = subject;
            self.stage.camera.preset(0);
        }
        self.preview.advance(self.stage.camera, &self.sim, delta);
        Ok(())
    }
    /// Starts the session that waits for the stopped one.
    fn start_pending(&mut self) -> Result<()> {
        if let Some(cfg) = self.pending.take() {
            self.problem.clear();
            match Session::start(cfg) {
                Ok(session) => {
                    self.sim = session;
                    self.show("Placement", false)?;
                    for id in ["Velocity", "Turn"] {
                        get::<Slider>(&self.root, id)?.SetValue2(0.)?;
                    }
                    self.scene_view = Default::default();
                    self.scene_canvas.load(&self.sim);
                    if self.sim.config.bench() {
                        self.click("Focus")?;
                    }
                }
                Err(e) => self.problem = e,
            }
        }
        Ok(())
    }
    fn show_title(&self) {
        let s = &self.sim;
        let warning = if self.problem.is_empty() {
            &s.error
        } else {
            &self.problem
        };
        self.win.set_title(&format!(
            "SweeperSim   ·   {}    {}",
            s.status_line(),
            warning
        ));
    }
    /// One tick of the self-test the command line asked for.
    fn test_step(&mut self, step: u32) -> Result<bool> {
        let s = &self.sim;
        if self.begin.elapsed().as_secs() > (if self.board_probe { 3600 } else { 55 })
            || !s.error.is_empty()
            || !self.problem.is_empty()
        {
            eprintln!("WinUI test failed at {step} {}", self.problem);
            std::process::exit(2);
        }
        if self.board_probe {
            self.probe_step(step)
        } else if s.config.bench() {
            self.bench_step(step)
        } else if s.config.board() {
            self.board_step(step)
        } else {
            self.native_step(step)
        }
    }
    /// The long test of a prepared board.
    fn probe_step(&mut self, step: u32) -> Result<bool> {
        let s = &self.sim;
        let r = s.live;
        let seconds = r.ticks as f64 / HZ;
        if seconds >= self.milestone as f64 {
            println!("Board T+{} s", self.milestone);
            self.milestone += 30;
        }
        if let Some((x, y, a)) = self.origin {
            self.motion[0] |= (r.x - x).hypot(r.y - y) > 0.05;
            self.motion[1] |= (r.yaw - a).abs() > 0.05;
        }
        match step {
            0 if seconds >= 15. => {
                if !self.scene_canvas.loaded() {
                    return Err(fail(&s::fault_missing_house_mesh()));
                }
                get::<ComboBox>(&self.root, "MapMode")?.SetSelectedIndex(3)?;
            }
            1 if seconds >= 30.
                && matches!(
                    s.reference,
                    sweepersim_gui_shared::reference::Reference::Ready(_)
                ) =>
            {
                get::<ComboBox>(&self.root, "MapMode")?.SetSelectedIndex(0)?;
                self.scene_view.coverage = true;
            }
            2 if seconds >= 120. => {
                self.origin = Some((r.x, r.y, r.yaw));
                self.click("Start")?;
            }
            3 if seconds >= 155.
                && self.motion == [true, true]
                && r.left > 0
                && r.right > 0
                && r.imu_hz > 0
                && s.scans > 0
                && !s.view.grid.is_empty()
                && !s.linux.is_empty()
                && !s.stm.is_empty() =>
            {
                self.click("Mech")?;
            }
            4 if self.stage.drawn == 1 && self.stage.frames >= 2 && self.stage.variation > 500 => {
                self.click("Play")?
            }
            5 if s.paused => self.held = r.ticks,
            6 if s.paused && r.ticks == self.held => self.click("Play")?,
            7 if !s.paused && r.ticks > self.held => self.click("Stop")?,
            8 if !s.running() => {
                self.sim.verify_recording(true).map_err(fail)?;
                println!("PASS WinUI board, 3D room and robot, reference, movement, encoders, SLAM, IMU, UART, pause, resume, TLM2, power, both compasses");
                return Ok(true);
            }
            _ => return Ok(false),
        }
        self.test = Some(step + 1);
        Ok(false)
    }
    /// The test of the MCU bench.
    fn bench_step(&mut self, step: u32) -> Result<bool> {
        let s = &self.sim;
        match step {
            0 if s.has_registers() => self.click("Step")?,
            1 if s.live.ticks == 72000 => {
                get::<ComboBox>(&self.root, "Duration")?.SetSelectedIndex(1)?;
                self.click("Step")?;
            }
            2 if s.live.ticks == 72072 => {
                self.click("Pose")?;
                for (id, value) in [("PosX", 1.), ("PosY", 1.2), ("Heading", 0.)] {
                    get::<NumberBox>(&self.root, id)?.SetValue2(value)?;
                }
                self.click("Place")?;
            }
            3 if s.paused && (s.live.x - 1.).abs() < 0.001 => {
                get::<Slider>(&self.root, "Velocity")?.SetValue2(150.)?;
                self.click("Drive")?;
            }
            4 if s.live.ticks > 72072 && s.drive_confirmed(150., 0.) => self.click("Brake")?,
            5 if s.drive_confirmed(0., 0.)
                && get::<Slider>(&self.root, "Velocity")?.Value()? == 0. =>
            {
                self.click("Stop")?
            }
            6 if !s.running() => {
                println!(
                    "PASS Rust WinUI 3, STM32 bench 1 ms + 1 µs, pose, drive, brake, shutdown"
                );
                return Ok(true);
            }
            _ => return Ok(false),
        }
        self.test = Some(step + 1);
        Ok(false)
    }
    /// The test of a board with the external worker.
    fn board_step(&mut self, step: u32) -> Result<bool> {
        let s = &self.sim;
        match step {
            0 if !s.stm.is_empty() && s.live.sequence != 0 => {
                get::<TextBox>(&self.root, "Input")?.SetText(&HSTRING::from("SweeperSim"))?;
                self.click("Send")?;
            }
            1 if s.linux.iter().any(|l| l.contains("SweeperSim"))
                && s.counts[10] >= 8
                && s.counts[11] >= 8 =>
            {
                if unsafe {
                    windows::Win32::System::LibraryLoader::GetModuleHandleW(windows_core::w!(
                        "unicorn.dll"
                    ))
                }
                .is_ok()
                {
                    return Err(fail("Unicorn loaded in UI process"));
                }
                self.click("Play")?;
            }
            2 if s.paused => self.held = s.live.ticks,
            3 if s.paused && s.live.ticks == self.held => self.click("Play")?,
            4 if !s.paused && s.live.ticks > self.held => self.click("Stop")?,
            5 if !s.running() => {
                self.sim.verify_recording(false).map_err(fail)?;
                println!("PASS Rust WinUI 3, external Unicorn worker, UART0 echo, USART1, pause, resume, TLM2, shutdown");
                return Ok(true);
            }
            _ => return Ok(false),
        }
        self.test = Some(step + 1);
        Ok(false)
    }
    /// The test of the default, native session.
    fn native_step(&mut self, step: u32) -> Result<bool> {
        let s = &self.sim;
        let pick = get::<ComboBox>(&self.root, "Models")?;
        match step {
            0 if self.frames > 1 && s.scans > 0 => self.click("Start")?,
            1 if s.live.left > 0 => self.click("Play")?,
            2..=11 if s.paused => {
                if self.view != 2 {
                    self.click("Mech")?;
                }
                let picks: [i32; 10] = [4, 2, 4, 1, 1, 0, 2, 4, 2, 1];
                if step > 2 {
                    let expect = picks[(step - 3) as usize].max(1);
                    if self.stage.drawn != expect as u32
                        || self.stage.frames <= self.shown
                        || self.stage.variation < 500
                    {
                        return Ok(false);
                    }
                }
                self.shown = self.stage.frames;
                let id = picks[(step - 2) as usize].min(3);
                pick.SetSelectedIndex(id)?;
                if pick.SelectedIndex()? != id {
                    return Err(fail("Incorrect combo box selection"));
                }
            }
            12 if s.paused
                && self.stage.drawn == 1
                && self.stage.frames > self.shown
                && self.stage.variation > 500 =>
            {
                self.click("InspectWindow")?;
                self.click("ScopeWindow")?;
                self.click("Label")?;
                self.shown = self.stage.frames;
            }
            13 if self.stage.frames > self.shown + 1 && self.stage.variation > 500 => {
                get::<ComboBox>(&self.root, "Subject")?.SetSelectedIndex(2)?;
                self.shown = self.stage.frames;
            }
            14 if self.stage.frames > self.shown + 1 && self.stage.variation > 500 => {
                self.click("Play")?
            }
            15 if !s.paused => {
                if self.detached_plot().is_none() || self.inspector.is_none() {
                    return Err(fail("Detached windows did not open"));
                }
                self.close_panels();
                self.click("Focus")?;
                self.click("Stop")?;
            }
            16 if !s.running() => {
                self.sim.verify_recording(false).map_err(fail)?;
                stage::Stage::check_scene().map_err(fail)?;
                self.arrange(true, true)?;
                if get::<naui_winui3::Microsoft::UI::Xaml::UIElement>(&self.root, "DockPage")?
                    .Visibility()?
                    != naui_winui3::Microsoft::UI::Xaml::Visibility::Visible
                {
                    return Err(fail("Dock did not collapse to pages"));
                }
                self.arrange(false, false)?;
                self.click("Settings")?;
                self.click("Example")?;
                if get::<naui_winui3::Microsoft::UI::Xaml::UIElement>(&self.root, "Setup")?
                    .Visibility()?
                    != naui_winui3::Microsoft::UI::Xaml::Visibility::Visible
                {
                    return Err(fail("Missing settings"));
                }
                self.click("Cancel")?;
                println!("PASS Rust WinUI 3, TLM1, settings, detached inspector and analyzer, 10 selections, D3D11 room resize and three models, label, dock, native session, scans, motion, pause, resume, stop, {} 3D frames",self.stage.frames);
                return Ok(true);
            }
            _ => return Ok(false),
        }
        self.test = Some(step + 1);
        Ok(false)
    }
}
fn tick() -> Result<()> {
    let mut finish = false;
    let mut next = None;
    access(|s| {
        finish = s.update()?;
        if !finish {
            next = Some((
                s.canvas.clone(),
                s.signals.clone(),
                s.detail.clone(),
                s.view != 2,
                s.detached_plot(),
                s.comparing()?.then(|| s.compare.clone()),
            ));
        }
        Ok(())
    })?;
    if let Some((c, sig, detail, active, floating, compare)) = next {
        for map in compare.iter().flatten() {
            map.redraw();
        }
        c.redraw();
        if active {
            sig.redraw();
            detail.redraw();
        }
        if let Some(plot) = floating {
            plot.redraw();
        }
    }
    if finish {
        if let Some(mut s) = SCREEN.with(|slot| slot.take()) {
            s.close_panels();
            s.timer.Stop()?;
            s.win.close();
        }
    }
    Ok(())
}
fn build(ui: &Ui, win: Window, canvas: Canvas, test: Option<&str>) -> Result<()> {
    let root: Grid = XamlReader::Load(&HSTRING::from(shell_markup()))?.cast()?;
    use naui_winui3::Microsoft::UI::Xaml::{ElementTheme, Media::MicaBackdrop};
    if let Ok(backdrop) = MicaBackdrop::new() {
        let _ = win.native_window().SetSystemBackdrop(&backdrop);
    }
    let preview = test.is_none() && std::env::args().any(|a| a == "--preview");
    if preview {
        root.SetRequestedTheme(if std::env::args().any(|a| a == "--dark") {
            ElementTheme::Dark
        } else {
            ElementTheme::Light
        })?;
    }
    let (detail, signals) = canvases(ui, &root, &canvas)?;
    let compare = compare_maps(ui, &root)?;
    about(&root)?;
    connect_keys(&root)?;
    win.native_window().SetContent(&root)?;
    set_icon(&win)?;
    let timer = DispatcherQueue::GetForCurrentThread()?.CreateTimer()?;
    timer.SetInterval(TimeSpan { Duration: 500000 })?;
    timer.SetIsRepeating(true)?;
    timer.Tick(&TypedEventHandler::<DispatcherQueueTimer, IInspectable>::new(|_, _| tick()))?;
    connect_buttons(&root)?;
    connect_pointer(&canvas);
    win.on_close_request(|| {
        let _ = access(|s| {
            s.closing = true;
            s.sim.stop();
            Ok(())
        });
        naui_core::CloseResponse::KeepOpen
    });
    let cfg = session_settings(test)?;
    let mut screen = Screen {
        ui: ui.clone(),
        inspector: None,
        analyzer: None,
        win: win.clone(),
        root,
        canvas,
        sim: Session::start(cfg).map_err(fail)?,
        view: 0,
        timer: timer.clone(),
        test: test.map(|_| 0),
        begin: Instant::now(),
        closing: false,
        pending: None,
        signals,
        detail,
        scale: (0., 0.02),
        bus: 2,
        lanes: Vec::new(),
        setup: Default::default(),
        setup_options: Default::default(),
        setup_house: Default::default(),
        chart: false,
        history: u64::MAX,
        scene_view: Default::default(),
        scene_canvas: Default::default(),
        refresh: Instant::now(),
        frames: 0,
        stage: Default::default(),
        drag: None,
        shown: 0,
        held: 0,
        board_probe: test == Some("board"),
        origin: None,
        motion: [false; 2],
        milestone: 0,
        preview: Default::default(),
        last: Instant::now(),
        problem: String::new(),
        console_end: [0.; 2],
        compare,
    };
    screen.scene_canvas.load(&screen.sim);
    screen.select_view()?;
    if preview {
        screen.sim.key('A');
        if std::env::args().any(|a| a == "--settings") {
            screen.click("Settings")?;
        }
        if std::env::args().any(|a| a == "--focus") {
            screen.click("Focus")?;
        }
    }
    if screen.board_probe {
        screen.scene_view.iso = true;
    }
    if screen.sim.config.bench() {
        screen.click("Focus")?;
    }
    SCREEN.with(|slot| slot.replace(Some(screen)));
    win.show();
    timer.Start()
}
/// The drawing surfaces in their places: the sidebar's detail, the scene and
/// the signals. Returns the detail's and the signals' canvas.
fn canvases(ui: &Ui, root: &Grid, canvas: &Canvas) -> Result<(Canvas, Canvas)> {
    let detail = ui.canvas().map_err(fail)?;
    get::<Grid>(root, "Twin")?
        .Children()?
        .Append(&detail.native_grid())?;
    detail.on_draw(|p| {
        let _ = access(|s| {
            let (w, h) = (p.width(), p.height());
            if s.view == 0 {
                sweepersim_gui_shared::diagrams::twin(
                    &mut scene_canvas::Fluent(p, s.dark()),
                    &s.sim,
                    w,
                    h,
                )
            } else if s.view == 1 {
                sweepersim_gui_shared::diagrams::scene(
                    &mut scene_canvas::Fluent(p, s.dark()),
                    &s.sim,
                    Default::default(),
                    w,
                    h,
                    false,
                )
            }
            Ok(())
        });
    });
    get::<Grid>(root, "Surface")?
        .Children()?
        .Append(&canvas.native_grid())?;
    let signals = ui.canvas().map_err(fail)?;
    get::<Grid>(root, "Signals")?
        .Children()?
        .Append(&signals.native_grid())?;
    signals.on_draw(|p| {
        let _ = access(|s| {
            s.scope(p);
            Ok(())
        });
    });
    Ok((detail, signals))
}
/// The three maps of the comparison page.
fn compare_maps(ui: &Ui, root: &Grid) -> Result<[Canvas; 3]> {
    let compare = [ui.canvas(), ui.canvas(), ui.canvas()];
    let compare = compare.map(|c| c.map_err(fail));
    let [a, b, c] = compare;
    let compare = [a?, b?, c?];
    for (pane, map) in compare.iter().enumerate() {
        get::<Grid>(root, &format!("Compare{pane}"))?
            .Children()?
            .Append(&map.native_grid())?;
        map.on_draw(move |p| {
            let _ = access(|s| {
                let (w, h) = (p.width(), p.height());
                let dark = s.dark();
                sweepersim_gui_shared::diagrams::compare(
                    &mut scene_canvas::Fluent(p, dark),
                    &s.sim,
                    pane,
                    w,
                    h,
                );
                Ok(())
            });
        });
    }
    Ok(compare)
}
/// The keyboard: the UART0 field and the window's shortcuts.
fn connect_keys(root: &Grid) -> Result<()> {
    use naui_winui3::Microsoft::UI::Xaml::{Input::KeyEventHandler, UIElement, Visibility};
    // A bubbled key leaves text fields and focused controls in charge of their input.
    get::<TextBox>(root, "Input")?.KeyDown(&KeyEventHandler::new(|_, args| {
        if let Some(key) = args.as_ref() {
            if key.Key()?.0 == 13 && !key.KeyStatus()?.WasKeyDown {
                access(|s| s.click("Send"))?;
                key.SetHandled(true)?;
            }
        }
        Ok(())
    }))?;
    root.KeyDown(&KeyEventHandler::new(|_, args| {
        let Some(key) = args.as_ref() else {
            return Ok(());
        };
        use windows::Win32::UI::Input::KeyboardAndMouse::{
            GetKeyState, VK_CONTROL, VK_OEM_PERIOD, VK_SPACE,
        };
        let ctrl = unsafe { GetKeyState(VK_CONTROL.0 as i32) } < 0;
        let vk = key.Key()?.0 as u16;
        if vk == 27 && !key.Handled()? && !key.KeyStatus()?.WasKeyDown {
            access(|s| {
                if get::<UIElement>(&s.root, "Setup")?.Visibility()? == Visibility::Visible {
                    let confirmation = get::<UIElement>(&s.root, "ConfirmRemoval")?.Visibility()?
                        == Visibility::Visible;
                    s.click(if confirmation { "Keep" } else { "Cancel" })?;
                    key.SetHandled(true)?;
                }
                Ok(())
            })?;
            return Ok(());
        }
        let command = if ctrl && (49..=51).contains(&vk) {
            panels::VIEWS[(vk - 49) as usize]
        } else if vk == VK_SPACE.0 && !ctrl {
            "Play"
        } else if vk == VK_OEM_PERIOD.0 && ctrl {
            "Stop"
        } else {
            return Ok(());
        };
        if !key.Handled()? && !key.KeyStatus()?.WasKeyDown {
            access(|s| {
                if get::<UIElement>(&s.root, "Setup")?.Visibility()? != Visibility::Visible {
                    s.click(command)?;
                    key.SetHandled(true)?;
                }
                Ok(())
            })?;
        }
        Ok(())
    }))?;
    Ok(())
}
/// Every button sends its name to the screen.
fn connect_buttons(root: &Grid) -> Result<()> {
    use naui_winui3::Microsoft::UI::Xaml::Controls::Primitives::ButtonBase;
    for name in [
        "Settings",
        "Cancel",
        "LoadBoard",
        "Back",
        "Keep",
        "RemovePreset",
        "SaveBoard",
        "Forget",
        "Apply",
        "InspectWindow",
        "ScopeWindow",
        "PickScene",
        "PickRobot",
        "PickMcu",
        "PickNav",
        "PickFlash",
        "PickBoot",
        "PickKernel",
        "PickLinuxImage",
        "PickRecord",
        "ExportScan",
        "ExportEvents",
        "Minus",
        "Plus",
        "Options",
        "CloseOptions",
        "CompareOpen",
        "CompareClose",
        "TurnLeft",
        "TurnRight",
        "OpenScene",
        "FullCpu",
        "MechInspector",
        "FitScene",
        "Send",
        "Live",
        "Drive",
        "Brake",
        "Pose",
        "Place",
        "DismissPose",
        "UntilReply",
        "UntilImu",
        "Play",
        "Stop",
        "Restart",
        "Step",
        "Start",
        "Home",
        "Spot",
        "Top",
        "Under",
        "Fit",
        "Label",
    ] {
        get::<ButtonBase>(root, name)?.Click(&RoutedEventHandler::new(move |_, _| {
            access(|s| s.click(name))
        }))?;
    }
    Ok(())
}
/// Drawing, dragging and the wheel on the main canvas.
fn connect_pointer(canvas: &Canvas) {
    canvas.on_draw(|p| {
        let _ = access(|s| {
            s.draw(p);
            Ok(())
        });
    });
    canvas.on_pointer(|e| {
        use naui_core::PointerPhase;
        let _ = access(|s| {
            match e.phase {
                PointerPhase::Down => s.drag = Some(e.point),
                PointerPhase::Move if s.drag.is_some() => {
                    let old = s.drag.replace(e.point).unwrap();
                    if s.view == 2 {
                        s.stage.camera.orbit(e.point.x - old.x, e.point.y - old.y);
                    } else if s.view == 0 {
                        s.scene_view.pan.0 += e.point.x - old.x;
                        s.scene_view.pan.1 += e.point.y - old.y;
                    }
                }
                _ => s.drag = None,
            }
            Ok(())
        });
    });
    canvas.on_wheel(|e| {
        let _ = access(|s| {
            let scale = if e.wheel_y < 0. { 1.12 } else { 1. / 1.12 };
            if s.view == 2 {
                s.stage.camera.scale(scale);
            } else if s.view == 0 {
                s.scene_view.zoom = (s.scene_view.zoom * scale).clamp(0.25, 24.);
            }
            Ok(())
        });
        naui_core::EventResponse::Handled
    });
}
/// The session the window opens with.
fn session_settings(test: Option<&str>) -> Result<Settings> {
    Ok(match test {
        Some("board") => {
            let location = std::env::var_os("SWEEPERSIM_BOARD_TEST_PROFILE")
                .ok_or_else(|| fail(&s::error_choose_preset()))?;
            let mut cfg = Settings::load(std::path::Path::new(&location)).map_err(fail)?;
            cfg.record = std::env::var_os("SWEEPERSIM_BOARD_TEST_OUTPUT")
                .ok_or_else(|| fail(&s::error_new_recording()))?
                .into();
            cfg.power = true;
            cfg
        }
        Some(mode) => sweepersim_gui_shared::settings::fixture(mode).map_err(fail)?,
        // `--profile FILE` starts with saved board paths.
        None => match std::env::args_os().skip_while(|a| a != "--profile").nth(1) {
            Some(file) => Settings::load(std::path::Path::new(&file)).map_err(fail)?,
            None => Settings::default_scene(),
        },
    })
}
/// Device pixels per layout unit, for images rendered off screen.
fn density(root: &Grid) -> f64 {
    use naui_winui3::Microsoft::UI::Xaml::UIElement;
    root.cast::<UIElement>()
        .and_then(|v| v.XamlRoot())
        .and_then(|v| v.RasterizationScale())
        .map_or(1., |v| v.clamp(1., 4.))
}
/// The icon and the version in Settings → About.
fn about(root: &Grid) -> Result<()> {
    use naui_winui3::Microsoft::UI::Xaml::{Controls::Image, Media::Imaging::BitmapImage};
    get::<TextBlock>(root, "AboutName")?.SetText(&HSTRING::from(format!(
        "SweeperSim {}",
        option_env!("SWEEPERSIM_VERSION").unwrap_or(env!("CARGO_PKG_VERSION"))
    )))?;
    let file = std::env::temp_dir().join("sweepersim-about.png");
    let icon =
        include_bytes!("../../GTK4/icons/hicolor/128x128/apps/org.iotliberator.SweeperSim.png");
    if std::fs::write(&file, icon).is_ok() {
        let uri = windows::Foundation::Uri::CreateUri(&HSTRING::from(file.as_os_str()))?;
        let image = BitmapImage::new()?;
        image.SetUriSource(&uri)?;
        get::<Image>(root, "AboutIcon")?.SetSource(&image)?;
    }
    Ok(())
}
/// The program's own icon (resource 1, see build.rs) for a window's title bar
/// and task bar button; an unpackaged WinUI window has none by itself.
fn set_icon(win: &Window) -> Result<()> {
    use windows::Win32::{
        Foundation::{LPARAM, WPARAM},
        System::LibraryLoader::GetModuleHandleW,
        UI::HiDpi::{GetDpiForWindow, GetSystemMetricsForDpi},
        UI::WindowsAndMessaging::{
            LoadImageW, SendMessageW, ICON_BIG, ICON_SMALL, IMAGE_ICON, LR_DEFAULTCOLOR, SM_CXICON,
            SM_CXSMICON, WM_SETICON,
        },
    };
    unsafe {
        let window = win
            .native_window()
            .cast::<naui_winui3::IWindowNative>()?
            .WindowHandle()?;
        let module = GetModuleHandleW(None)?;
        for (kind, metric) in [(ICON_BIG, SM_CXICON), (ICON_SMALL, SM_CXSMICON)] {
            let size = GetSystemMetricsForDpi(metric, GetDpiForWindow(window));
            let icon = LoadImageW(
                Some(module.into()),
                windows_core::PCWSTR(1 as *const u16),
                IMAGE_ICON,
                size,
                size,
                LR_DEFAULTCOLOR,
            )?;
            SendMessageW(
                window,
                WM_SETICON,
                Some(WPARAM(kind as usize)),
                Some(LPARAM(icon.0 as isize)),
            );
        }
    }
    Ok(())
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
        let win = ui.window("SweeperSim", 1440., 900.)?;
        let canvas = ui.canvas()?;
        build(ui, win, canvas, test)
            .map_err(|e| naui_core::Error::new("start WinUI", e.to_string()))
    })
}
