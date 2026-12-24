// SPDX-License-Identifier: Apache-2.0
//! Native GTK4 front end. Simulation, telemetry and session state live in Rust outside the toolkit.
mod controls;
mod draw;
mod probe;
mod render;
mod window;
use adw::prelude::*;
use draw::SceneView;
use gtk::{
    gdk, gio, glib,
    Orientation::{Horizontal as H, Vertical as V},
};
use render::{Camera, Renderer};
use std::{
    cell::{Cell, RefCell},
    path::PathBuf,
    rc::Rc,
    time::Instant,
};
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::{
    channel_name, choices,
    robot_model::{self, MAX_ID, ROBOTS},
    scene, shortcuts, Session, Settings, CHANNEL_COUNT, HZ,
};

type Shared = Rc<RefCell<State>>;
struct State {
    run: Option<Session>,
    settings: Settings,
    view: SceneView,
    camera: Camera,
    pending: Option<Settings>,
    closing: bool,
    problem: String,
    version: u64,
    mesh: Vec<[f32; 9]>,
    preview: robot_model::Preview,
    step: u64,
    cursor: u64,
    plot_span: u64,
    review: u64,
    span: f64,
    mcu: bool,
    linux: bool,
    bus: usize,
    inspector: Option<(adw::Window, gtk::DropDown, gtk::Label)>,
    drawn: u32,
    frames: u64,
    mesh_frames: u64,
}
impl State {
    fn new(opts: Settings, iso: bool) -> Self {
        let mut s = State {
            run: None,
            settings: opts.clone(),
            view: SceneView {
                iso,
                ..Default::default()
            },
            camera: Default::default(),
            pending: None,
            closing: false,
            problem: String::new(),
            version: 0,
            mesh: vec![],
            preview: Default::default(),
            step: sweepersim_gui_shared::choices::STEPS[3],
            cursor: u64::MAX,
            plot_span: 5 * HZ as u64,
            review: u64::MAX,
            span: 0.02,
            mcu: true,
            linux: true,
            bus: 2,
            inspector: None,
            drawn: 0,
            frames: 0,
            mesh_frames: 0,
        };
        s.start(opts);
        s
    }
    fn start(&mut self, opts: Settings) {
        self.settings = opts.repeat();
        self.problem.clear();
        self.mesh.clear();
        self.version += 1;
        self.cursor = u64::MAX;
        self.review = u64::MAX;
        self.camera = Camera::default();
        self.preview.reset();
        self.drawn = 0;
        self.view.pan = (0., 0.);
        self.view.zoom = 1.;
        self.view.angle = 0.;
        match Session::start(opts) {
            Ok(e) => {
                match scene::mesh(&e.config.scene, &e.scene) {
                    Ok(mesh) => self.mesh = mesh,
                    Err(_) => self.problem = s::error_mesh_unavailable(),
                }
                self.run = Some(e);
            }
            Err(message) => {
                self.problem = message;
                self.run = None;
            }
        }
    }
    fn restart(&mut self, opts: Settings) {
        if let Some(e) = self.run.as_mut().filter(|e| e.running()) {
            self.pending = Some(opts);
            e.stop();
        } else {
            self.run = None;
            self.start(opts)
        }
    }
    fn play(&mut self) {
        if let Some(e) = self.run.as_mut().filter(|e| e.running()) {
            e.toggle()
        } else {
            self.restart(self.settings.clone())
        }
    }
    fn stop(&mut self) {
        self.pending = None;
        if let Some(e) = &mut self.run {
            e.stop();
        }
    }
    fn advance(&mut self) {
        if let Some(e) = &mut self.run {
            e.advance(self.step);
        }
    }
    fn key(&mut self, k: char) {
        if let Some(e) = &mut self.run {
            e.key(k);
        }
    }
    fn poll(&mut self, dt: f64) {
        if let Some(e) = &mut self.run {
            e.poll();
            e.refresh_view(self.view, self.cursor);
            if self.inspector.is_some() && e.config.power {
                let _ = e.electrical();
            }
            if !e.error.is_empty() {
                self.problem = e.error.clone();
            }
            self.preview.advance(self.camera, e, dt);
        }
        if self.pending.is_some() && !self.run.as_ref().is_some_and(|e| e.running()) {
            let opts = self.pending.take().unwrap();
            self.run = None;
            self.start(opts)
        }
    }
}
fn bx(o: gtk::Orientation, spacing: i32) -> gtk::Box {
    gtk::Box::new(o, spacing)
}
fn pad(w: &impl IsA<gtk::Widget>, n: i32) {
    w.set_margin_start(n);
    w.set_margin_end(n);
    w.set_margin_top(n);
    w.set_margin_bottom(n);
}
fn label(s: &str, style: &str) -> gtk::Label {
    let l = gtk::Label::new(Some(s));
    l.set_xalign(0.);
    if !style.is_empty() {
        l.add_css_class(style);
    }
    l
}
fn flex() -> gtk::Box {
    let b = bx(H, 0);
    b.set_hexpand(true);
    b
}
fn scroll(w: &impl IsA<gtk::Widget>) -> gtk::ScrolledWindow {
    gtk::ScrolledWindow::builder()
        .child(w)
        .hscrollbar_policy(gtk::PolicyType::Automatic)
        .vexpand(true)
        .build()
}
fn button(name: &str, callback: impl Fn() + 'static) -> gtk::Button {
    let b = gtk::Button::with_label(name);
    b.add_css_class("flat");
    b.connect_clicked(move |_| callback());
    b
}
fn action(s: &Shared, name: &str, f: impl Fn(&mut State) + 'static) -> gtk::Button {
    let s = s.clone();
    button(name, move || f(&mut s.borrow_mut()))
}
fn toggle(
    s: &Shared,
    name: &str,
    active: bool,
    callback: impl Fn(&mut State, bool) + 'static,
) -> gtk::ToggleButton {
    let b = gtk::ToggleButton::with_label(name);
    b.set_active(active);
    b.add_css_class("flat");
    let s = s.clone();
    b.connect_toggled(move |b| callback(&mut s.borrow_mut(), b.is_active()));
    b
}
fn check_button(
    s: &Shared,
    name: &str,
    active: bool,
    callback: impl Fn(&mut State, bool) + 'static,
) -> gtk::CheckButton {
    let b = gtk::CheckButton::with_label(name);
    b.set_active(active);
    let s = s.clone();
    b.connect_toggled(move |b| callback(&mut s.borrow_mut(), b.is_active()));
    b
}
/// The borrowed form of a list of lines, as GTK takes it.
fn strs(lines: &[String]) -> Vec<&str> {
    lines.iter().map(String::as_str).collect()
}
fn combo(
    s: &Shared,
    items: &[&str],
    idx: u32,
    f: impl Fn(&mut State, u32) + 'static,
) -> gtk::DropDown {
    let b = gtk::DropDown::from_strings(items);
    b.set_selected(idx);
    let s = s.clone();
    b.connect_selected_notify(move |b| f(&mut s.borrow_mut(), b.selected()));
    b
}
fn slider() -> gtk::Scale {
    let slider = gtk::Scale::with_range(H, 0., 1., 0.0001);
    slider.set_draw_value(false);
    slider.set_hexpand(true);
    slider.set_value(1.);
    slider
}
fn area(
    s: &Shared,
    areas: &mut Vec<gtk::DrawingArea>,
    name: &str,
    f: impl Fn(&State, &Session, &gtk::cairo::Context, f64, f64) + 'static,
) -> gtk::DrawingArea {
    let a = gtk::DrawingArea::builder()
        .hexpand(true)
        .vexpand(true)
        .build();
    a.set_tooltip_text(Some(name));
    a.update_property(&[gtk::accessible::Property::Label(name)]);
    let state = s.clone();
    a.set_draw_func(move |_, c, w, h| {
        let v = state.borrow();
        if let Some(e) = &v.run {
            f(&v, e, c, w as f64, h as f64);
        }
    });
    areas.push(a.clone());
    a
}
fn gl_area(state: &Shared, scene: bool) -> gtk::GLArea {
    let a = gtk::GLArea::builder()
        .has_depth_buffer(true)
        .hexpand(true)
        .vexpand(true)
        .auto_render(false)
        .build();
    // The view's renderer and, in the scene, the one of the robot standing there.
    let renderer = Rc::new(RefCell::new(None::<(Renderer, Option<Renderer>)>));
    let store = renderer.clone();
    a.connect_unrealize(move |a| {
        a.make_current();
        if let Some((mut view, robot)) = store.take() {
            if a.error().is_none() {
                view.release();
                if let Some(mut robot) = robot {
                    robot.release();
                }
            }
        }
    });
    let s = state.clone();
    a.connect_render(move |a, _| {
        let mut st = s.borrow_mut();
        let mut storage = renderer.borrow_mut();
        if storage.is_none() {
            let robot = scene.then(|| Renderer::new(a, false)).transpose();
            match Renderer::new(a, scene).and_then(|view| Ok((view, robot?))) {
                Ok(r) => *storage = Some(r),
                Err(e) => {
                    st.problem = e;
                    return glib::Propagation::Stop;
                }
            }
        }
        let (renderer, robot) = storage.as_mut().unwrap();
        let w = a.width().max(1);
        let h = a.height().max(1);
        if let Some(robot) = robot {
            if let Some(run) = &st.run {
                let size = (w as f64, h as f64);
                match renderer.scene(robot, run, st.version, &st.mesh, st.view, size) {
                    Ok(()) => st.mesh_frames += 1,
                    Err(msg) => st.problem = msg,
                }
            }
        } else {
            let p = st.run.as_ref().map(|e| e.view.motion).unwrap_or_default();
            let live = st.run.as_ref().is_some_and(|e| e.running());
            let seconds = st
                .run
                .as_ref()
                .map_or([0.; 2], |e| st.preview.seconds(st.camera, e));
            match renderer.stage(st.camera, w as f32 / h as f32, &p, live, seconds) {
                Ok(()) => {
                    st.frames += 1;
                    st.drawn = renderer.model.as_ref().unwrap().id;
                }
                Err(msg) => st.problem = msg,
            }
        }
        glib::Propagation::Stop
    });
    a
}
fn gestures(s: &Shared, w: &impl IsA<gtk::Widget>, stage: bool) {
    let drag = gtk::GestureDrag::new();
    let prev = Rc::new(Cell::new((0., 0.)));
    let start = prev.clone();
    drag.connect_drag_begin(move |g, _, _| {
        start.set((0., 0.));
        if let Some(w) = g.widget() {
            w.grab_focus();
        }
    });
    let st = s.clone();
    drag.connect_drag_update(move |_, x, y| {
        let (a, b) = prev.replace((x, y));
        let mut ui = st.borrow_mut();
        if stage {
            ui.camera.orbit(x - a, y - b);
        } else {
            ui.view.pan.0 += x - a;
            ui.view.pan.1 += y - b;
        }
    });
    w.add_controller(drag);
    let wheel = gtk::EventControllerScroll::new(gtk::EventControllerScrollFlags::VERTICAL);
    let st = s.clone();
    wheel.connect_scroll(move |_, _, dy| {
        let mut ui = st.borrow_mut();
        let f = 1.12f64.powf(-dy);
        if stage {
            ui.camera.scale(f)
        } else {
            ui.view.zoom = (ui.view.zoom * f).clamp(0.25, 24.);
        }
        glib::Propagation::Stop
    });
    w.add_controller(wheel);
    w.set_focusable(true);
    if stage {
        let keys = gtk::EventControllerKey::new();
        let s = s.clone();
        keys.connect_key_pressed(move |_, key, _, _| {
            let cam = &mut s.borrow_mut().camera;
            match key {
                gdk::Key::Left => cam.orbit(-12., 0.),
                gdk::Key::Right => cam.orbit(12., 0.),
                gdk::Key::Up => cam.orbit(0., 12.),
                gdk::Key::Down => cam.orbit(0., -12.),
                gdk::Key::plus | gdk::Key::equal => cam.scale(1.25),
                gdk::Key::minus => cam.scale(0.8),
                gdk::Key::Home => cam.preset(0),
                _ => return glib::Propagation::Proceed,
            }
            glib::Propagation::Stop
        });
        w.add_controller(keys);
    }
}
fn console(title: &str) -> (gtk::Box, gtk::TextView, gtk::Label) {
    let panel = bx(V, 5);
    panel.set_hexpand(true);
    panel.add_css_class("card");
    let header = label(title, "heading");
    pad(&header, 8);
    let head = bx(H, 0);
    head.append(&header);
    head.append(&flex());
    let count = label("", "caption");
    pad(&count, 8);
    head.append(&count);
    panel.append(&head);
    let view = gtk::TextView::builder()
        .editable(false)
        .monospace(true)
        .wrap_mode(gtk::WrapMode::WordChar)
        .left_margin(10)
        .right_margin(8)
        .bottom_margin(8)
        .top_margin(5)
        .build();
    view.add_css_class("console");
    panel.append(&gtk::Separator::new(H));
    let sw = scroll(&view);
    sw.set_min_content_height(70);
    panel.append(&sw);
    (panel, view, count)
}
fn update_text(w: &gtk::TextView, text: &str) {
    let b = w.buffer();
    let (a, z) = b.bounds();
    if b.text(&a, &z, false).as_str() != text {
        let bottom = w
            .vadjustment()
            .is_none_or(|a| a.value() + a.page_size() + 24. >= a.upper());
        b.set_text(text);
        if bottom {
            w.scroll_to_iter(&mut b.end_iter(), 0., false, 0., 0.);
        }
    }
}
fn horizontal(child: &impl IsA<gtk::Widget>) -> gtk::ScrolledWindow {
    gtk::ScrolledWindow::builder()
        .child(child)
        .vscrollbar_policy(gtk::PolicyType::Never)
        .hscrollbar_policy(gtk::PolicyType::Automatic)
        .build()
}
fn profile() -> PathBuf {
    PathBuf::from(glib::user_config_dir()).join("sweepersim/board.json")
}
fn parse() -> Result<(Settings, bool, Option<String>), String> {
    let mut args = std::env::args().skip(1);
    let mut cfg = Settings::default_scene();
    let mut iso = false;
    let mut check = None;
    while let Some(key) = args.next() {
        let mut value = || {
            args.next()
                .ok_or_else(|| format!("Missing value for {key}"))
        };
        match key.as_str() {
            "--last-board" => cfg = Settings::load(&profile())?,
            "--isometric" => iso = true,
            "--scene" => cfg.scene = value()?.into(),
            "--s50" => cfg = Settings::native(),
            "--mcu" => cfg.mcu = value()?.into(),
            "--nav" => cfg.nav = value()?.into(),
            "--boot" | "--linux-root" => cfg.boot = value()?.into(),
            "--flash" | "--firmware" => cfg.flash = value()?.into(),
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
                cfg = probe::fixture(mode)?;
            }
            "board" if cfg.board() => (),
            _ => {
                return Err(
                    "Use native, bench, echo or board with a valid board configuration.".into(),
                )
            }
        }
    }
    Ok((cfg, iso, check))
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
    let (cfg, iso, check) = parse().unwrap_or_else(|e| {
        eprintln!("{e}");
        std::process::exit(2)
    });
    let app = adw::Application::builder()
        .application_id("org.iotliberator.SweeperSim")
        .flags(gio::ApplicationFlags::NON_UNIQUE)
        .build();
    app.connect_activate(move |app| window::build(app, cfg.clone(), iso, check.clone()));
    app.run_with_args(&["sweepersim-gtk"])
}
