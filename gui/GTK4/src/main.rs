// SPDX-License-Identifier: Apache-2.0
//! Native GTK4 front end. Simulation, telemetry and session state live in Rust outside the toolkit.
mod controls;
mod draw;
mod probe;
mod render;
use adw::prelude::*;
use draw::Floor;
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
use sweepersim_desktop::{
    model::{self, NAMES},
    Session, Settings, CHANNELS, HZ,
};

type Shared = Rc<RefCell<State>>;
struct State {
    run: Option<Session>,
    settings: Settings,
    floor: Floor,
    camera: Camera,
    pending: Option<Settings>,
    closing: bool,
    problem: String,
    version: u64,
    geometry: Vec<[f32; 9]>,
    preview: model::Preview,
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
            floor: Floor {
                iso,
                ..Default::default()
            },
            camera: Default::default(),
            pending: None,
            closing: false,
            problem: String::new(),
            version: 0,
            geometry: vec![],
            preview: Default::default(),
            step: sweepersim_desktop::desktop::STEPS[3],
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
        self.geometry.clear();
        self.version += 1;
        self.cursor = u64::MAX;
        self.review = u64::MAX;
        self.camera = Camera::default();
        self.preview.reset();
        self.drawn = 0;
        self.floor.pan = (0., 0.);
        self.floor.zoom = 1.;
        self.floor.angle = 0.;
        match Session::start(opts) {
            Ok(e) => {
                match model::house(&e.config.scene, &e.plan) {
                    Ok(mesh) => self.geometry = mesh,
                    Err(_) => {
                        self.problem = "Display mesh unavailable. Showing occupancy grid.".into()
                    }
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
            e.refresh_floor(self.floor, self.cursor);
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
fn gl_area(state: &Shared, house: bool) -> gtk::GLArea {
    let a = gtk::GLArea::builder()
        .has_depth_buffer(true)
        .hexpand(true)
        .vexpand(true)
        .auto_render(false)
        .build();
    let renderer = Rc::new(RefCell::new(None::<Renderer>));
    let store = renderer.clone();
    a.connect_unrealize(move |a| {
        a.make_current();
        if let Some(mut r) = store.take() {
            if a.error().is_none() {
                r.release()
            }
        }
    });
    let s = state.clone();
    a.connect_render(move |a, _| {
        let mut st = s.borrow_mut();
        let mut storage = renderer.borrow_mut();
        if storage.is_none() {
            match Renderer::new(a, house) {
                Ok(r) => *storage = Some(r),
                Err(e) => {
                    st.problem = e;
                    return glib::Propagation::Stop;
                }
            }
        }
        let renderer = storage.as_mut().unwrap();
        let w = a.width().max(1);
        let h = a.height().max(1);
        if house {
            if let Some(run) = &st.run {
                let vp = draw::Projection::new(run, st.floor, w as f64, h as f64).matrix();
                renderer.house(
                    st.version,
                    &st.geometry,
                    &run.view.soft[..run.view.triangles],
                    vp,
                );
                st.mesh_frames += 1;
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
            ui.floor.pan.0 += x - a;
            ui.floor.pan.1 += y - b;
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
            ui.floor.zoom = (ui.floor.zoom * f).clamp(0.25, 24.);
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
fn build(app: &adw::Application, opts: Settings, iso: bool, check: Option<String>) {
    let state = Rc::new(RefCell::new(State::new(opts, iso)));
    let win = adw::ApplicationWindow::builder()
        .application(app)
        .title("SweeperSim")
        .default_width(1440)
        .default_height(900)
        .build();
    if check.as_deref() == Some("native") && std::env::var_os("SWEEPERSIM_TEST_DARK").is_some() {
        adw::StyleManager::default().set_color_scheme(adw::ColorScheme::ForceDark)
    }
    let css = gtk::CssProvider::new();
    css.load_from_string(".secondary {color: alpha(@window_fg_color,0.82);} .tile { background-color: alpha(@window_fg_color,0.045); padding: 5px 8px; border-radius: 6px; } .inset { padding: 10px 12px; } .console {font-size:0.88em;} .card togglebutton:checked {background-color:@accent_bg_color;color:@accent_fg_color;} ");
    gtk::style_context_add_provider_for_display(
        &gtk::prelude::WidgetExt::display(&win),
        &css,
        gtk::STYLE_PROVIDER_PRIORITY_APPLICATION,
    );
    let pages = adw::ViewStack::builder()
        .vexpand(true)
        .hexpand(true)
        .hhomogeneous(false)
        .vhomogeneous(false)
        .build();
    let header = adw::HeaderBar::new();
    let switcher = adw::ViewSwitcher::builder()
        .stack(&pages)
        .policy(adw::ViewSwitcherPolicy::Wide)
        .build();
    let mobile = adw::ViewSwitcherBar::builder().stack(&pages).build();
    header.set_title_widget(Some(&switcher));
    let play = action(&state, "▶", State::play);
    let step = action(&state, "Step", State::advance);
    let stop = action(&state, "Stop", State::stop);
    let reset = action(&state, "↻", |s| s.restart(s.settings.clone()));
    play.set_icon_name("media-playback-start-symbolic");
    step.set_icon_name("media-skip-forward-symbolic");
    reset.set_icon_name("view-refresh-symbolic");
    for (b, title) in [
        (&play, "Run or pause · Space"),
        (&step, "Step · F8"),
        (&reset, "Restart · Ctrl+R"),
    ] {
        b.set_tooltip_text(Some(title));
        header.pack_start(b);
    }
    let speed = combo(&state, &["¼×", "½×", "1×", "2×", "4×"], 2, |s, i| {
        if let Some(e) = &mut s.run {
            e.set_speed(i as usize);
        }
    });
    header.pack_start(&speed);
    let root = adw::ToolbarView::new();
    root.add_top_bar(&header);
    root.add_bottom_bar(&mobile);
    let notice = label("", "error");
    notice.set_wrap(true);
    notice.set_visible(false);
    root.add_top_bar(&notice);
    let body = gtk::Paned::builder()
        .orientation(V)
        .wide_handle(true)
        .vexpand(true)
        .start_child(&pages)
        .position(516)
        .resize_end_child(false)
        .build();
    root.set_content(Some(&body));
    let status = label("", "caption");
    status.set_hexpand(true);
    status.set_ellipsize(gtk::pango::EllipsizeMode::End);
    let sync = label("", "caption-heading");
    let foot = bx(H, 10);
    pad(&foot, 8);
    foot.append(&status);
    let clock = label("Modelled time  ·  72 MHz", "caption");
    foot.append(&clock);
    sync.add_css_class("tile");
    root.add_bottom_bar(&foot);
    win.set_content(Some(&root));
    let mut areas = Vec::new();
    let page = |id: &str, title: &str| {
        let b = bx(V, 6);
        pad(&b, 10);
        pages.add_titled_with_icon(
            &b,
            Some(id),
            title,
            match id {
                "sim" => "view-grid-symbolic",
                "focus" => "applications-engineering-symbolic",
                _ => "preferences-system-symbolic",
            },
        );
        b
    };
    let sim = page("sim", "Simulation");
    let canvas = area(
        &state,
        &mut areas,
        "Scene · drag to pan, scroll to zoom",
        |s, e, c, w, h| draw::scene(c, e, s.floor, w, h, !s.geometry.is_empty()),
    );
    gestures(&state, &canvas, false);
    let house = gl_area(&state, true);
    house.set_can_target(false);
    let overlay = gtk::Overlay::builder()
        .child(&house)
        .vexpand(true)
        .hexpand(true)
        .build();
    overlay.add_overlay(&canvas);
    overlay.set_measure_overlay(&canvas, true);
    let hud = label("", "caption");
    hud.set_margin_start(10);
    hud.set_margin_end(10);
    hud.set_margin_top(7);
    hud.set_margin_bottom(7);
    hud.set_max_width_chars(32);
    hud.set_ellipsize(gtk::pango::EllipsizeMode::End);
    let hbox = bx(V, 0);
    hbox.add_css_class("card");
    hbox.append(&hud);
    hbox.set_valign(gtk::Align::Start);
    hbox.set_halign(gtk::Align::Start);
    pad(&hbox, 13);
    overlay.add_overlay(&hbox);
    let scene = bx(V, 0);
    scene.add_css_class("card");
    scene.set_overflow(gtk::Overflow::Hidden);
    let scene_tools = bx(H, 6);
    scene_tools.set_valign(gtk::Align::Start);
    scene_tools.set_halign(gtk::Align::End);
    scene_tools.set_margin_top(13);
    scene_tools.set_margin_end(13);
    let layers = gtk::MenuButton::builder()
        .label("Layers")
        .tooltip_text("Choose map layers")
        .build();
    let popover = gtk::Popover::new();
    let choices = bx(V, 4);
    choices.append(&check_button(&state, "Robot trail", true, |s, v| {
        s.floor.trail = v
    }));
    choices.append(&check_button(&state, "LiDAR rays", true, |s, v| {
        s.floor.rays = v
    }));
    choices.append(&check_button(&state, "Contacts", true, |s, v| {
        s.floor.contacts = v
    }));
    choices.append(&check_button(&state, "Zones", true, |s, v| {
        s.floor.segments = v
    }));
    choices.append(&check_button(&state, "Brush coverage", false, |s, v| {
        s.floor.coverage = v
    }));
    popover.set_child(Some(&choices));
    layers.set_popover(Some(&popover));
    scene_tools.append(&layers);
    let angles = bx(H, 0);
    angles.add_css_class("card");
    let iso_btn = toggle(&state, "Isometric", iso, |s, v| s.floor.iso = v);
    let top = gtk::ToggleButton::with_label("Top");
    top.set_group(Some(&iso_btn));
    top.set_active(!iso);
    for btn in [&iso_btn, &top] {
        btn.add_css_class("flat");
        btn.add_css_class("caption-heading");
        angles.append(btn)
    }
    scene_tools.append(&angles);
    let zoom = bx(H, 0);
    zoom.add_css_class("card");
    let percent = label("100%", "caption");
    percent.add_css_class("numeric");
    let minus = action(&state, "−", |s| {
        s.floor.zoom = (s.floor.zoom * 0.8).max(0.25)
    });
    let plus = action(&state, "+", |s| {
        s.floor.zoom = (s.floor.zoom * 1.25).min(24.)
    });
    let fit = action(&state, "Fit", |s| s.floor.reset());
    fit.set_icon_name("zoom-fit-best-symbolic");
    for (b, t) in [
        (&minus, "Zoom out"),
        (&plus, "Zoom in"),
        (&fit, "Fit scene"),
    ] {
        b.set_tooltip_text(Some(t))
    }
    zoom.append(&minus);
    zoom.append(&percent);
    zoom.append(&plus);
    zoom.append(&fit);
    scene_tools.append(&zoom);
    let options = gtk::MenuButton::builder()
        .icon_name("view-more-symbolic")
        .tooltip_text("Scene options and scopes")
        .build();
    let pop = gtk::Popover::new();
    let extra = bx(V, 5);
    pop.set_child(Some(&extra));
    options.set_popover(Some(&pop));
    let secondary = bx(H, 4);
    secondary.append(&check_button(&state, "Follow robot", false, |s, v| {
        s.floor.follow = v
    }));
    secondary.append(&action(&state, "↶", |s| {
        s.floor.angle += std::f64::consts::FRAC_PI_2
    }));
    secondary.append(&action(&state, "↷", |s| {
        s.floor.angle -= std::f64::consts::FRAC_PI_2
    }));
    extra.append(&secondary);
    scene_tools.append(&options);
    overlay.add_overlay(&scene_tools);
    scene.append(&overlay);
    let details = bx(V, 10);
    details.set_margin_start(10);
    details.set_margin_end(3);
    details.set_margin_bottom(4);
    let robot = bx(V, 2);
    robot.add_css_class("card");
    let row = bx(H, 5);
    pad(&row, 8);
    let title = label("Robot", "heading");
    title.set_hexpand(true);
    row.append(&title);
    row.append(&label("Sensors · SDF", "caption"));
    robot.append(&row);
    robot.append(&gtk::Separator::new(H));
    let twin = area(&state, &mut areas, "Sensor locations", |_, e, c, w, h| {
        draw::twin(c, e, w, h)
    });
    twin.set_content_height(217);
    robot.append(&twin);
    let keys = bx(H, 3);
    pad(&keys, 4);
    keys.append(&label("Physical keys", "caption"));
    let mut key_buttons = vec![];
    for (ch, txt) in [
        ('A', "A   Start / Clean"),
        ('B', "B   Dock"),
        ('C', "C   Spot"),
    ] {
        let b = action(&state, txt, move |s| s.key(ch));
        b.set_tooltip_text(Some(&format!("{txt} · Alt+{ch}")));
        b.remove_css_class("flat");
        b.add_css_class("caption-heading");
        b.set_hexpand(true);
        keys.append(&b);
        key_buttons.push(b);
    }
    robot.append(&gtk::Separator::new(H));
    robot.append(&keys);
    details.append(&robot);
    let telemetry = bx(V, 1);
    telemetry.add_css_class("card");
    let bar = bx(H, 4);
    bar.set_margin_start(10);
    bar.append(&label("Telemetry", "heading"));
    bar.append(&flex());
    let inspector = controls::inspector_tab(&state, &win, 1);
    inspector.set_label("Full inspector  ›");
    inspector.add_css_class("caption-heading");
    inspector.add_css_class("accent");
    bar.append(&inspector);
    telemetry.append(&bar);
    let grid = gtk::Grid::builder()
        .column_homogeneous(true)
        .row_homogeneous(true)
        .column_spacing(5)
        .row_spacing(5)
        .build();
    pad(&grid, 6);
    let mut values = Vec::new();
    for (i, key) in sweepersim_desktop::dashboard::TILES.into_iter().enumerate() {
        let cell = bx(V, 0);
        cell.add_css_class("tile");
        let value = label("—", "monospace");
        value.add_css_class("caption-heading");
        let detail = label("", "caption");
        detail.add_css_class("secondary");
        for l in [&value, &detail] {
            l.set_ellipsize(gtk::pango::EllipsizeMode::End)
        }
        cell.append(&label(key, "caption"));
        cell.append(&value);
        cell.append(&detail);
        grid.attach(&cell, i as i32 % 3, i as i32 / 3, 1, 1);
        values.push((value, detail));
    }
    telemetry.append(&grid);
    details.append(&telemetry);
    let mode = combo(
        &state,
        &[
            "Scene and SLAM",
            "Robot map",
            "Registered map",
            "LiDAR reference + SLAM",
        ],
        0,
        |s, i| s.floor.map = i,
    );
    extra.append(&mode);
    let scopes = bx(H, 6);
    for (name, laser) in [("Map window", false), ("LiDAR scope", true)] {
        let b = controls::scope_button(&state, &win, name, laser);
        b.set_hexpand(true);
        scopes.append(&b);
    }
    extra.append(&scopes);
    let sidebar = adw::OverlaySplitView::builder()
        .content(&scene)
        .sidebar(&scroll(&details))
        .sidebar_position(gtk::PackType::End)
        .min_sidebar_width(430.)
        .max_sidebar_width(440.)
        .sidebar_width_fraction(0.32)
        .build();
    sim.append(&sidebar);

    let focus = page("focus", "MCU Focus");
    let layout = bx(H, 10);
    let left = bx(V, 9);
    left.set_width_request(275);
    let registers = bx(V, 5);
    registers.add_css_class("card");
    registers.add_css_class("inset");
    let cpu = label("Cortex-M3", "heading");
    registers.append(&cpu);
    registers.append(&gtk::Separator::new(H));
    let mut registers_rows = vec![];
    for _ in 0..11 {
        let row = bx(H, 3);
        let key = label("", "caption");
        let val = label("", "caption");
        val.add_css_class("monospace");
        row.append(&key);
        row.append(&flex());
        row.append(&val);
        registers.append(&row);
        registers_rows.push((row, key, val));
    }
    let more = controls::inspector_tab(&state, &win, 4);
    more.set_label("All CPU registers  ›");
    more.add_css_class("accent");
    more.add_css_class("caption-heading");
    more.set_halign(gtk::Align::Start);
    registers.append(&more);
    left.append(&registers);
    let bench = controls::bench(&state, &win);
    left.append(&bench);
    let peripherals = bx(V, 3);
    peripherals.add_css_class("card");
    let cap = label("Peripherals", "heading");
    pad(&cap, 8);
    peripherals.append(&cap);
    let list = gtk::ListBox::new();
    list.add_css_class("boxed-list");
    let mut counts = vec![];
    for name in CHANNELS.iter().skip(1) {
        let h = bx(H, 5);
        pad(&h, 7);
        h.append(&label(name, "caption"));
        h.append(&flex());
        let l = label("", "numeric");
        l.add_css_class("caption");
        h.append(&l);
        list.append(&h);
        counts.push(l);
    }
    list.select_row(list.row_at_index(1).as_ref());
    let st = state.clone();
    list.connect_row_selected(move |_, r| {
        if let Some(r) = r {
            st.borrow_mut().bus = r.index() as usize + 1
        }
    });
    let listscroll = scroll(&list);
    listscroll.set_min_content_height(110);
    peripherals.append(&listscroll);
    left.append(&peripherals);
    let sc = scroll(&left);
    sc.set_min_content_width(289);
    sc.set_hexpand(false);
    layout.append(&sc);
    let wire = area(&state, &mut areas, "MCU signal paths", |s, e, c, w, h| {
        draw::wiring(c, e, w, h, s.bus)
    });
    let diagram = bx(V, 0);
    diagram.add_css_class("card");
    let heading = bx(H, 6);
    pad(&heading, 10);
    heading.append(&label("MCU bench", "heading"));
    heading.append(&flex());
    heading.append(&label("Simulation stays in sync", "caption"));
    diagram.append(&heading);
    diagram.append(&gtk::Separator::new(H));
    diagram.append(&wire);
    layout.append(&diagram);
    let right = bx(V, 7);
    right.set_width_request(330);
    right.set_hexpand(false);
    let detail = bx(V, 6);
    detail.add_css_class("card");
    detail.add_css_class("inset");
    let recent = label("", "monospace");
    recent.add_css_class("caption");
    recent.set_selectable(true);
    recent.set_lines(8);
    detail.append(&label("Latest transfers", "heading"));
    detail.append(&gtk::Separator::new(H));
    detail.append(&recent);
    detail.set_height_request(183);
    right.append(&detail);
    let context = bx(V, 0);
    context.add_css_class("card");
    context.set_overflow(gtk::Overflow::Hidden);
    let open = bx(H, 6);
    open.set_margin_start(10);
    open.append(&label("Physical context", "heading"));
    open.append(&flex());
    let scenes = pages.downgrade();
    let back = button("Open scene  ›", move || {
        if let Some(sc) = scenes.upgrade() {
            sc.set_visible_child_name("sim")
        }
    });
    back.add_css_class("accent");
    back.add_css_class("caption-heading");
    open.append(&back);
    context.append(&open);
    let mini = area(&state, &mut areas, "Room context", |_, e, c, w, h| {
        draw::scene(c, e, Floor::default(), w, h, false)
    });
    mini.set_content_height(135);
    context.append(&mini);
    right.append(&context);
    layout.append(&right);
    focus.append(&layout);
    let mech = page("mechanics", "Mechanics");
    let stack = gtk::Stack::builder()
        .vexpand(true)
        .hhomogeneous(false)
        .vhomogeneous(false)
        .build();
    let stage = gl_area(&state, false);
    stage.set_tooltip_text(Some("Drag to orbit · scroll to zoom · Home to fit"));
    gestures(&state, &stage, true);
    let stage_shell = bx(V, 6);
    stage_shell.append(&stage);
    stack.add_titled(&stage_shell, Some("model"), "3D model");
    let charts = bx(V, 6);
    let chartrow = bx(H, 8);
    let plots = area(&state, &mut areas, "Physics history", |s, e, c, w, h| {
        draw::plots(c, e, w, h, s.cursor, s.plot_span)
    });
    plots.add_css_class("card");
    chartrow.append(&plots);
    let joints = label("", "monospace");
    joints.set_selectable(true);
    pad(&joints, 12);
    let jq = scroll(&joints);
    jq.set_min_content_width(345);
    chartrow.append(&jq);
    charts.append(&chartrow);
    let ch = bx(H, 6);
    ch.append(&combo(
        &state,
        &["0.1 s", "0.5 s", "1 s", "5 s", "15 s", "60 s", "120 s"],
        3,
        |s, i| {
            s.plot_span =
                [100, 500, 1000, 5000, 15000, 60000, 120000][i as usize] * (HZ as u64 / 1000)
        },
    ));
    let seek = slider();
    let st = state.clone();
    seek.connect_value_changed(move |v| {
        let mut s = st.borrow_mut();
        s.cursor = s
            .run
            .as_ref()
            .map_or(u64::MAX, |e| e.history_tick(v.value()));
    });
    ch.append(&seek);
    let sk = seek.clone();
    ch.append(&button("Live", move || sk.set_value(1.)));
    charts.append(&ch);
    stack.add_titled(&charts, Some("plots"), "Physics");
    let tools = bx(H, 8);
    let models = controls::Choice::new(
        &["Follow simulation", NAMES[0], NAMES[1], NAMES[3]],
        0,
        &state,
        |s, i| {
            s.camera.model = [0, 1, 2, 4][i as usize];
            s.camera.plate = false;
            s.preview.reset();
            s.camera.zoom = 1.;
        },
    );
    let subjects = controls::Choice::new(&["Robot", "Robot + dock", "Dock"], 1, &state, |s, i| {
        s.camera.subject = i;
        s.camera.plate = false;
        s.camera.zoom = 1.;
    });
    models.link(&subjects);
    subjects.link(&models);
    tools.append(&models.button);
    tools.append(&subjects.button);
    tools.append(&flex());
    tools.append(&gtk::StackSwitcher::builder().stack(&stack).build());
    mech.append(&tools);
    let under = gtk::Overlay::builder().vexpand(true).child(&stack).build();
    under.add_overlay(&models.panel);
    under.add_overlay(&subjects.panel);
    subjects.panel.set_margin_start(218);
    mech.append(&under);
    let bar = bx(H, 4);
    bar.append(&action(&state, "Top", |s| s.camera.preset(1)));
    bar.append(&action(&state, "Underside", |s| s.camera.preset(2)));
    let subject = subjects.rows[0].clone();
    let st = state.clone();
    let plate = button("Label", move || {
        subject.emit_clicked();
        st.borrow_mut().camera.preset(3);
    });
    bar.append(&plate);
    bar.append(&controls::inspector_action(&state, &win));
    bar.append(&flex());
    let rollers = bx(H, 2);
    rollers.append(&check_button(&state, "Main brush", true, |s, b| {
        s.preview.enabled[0] = b
    }));
    rollers.append(&check_button(&state, "Side", true, |s, b| {
        s.preview.enabled[1] = b
    }));
    rollers.append(&check_button(&state, "0.1×", false, |s, b| {
        s.preview.slow = b
    }));
    bar.append(&rollers);
    bar.append(&action(&state, "−", |s| s.camera.scale(0.8)));
    bar.append(&action(&state, "Fit", |s| s.camera.preset(0)));
    bar.append(&action(&state, "+", |s| s.camera.scale(1.25)));
    stage_shell.append(&bar);
    let caption = label("", "caption");
    stage_shell.append(&caption);
    let (lp, linux, linux_lines) = console("Linux UART0");
    let (mp, stm, stm_lines) = console("STM32 USART1");
    let readonly = label("USART1  ·  Read-only", "caption");
    readonly.add_css_class("secondary");
    pad(&readonly, 12);
    mp.append(&readonly);
    let uart = gtk::Entry::builder()
        .placeholder_text("UART0 command")
        .hexpand(true)
        .max_length(1000)
        .build();
    let st = state.clone();
    uart.connect_activate(move |u| {
        if let Some(e) = &mut st.borrow_mut().run {
            e.uart(&u.text());
            u.set_text("");
        }
    });
    let tx = bx(H, 3);
    pad(&tx, 4);
    tx.append(&uart);
    let ent = uart.clone();
    tx.append(&button("Send", move || ent.emit_activate()));
    lp.append(&tx);
    let logic = bx(V, 3);
    logic.add_css_class("card");
    let logic_header = bx(H, 4);
    let trace = gtk::Stack::builder().vexpand(true).build();
    let analyzer = gtk::StackSwitcher::builder().stack(&trace).build();
    analyzer.add_css_class("caption-heading");
    logic_header.append(&analyzer);
    logic_header.append(&flex());
    logic_header.append(&check_button(&state, "MCU", true, |s, b| s.mcu = b));
    logic_header.append(&check_button(&state, "Linux", true, |s, b| s.linux = b));
    logic_header.append(&combo(
        &state,
        &["1 ms", "5 ms", "20 ms", "100 ms", "1 s", "10 s"],
        2,
        |s, i| s.span = sweepersim_desktop::dashboard::SPANS[i as usize],
    ));
    logic.append(&horizontal(&logic_header));

    let lines = area(&state, &mut areas, "Logic analyzer", |s, e, c, w, h| {
        draw::logic(c, e, w, h, s.review, s.span, s.mcu, s.linux)
    });
    lines.set_content_height(205);
    trace.add_titled(&scroll(&lines), Some("logic"), "Logic analyzer");
    let bytes = gtk::TextView::builder()
        .editable(false)
        .monospace(true)
        .build();
    trace.add_titled(&scroll(&bytes), Some("bytes"), "Bytes");
    logic.append(&trace);
    let trail = bx(H, 2);

    let review = slider();
    let st = state.clone();
    review.connect_value_changed(move |v| {
        let mut s = st.borrow_mut();
        s.review = s
            .run
            .as_ref()
            .map_or(u64::MAX, |e| e.review_tick(v.value()));
    });
    trail.append(&review);
    let cursor = label("", "caption");
    cursor.add_css_class("numeric");
    trail.append(&cursor);
    let rv = review.clone();
    trail.append(&button("Last transfer", move || rv.set_value(1.)));
    logic.append(&trail);
    let wide = gtk::Paned::builder()
        .orientation(H)
        .wide_handle(true)
        .position(800)
        .vexpand(true)
        .build();
    let inner = gtk::Paned::builder()
        .orientation(H)
        .wide_handle(true)
        .position(390)
        .build();
    let bins = [adw::Bin::new(), adw::Bin::new(), adw::Bin::new()];
    inner.set_start_child(Some(&bins[0]));
    inner.set_end_child(Some(&bins[1]));
    wide.set_start_child(Some(&inner));
    wide.set_end_child(Some(&bins[2]));
    let dock = bx(V, 4);
    pad(&dock, 7);
    dock.append(&wide);
    let narrow = gtk::Stack::builder().vexpand(true).build();
    let slots = [adw::Bin::new(), adw::Bin::new(), adw::Bin::new()];
    for (i, key) in ["Linux", "STM32", "Analyzer"].iter().enumerate() {
        narrow.add_titled(&slots[i], Some(key), key);
    }
    let tabs = gtk::StackSwitcher::builder()
        .stack(&narrow)
        .halign(gtk::Align::Center)
        .build();
    dock.append(&tabs);
    dock.append(&narrow);
    body.set_end_child(Some(&dock));
    win.set_size_request(790, 570);
    let breakpoint = adw::Breakpoint::new(adw::BreakpointCondition::new_length(
        adw::BreakpointConditionLengthType::MaxWidth,
        1089.,
        adw::LengthUnit::Px,
    ));
    breakpoint.add_setter(&sidebar, "collapsed", Some(&true.to_value()));
    breakpoint.add_setter(&mobile, "reveal", Some(&true.to_value()));
    breakpoint.add_setter(&switcher, "visible", Some(&false.to_value()));
    win.add_breakpoint(breakpoint);
    let compact = Rc::new(Cell::new(None));
    let widgets = [lp, mp, logic];
    let menu = controls::menu(app, &win, &state, &pages, &sidebar);
    header.pack_end(&menu);
    header.pack_end(&sync);
    let st = state.clone();
    win.connect_close_request(move |_| {
        let mut s = st.borrow_mut();
        if s.run.as_ref().is_some_and(|e| e.running()) {
            s.closing = true;
            s.stop();
            glib::Propagation::Stop
        } else {
            glib::Propagation::Proceed
        }
    });
    if state.borrow().settings.bench() {
        pages.set_visible_child_name("focus");
    }
    let weak = win.downgrade();
    let mut last = Instant::now();
    let mut refresh = last;
    let mut version = 0;
    let mut stamp = None;
    let mdl = models.button.clone();
    let sub = subjects.button.clone();
    let mut probe = check.map(|mode| {
        probe::Probe::new(
            mode,
            models,
            subjects,
            play.clone(),
            key_buttons[0].clone(),
            pages.clone(),
            stop.clone(),
            plate.clone(),
        )
    });
    glib::timeout_add_local(std::time::Duration::from_millis(32), move || {
        let Some(win) = weak.upgrade() else {
            return glib::ControlFlow::Break;
        };
        let now = Instant::now();
        if version != state.borrow().version {
            version = state.borrow().version;
            house.set_visible(!state.borrow().geometry.is_empty());
            stamp = None;
            mdl.set_label("Follow simulation  ▾");
            sub.set_label("Robot + dock  ▾");
            seek.set_value(1.);
            review.set_value(1.);
            if state.borrow().settings.bench() {
                pages.set_visible_child_name("focus");
            }
        }
        let small = win.width() < 1090;
        if compact.replace(Some(small)) != Some(small) {
            sidebar.set_show_sidebar(!small);
            diagram.set_visible(!small);
            sync.set_visible(!small);
            for b in bins.iter().chain(&slots) {
                b.set_child(gtk::Widget::NONE);
            }
            for (i, panel) in widgets.iter().enumerate() {
                (if small { &slots } else { &bins })[i].set_child(Some(panel));
            }
            tabs.set_visible(small);
            wide.set_visible(!small);
            narrow.set_visible(small);
            speed.set_visible(!small);
            reset.set_visible(!small);
            step.set_visible(!small);
        }
        hbox.set_visible(overlay.width() > 860 && state.borrow().floor.map == 0);
        let mech = pages.visible_child_name().as_deref() == Some("mechanics");
        dock.set_visible(!mech);
        if !mech {
            mdl.set_active(false);
            sub.set_active(false);
        }
        {
            let mut s = state.borrow_mut();
            s.poll((now - last).as_secs_f64().min(0.1));
            last = now;
            if s.closing && !s.run.as_ref().is_some_and(|e| e.running()) {
                drop(s);
                win.close();
                return glib::ControlFlow::Break;
            }
            let board = s.settings.board();
            let is_bench = s.settings.bench();
            bench.set_visible(is_bench);
            // Record the MCU's transfers only while something shows them: the
            // dock's analyzer and bytes pages, or the MCU Focus counts.
            let shown = trace.is_mapped() || recent.is_mapped();
            if let Some(e) = &mut s.run {
                e.set_tracing(shown);
            }
            uart.set_sensitive(board);
            speed.set_sensitive(!board);
            step.set_sensitive(!board);
            for b in &key_buttons {
                b.set_sensitive(!is_bench);
            }
            if stage.is_mapped() {
                stage.queue_render();
            }
            if house.is_mapped() {
                let f = s.floor;
                let live = s.run.as_ref().map_or((0, 0), |e| {
                    (
                        if f.follow { e.live.sequence } else { 0 },
                        if e.view.triangles > 0 {
                            e.view.motion.sequence
                        } else {
                            0
                        },
                    )
                });
                let key = (
                    f.zoom,
                    f.pan,
                    f.iso,
                    f.angle,
                    live,
                    house.width(),
                    house.height(),
                    adw::StyleManager::default().is_dark(),
                );
                if stamp != Some(key) {
                    house.queue_render();
                    stamp = Some(key);
                }
            }
            for area in &areas {
                if area.is_mapped() {
                    area.queue_draw();
                }
            }
            if (now - refresh).as_millis() > 120 {
                refresh = now;
                notice.set_label(&s.problem);
                notice.set_visible(!s.problem.is_empty());
                if let Some(e) = &s.run {
                    let phase = e.phase();
                    play.set_icon_name(if e.running() && !e.paused {
                        "media-playback-pause-symbolic"
                    } else {
                        "media-playback-start-symbolic"
                    });
                    status.set_label(&e.status_line());
                    clock.set_label(&format!(
                        "Modelled time  ·  72 MHz     Rapier  ·  {}",
                        e.plan.name.as_deref().unwrap_or("Scene")
                    ));
                    sync.set_label(&e.sync_line());
                    hud.set_label(&e.hud());
                    hud.set_tooltip_text(Some(&e.hud()));
                    percent.set_label(&format!("{:.0}%", s.floor.zoom * 100.));
                    for ((value, detail), (primary, secondary)) in values.iter().zip(e.tiles()) {
                        value.set_label(&primary);
                        value.set_tooltip_text(Some(&primary));
                        detail.set_label(&secondary);
                        detail.set_tooltip_text(Some(&secondary));
                    }
                    twin.update_property(&[gtk::accessible::Property::Label(&e.sensor_summary())]);
                    joints.set_label(&e.report(0, s.cursor));
                    title.set_label(&format!(
                        "{}  ·  {}",
                        NAMES[(e.view.motion.model.clamp(1, 4) - 1) as usize],
                        phase
                    ));
                    cpu.set_label(&format!("{}   ·   {}", e.mode_name(), phase));
                    let data = e.processor();
                    for (i, (row, key, val)) in registers_rows.iter().enumerate() {
                        row.set_visible(i < data.len());
                        if let Some((name, v)) = data.get(i) {
                            key.set_label(name);
                            val.set_label(v);
                        }
                    }
                    for (i, l) in counts.iter().enumerate() {
                        l.set_label(&e.counts[i + 1].to_string());
                    }
                    recent.set_label(&e.transfers(s.bus));
                    let preview = model::Preview::active(s.camera, e);
                    rollers.set_visible(preview && s.camera.subject != 2);
                    plate.set_sensitive(s.drawn == 1 && s.camera.subject != 2);
                    caption.set_label(&format!("{}   ·   {:.0}%   ·   Drag to orbit, scroll to zoom   ·   Brushes estimated from wheel drive",if preview{"Model preview"}else{phase},s.camera.zoom*100.));
                    linux_lines.set_label(&e.console_count(true));
                    stm_lines.set_label(&e.console_count(false));
                    cursor.set_label(&e.cursor_time(s.review));
                    if linux.is_mapped() {
                        update_text(&linux, &e.console(true));
                    }
                    if stm.is_mapped() {
                        update_text(&stm, &e.console(false));
                    }
                    if bytes.is_mapped() {
                        update_text(&bytes, &e.byte_rows(s.review, s.mcu, s.linux));
                    }
                    if let Some((_, sel, l)) = &s.inspector {
                        l.set_label(&e.report(sel.selected(), s.cursor));
                    }
                }
            }
        }
        if let Some(test) = &mut probe {
            test.tick(&state, &win);
        }
        glib::ControlFlow::Continue
    });
    win.present();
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
fn main() -> glib::ExitCode {
    let (cfg, iso, check) = parse().unwrap_or_else(|e| {
        eprintln!("{e}");
        std::process::exit(2)
    });
    let app = adw::Application::builder()
        .application_id("org.iotliberator.SweeperSim")
        .flags(gio::ApplicationFlags::NON_UNIQUE)
        .build();
    app.connect_activate(move |app| build(app, cfg.clone(), iso, check.clone()));
    app.run_with_args(&["sweepersim-gtk"])
}
