// SPDX-License-Identifier: Apache-2.0
//! The main window: its pages and what the timer refreshes in them.
use super::*;
use sweepersim_gui_shared::strings as s;

pub(super) fn build(app: &adw::Application, opts: Settings, iso: bool, check: Option<String>) {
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
    let shell = shell(&state, &win);
    let pages = &shell.pages;
    let mut areas = Vec::new();
    let pane = scene_view(&state, pages, &mut areas, iso);
    let card = robot_card(&state, &mut areas);
    let telemetry = telemetry_card(&state, &win, &card.details);
    scope_controls(&state, &win, &pane.extra);
    let sidebar = adw::OverlaySplitView::builder()
        .content(&pane.card)
        .sidebar(&scroll(&card.details))
        .sidebar_position(gtk::PackType::End)
        .min_sidebar_width(430.)
        .max_sidebar_width(440.)
        .sidebar_width_fraction(0.32)
        .build();
    pane.page.append(&sidebar);

    let focus = focus_page(&state, &win, pages, &mut areas);
    let mech = mechanics_page(&state, &win, pages, &mut areas);
    let consoles = consoles(&state);
    let analyzer = analyzer(&state, &mut areas);
    let dock = dock();
    shell.body.set_end_child(Some(&dock.dock));
    win.set_size_request(790, 570);
    let breakpoint = adw::Breakpoint::new(adw::BreakpointCondition::new_length(
        adw::BreakpointConditionLengthType::MaxWidth,
        1089.,
        adw::LengthUnit::Px,
    ));
    breakpoint.add_setter(&sidebar, "collapsed", Some(&true.to_value()));
    breakpoint.add_setter(&shell.mobile, "reveal", Some(&true.to_value()));
    breakpoint.add_setter(&shell.switcher, "visible", Some(&false.to_value()));
    win.add_breakpoint(breakpoint);
    let menu = controls::menu(app, &win, &state, pages, &sidebar);
    shell.header.pack_end(&menu);
    shell.header.pack_end(&shell.sync);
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
    let ui = Ui {
        shell,
        pane,
        card,
        telemetry,
        sidebar,
        focus,
        mech,
        consoles,
        analyzer,
        dock,
        areas,
    };
    ui.run(state, win, check);
}

/// The widgets the timer reads and refreshes.
struct Ui {
    shell: Shell,
    pane: ScenePane,
    card: RobotCard,
    telemetry: TelemetryCard,
    sidebar: adw::OverlaySplitView,
    focus: Focus,
    mech: Mechanics,
    consoles: Consoles,
    analyzer: Analyzer,
    dock: Dock,
    areas: Vec<gtk::DrawingArea>,
}

impl Ui {
    fn run(self, state: Shared, win: adw::ApplicationWindow, check: Option<String>) {
        let weak = win.downgrade();
        let mut last = Instant::now();
        let mut refresh = last;
        let mut version = 0;
        let mut stamp = None;
        let compact = Cell::new(None);
        let mut probe = check.map(|mode| {
            probe::Probe::new(
                mode,
                self.mech.models.clone(),
                self.mech.subjects.clone(),
                self.shell.play.clone(),
                self.card.key_buttons[0].clone(),
                self.shell.pages.clone(),
                self.shell.stop.clone(),
                self.mech.plate.clone(),
            )
        });
        glib::timeout_add_local(std::time::Duration::from_millis(32), move || {
            let Some(win) = weak.upgrade() else {
                return glib::ControlFlow::Break;
            };
            let now = Instant::now();
            if version != state.borrow().version {
                version = state.borrow().version;
                stamp = None;
                self.new_session(&state);
            }
            self.arrange(&win, &compact);
            {
                let mut s = state.borrow_mut();
                s.poll((now - last).as_secs_f64().min(0.1));
                last = now;
                if s.closing && !s.run.as_ref().is_some_and(|e| e.running()) {
                    drop(s);
                    win.close();
                    return glib::ControlFlow::Break;
                }
                self.enable(&mut s);
                if self.mech.stage.is_mapped() {
                    self.mech.stage.queue_render();
                }
                let area = &self.pane.mesh_area;
                if area.is_mapped() {
                    let key = scene_key(&s, &area);
                    if stamp != Some(key) {
                        area.queue_render();
                        stamp = Some(key);
                    }
                }
                for area in &self.areas {
                    if area.is_mapped() {
                        area.queue_draw();
                    }
                }
                if (now - refresh).as_millis() > 120 {
                    refresh = now;
                    self.refresh(&s);
                }
            }
            if let Some(test) = &mut probe {
                test.tick(&state, &win);
            }
            glib::ControlFlow::Continue
        });
        win.present();
    }

    /// The controls after a session was replaced.
    fn new_session(&self, state: &Shared) {
        let area = &self.pane.mesh_area;
        let (models, subjects) = (&self.mech.models.button, &self.mech.subjects.button);
        let (seek, review) = (&self.mech.seek, &self.analyzer.review);
        let pages = &self.shell.pages;
        area.set_visible(!state.borrow().mesh.is_empty());
        models.set_label(&format!("{}  ▾", s::mech_follow()));
        subjects.set_label(&format!("{}  ▾", s::mech_robot_and_dock()));
        seek.set_value(1.);
        review.set_value(1.);
        if state.borrow().settings.bench() {
            pages.set_visible_child_name("focus");
        }
    }

    /// Wide or narrow layout, and what the visible page needs.
    fn arrange(&self, win: &adw::ApplicationWindow, compact: &Cell<Option<bool>>) {
        let Shell {
            pages,
            sync,
            speed,
            reset,
            step,
            ..
        } = &self.shell;
        let (models, subjects) = (&self.mech.models.button, &self.mech.subjects.button);
        let diagram = &self.focus.diagram;
        let Dock {
            dock,
            wide,
            narrow,
            tabs,
            bins,
            slots,
        } = &self.dock;
        let sidebar = &self.sidebar;
        let widgets = [&self.consoles.lp, &self.consoles.mp, &self.analyzer.logic];
        let small = win.width() < 1090;
        if compact.replace(Some(small)) != Some(small) {
            sidebar.set_show_sidebar(!small);
            diagram.set_visible(!small);
            sync.set_visible(!small);
            for b in bins.iter().chain(slots) {
                b.set_child(gtk::Widget::NONE);
            }
            for (i, panel) in widgets.iter().enumerate() {
                (if small { &slots } else { &bins })[i].set_child(Some(*panel));
            }
            tabs.set_visible(small);
            wide.set_visible(!small);
            narrow.set_visible(small);
            speed.set_visible(!small);
            reset.set_visible(!small);
            step.set_visible(!small);
        }
        let mech = pages.visible_child_name().as_deref() == Some("mechanics");
        dock.set_visible(!mech);
        if !mech {
            models.set_active(false);
            subjects.set_active(false);
        }
    }

    /// Which controls work with this board; the MCU's trace follows what shows it.
    fn enable(&self, s: &mut State) {
        let bench = &self.focus.bench;
        let recent = &self.focus.recent;
        let Analyzer { trace, .. } = &self.analyzer;
        let uart = &self.consoles.uart;
        let Shell { speed, step, .. } = &self.shell;
        let key_buttons = &self.card.key_buttons;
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
        for b in key_buttons {
            b.set_sensitive(!is_bench);
        }
    }

    /// The texts, a few times a second.
    fn refresh(&self, s: &State) {
        let Shell {
            notice,
            play,
            status,
            clock,
            sync,
            ..
        } = &self.shell;
        let ScenePane { percent, .. } = &self.pane;
        let RobotCard { twin, title, .. } = &self.card;
        let values = &self.telemetry.values;
        let Focus {
            cpu,
            registers_rows,
            counts,
            recent,
            ..
        } = &self.focus;
        let Mechanics {
            joints,
            rollers,
            plate,
            caption,
            ..
        } = &self.mech;
        let Consoles {
            linux,
            linux_lines,
            stm,
            stm_lines,
            ..
        } = &self.consoles;
        let Analyzer { bytes, cursor, .. } = &self.analyzer;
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
                "{}     {}  ·  {}",
                s::status_modelled_time("72"),
                s::status_sync_rapier(),
                e.scene.name.as_deref().unwrap_or(&s::menu_scene())
            ));
            sync.set_label(&e.sync_line());
            percent.set_label(&format!("{:.0}%", s.view.zoom * 100.));
            for ((value, detail), (primary, secondary)) in values.iter().zip(e.tiles()) {
                value.set_label(&primary);
                value.set_tooltip_text(Some(&primary));
                detail.set_label(&secondary);
                detail.set_tooltip_text(Some(&secondary));
            }
            twin.set_content_height(
                sweepersim_gui_shared::diagrams::twin_height(&e.geometry) as i32
            );
            twin.update_property(&[gtk::accessible::Property::Label(&e.sensor_summary())]);
            joints.set_label(&e.report(0, s.cursor));
            title.set_label(&format!(
                "{}  ·  {}",
                robot_model::title(e.view.motion.model.clamp(1, MAX_ID)),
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
            let preview = robot_model::Preview::active(s.camera, e);
            rollers.set_visible(preview && s.camera.subject != 2);
            plate.set_sensitive(s.drawn == 1 && s.camera.subject != 2);
            caption.set_label(&format!(
                "{}   ·   {}   ·   {}   ·   {}",
                if preview {
                    s::mech_preview()
                } else {
                    phase.clone()
                },
                s::view_zoom_value((s.camera.zoom * 100.).round() as u64),
                s::view_hint(),
                s::mech_estimated_motion()
            ));
            linux_lines.set_label(&e.console_count(true));
            stm_lines.set_label(&e.console_count(false));
            cursor.set_label(&e.cursor_time(s.review));
            if linux.is_mapped() {
                update_text(linux, &e.console(true));
            }
            if stm.is_mapped() {
                update_text(stm, &e.console(false));
            }
            if bytes.is_mapped() {
                update_text(bytes, &e.byte_rows(s.review, s.mcu, s.linux));
            }
            if let Some((_, sel, l)) = &s.inspector {
                l.set_label(&e.report(sel.selected(), s.cursor));
            }
        }
    }
}

/// What the scene's mesh shows: it is redrawn when this changes.
fn scene_key(s: &State, area: &gtk::GLArea) -> impl PartialEq + Copy {
    // What moves: the robot, its rays and trail, soft bodies and its map.
    let run = s.run.as_ref().map_or((0, 0, 0, 0), |e| {
        (
            e.live.sequence,
            e.view.motion.sequence,
            e.view.map.revision,
            e.view.stats.brush_seconds.to_bits(),
        )
    });
    (
        s.view,
        run,
        area.width(),
        area.height(),
        adw::StyleManager::default().is_dark(),
    )
}

struct Shell {
    pages: adw::ViewStack,
    header: adw::HeaderBar,
    switcher: adw::ViewSwitcher,
    mobile: adw::ViewSwitcherBar,
    play: gtk::Button,
    step: gtk::Button,
    stop: gtk::Button,
    reset: gtk::Button,
    speed: gtk::DropDown,
    notice: gtk::Label,
    body: gtk::Paned,
    status: gtk::Label,
    sync: gtk::Label,
    clock: gtk::Label,
}

/// The header, the page stack and the status bar.
fn shell(state: &Shared, win: &adw::ApplicationWindow) -> Shell {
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
    let play = action(state, "▶", State::play);
    let step = action(state, &s::cmd_step(), State::advance);
    let stop = action(state, &s::cmd_stop(), State::stop);
    let reset = action(state, "↻", |s| s.restart(s.settings.clone()));
    play.set_icon_name("media-playback-start-symbolic");
    step.set_icon_name("media-skip-forward-symbolic");
    reset.set_icon_name("view-refresh-symbolic");
    for (b, title) in [
        (
            &play,
            s::cmd_run_pause_tip(&shortcuts::label(shortcuts::RUN_PAUSE)),
        ),
        (
            &step,
            s::cmd_tip(&s::cmd_step(), &shortcuts::label(shortcuts::STEP)),
        ),
        (
            &reset,
            s::cmd_tip(&s::cmd_reset(), &shortcuts::label(shortcuts::RESTART)),
        ),
    ] {
        b.set_tooltip_text(Some(&title));
        header.pack_start(b);
    }
    let speed = combo(state, &strs(&choices::speed_labels()), 2, |s, i| {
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
    let clock = label(&s::status_modelled_time("72"), "caption");
    foot.append(&clock);
    sync.add_css_class("tile");
    root.add_bottom_bar(&foot);
    win.set_content(Some(&root));
    Shell {
        pages,
        header,
        switcher,
        mobile,
        play,
        step,
        stop,
        reset,
        speed,
        notice,
        body,
        status,
        sync,
        clock,
    }
}

fn page(pages: &adw::ViewStack, id: &str, title: &str) -> gtk::Box {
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
}

struct ScenePane {
    page: gtk::Box,
    mesh_area: gtk::GLArea,
    card: gtk::Box,
    extra: gtk::Box,
    percent: gtk::Label,
}

/// The Simulation page's scene and the controls over it.
fn scene_view(
    state: &Shared,
    pages: &adw::ViewStack,
    areas: &mut Vec<gtk::DrawingArea>,
    iso: bool,
) -> ScenePane {
    let page = page(pages, "sim", &s::screen_simulation());
    let canvas = area(state, areas, &s::scene_hint(), |s, e, c, w, h| {
        // With a mesh under it, the canvas leaves out what the mesh's renderer draws.
        let mut view = s.view;
        view.solid = s.mesh_frames > 0 && !s.mesh.is_empty() && matches!(view.map, 0 | 2);
        draw::scene(c, e, view, w, h, view.solid)
    });
    gestures(state, &canvas, false);
    let mesh_area = gl_area(state, true);
    mesh_area.set_can_target(false);
    let overlay = gtk::Overlay::builder()
        .child(&mesh_area)
        .vexpand(true)
        .hexpand(true)
        .build();
    overlay.add_overlay(&canvas);
    overlay.set_measure_overlay(&canvas, true);
    let scene = bx(V, 0);
    scene.add_css_class("card");
    scene.set_overflow(gtk::Overflow::Hidden);
    let scene_tools = bx(H, 6);
    scene_tools.set_valign(gtk::Align::Start);
    scene_tools.set_halign(gtk::Align::End);
    scene_tools.set_margin_top(13);
    scene_tools.set_margin_end(13);
    let layers = gtk::MenuButton::builder()
        .label(&s::layer_group())
        .tooltip_text(&s::layer_choose())
        .build();
    let popover = gtk::Popover::new();
    let choices = bx(V, 4);
    choices.append(&check_button(
        state,
        &s::layer_trail_long(),
        true,
        |s, v| s.view.trail = v,
    ));
    choices.append(&check_button(state, &s::layer_lidar(), true, |s, v| {
        s.view.rays = v
    }));
    choices.append(&check_button(state, &s::layer_contacts(), true, |s, v| {
        s.view.contacts = v
    }));
    choices.append(&check_button(state, &s::layer_zones(), true, |s, v| {
        s.view.segments = v
    }));
    choices.append(&check_button(state, &s::layer_brush(), false, |s, v| {
        s.view.coverage = v
    }));
    popover.set_child(Some(&choices));
    layers.set_popover(Some(&popover));
    scene_tools.append(&layers);
    let angles = bx(H, 0);
    angles.add_css_class("card");
    let iso_btn = toggle(state, &s::view_iso(), iso, |s, v| s.view.iso = v);
    let top = gtk::ToggleButton::with_label(&s::view_top());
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
    let minus = action(state, "−", |s| {
        s.view.zoom = (s.view.zoom * 0.8).max(0.25)
    });
    let plus = action(state, "+", |s| s.view.zoom = (s.view.zoom * 1.25).min(24.));
    let fit = action(state, &s::view_fit_short(), |s| s.view.reset());
    fit.set_icon_name("zoom-fit-best-symbolic");
    for (b, t) in [
        (&minus, &s::view_zoom_out()),
        (&plus, &s::view_zoom_in()),
        (&fit, &s::view_fit()),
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
        .tooltip_text(&s::view_options())
        .build();
    let pop = gtk::Popover::new();
    let extra = bx(V, 5);
    pop.set_child(Some(&extra));
    options.set_popover(Some(&pop));
    let secondary = bx(H, 4);
    secondary.append(&check_button(state, &s::view_follow(), false, |s, v| {
        s.view.follow = v
    }));
    secondary.append(&action(state, "↶", |s| {
        s.view.angle += std::f64::consts::FRAC_PI_2
    }));
    secondary.append(&action(state, "↷", |s| {
        s.view.angle -= std::f64::consts::FRAC_PI_2
    }));
    extra.append(&secondary);
    scene_tools.append(&options);
    overlay.add_overlay(&scene_tools);
    scene.append(&overlay);
    ScenePane {
        page,
        mesh_area,
        card: scene,
        extra,
        percent,
    }
}

struct RobotCard {
    details: gtk::Box,
    twin: gtk::DrawingArea,
    title: gtk::Label,
    key_buttons: Vec<gtk::Button>,
}

/// The sidebar's column, with the robot and its physical keys.
fn robot_card(state: &Shared, areas: &mut Vec<gtk::DrawingArea>) -> RobotCard {
    let details = bx(V, 10);
    details.set_margin_start(10);
    details.set_margin_end(3);
    details.set_margin_bottom(4);
    let robot = bx(V, 2);
    robot.add_css_class("card");
    let row = bx(H, 5);
    pad(&row, 8);
    let title = label(&s::robot_title(), "heading");
    title.set_hexpand(true);
    row.append(&title);
    row.append(&label(&s::robot_sensors_from(), "caption"));
    robot.append(&row);
    robot.append(&gtk::Separator::new(H));
    let twin = area(state, areas, &s::robot_sensor_area(), |_, e, c, w, h| {
        draw::twin(c, e, w, h)
    });
    twin.set_content_height(217);
    robot.append(&twin);
    let keys = bx(H, 3);
    pad(&keys, 4);
    keys.append(&label(&s::shortcut_physical_keys(), "caption"));
    let mut key_buttons = vec![];
    for (ch, txt, key) in [
        (
            'A',
            format!("A   {}", s::keys_start()),
            shortcuts::PANEL_KEY_A,
        ),
        (
            'B',
            format!("B   {}", s::keys_dock()),
            shortcuts::PANEL_KEY_B,
        ),
        (
            'C',
            format!("C   {}", s::keys_spot()),
            shortcuts::PANEL_KEY_C,
        ),
    ] {
        let b = action(state, &txt, move |s| s.key(ch));
        b.set_tooltip_text(Some(&format!("{txt} · {}", shortcuts::label(key))));
        b.remove_css_class("flat");
        b.add_css_class("caption-heading");
        b.set_hexpand(true);
        keys.append(&b);
        key_buttons.push(b);
    }
    robot.append(&gtk::Separator::new(H));
    robot.append(&keys);
    details.append(&robot);
    RobotCard {
        details,
        twin,
        title,
        key_buttons,
    }
}

struct TelemetryCard {
    values: Vec<(gtk::Label, gtk::Label)>,
}

fn telemetry_card(
    state: &Shared,
    win: &adw::ApplicationWindow,
    details: &gtk::Box,
) -> TelemetryCard {
    let telemetry = bx(V, 1);
    telemetry.add_css_class("card");
    let bar = bx(H, 4);
    bar.set_margin_start(10);
    bar.append(&label(&s::telemetry_title(), "heading"));
    bar.append(&flex());
    let inspector = controls::inspector_tab(state, win, 1);
    inspector.set_label(&format!("{}  ›", s::inspector_full()));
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
    for (i, key) in sweepersim_gui_shared::readouts::tile_titles()
        .into_iter()
        .enumerate()
    {
        let cell = bx(V, 0);
        cell.add_css_class("tile");
        let value = label("—", "monospace");
        value.add_css_class("caption-heading");
        let detail = label("", "caption");
        detail.add_css_class("secondary");
        for l in [&value, &detail] {
            l.set_ellipsize(gtk::pango::EllipsizeMode::End)
        }
        cell.append(&label(&key, "caption"));
        cell.append(&value);
        cell.append(&detail);
        grid.attach(&cell, i as i32 % 3, i as i32 / 3, 1, 1);
        values.push((value, detail));
    }
    telemetry.append(&grid);
    details.append(&telemetry);
    TelemetryCard { values }
}

/// The map choice and the scope windows, in the scene's options.
fn scope_controls(state: &Shared, win: &adw::ApplicationWindow, extra: &gtk::Box) {
    let mode = combo(
        state,
        &[
            &s::map_scene_and_slam(),
            &s::map_title(),
            &s::map_registered(),
            &s::map_reference_slam(),
        ],
        0,
        |s, i| s.view.map = i,
    );
    extra.append(&mode);
    let scopes = bx(H, 6);
    for (name, laser) in [(&s::map_window(), false), (&s::map_scope(), true)] {
        let b = controls::scope_button(state, win, &name, laser);
        b.set_hexpand(true);
        scopes.append(&b);
    }
    extra.append(&scopes);
}

struct Focus {
    cpu: gtk::Label,
    registers_rows: Vec<(gtk::Box, gtk::Label, gtk::Label)>,
    bench: gtk::Box,
    counts: Vec<gtk::Label>,
    diagram: gtk::Box,
    recent: gtk::Label,
}

/// The MCU Focus page.
fn focus_page(
    state: &Shared,
    win: &adw::ApplicationWindow,
    pages: &adw::ViewStack,
    areas: &mut Vec<gtk::DrawingArea>,
) -> Focus {
    let focus = page(pages, "focus", &s::screen_mcu_focus());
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
    let more = controls::inspector_tab(state, win, 4);
    more.set_label(&format!("{}  ›", s::mcu_all_registers()));
    more.add_css_class("accent");
    more.add_css_class("caption-heading");
    more.set_halign(gtk::Align::Start);
    registers.append(&more);
    left.append(&registers);
    let bench = controls::bench(state, win);
    left.append(&bench);
    let peripherals = bx(V, 3);
    peripherals.add_css_class("card");
    let cap = label(&s::mcu_peripherals(), "heading");
    pad(&cap, 8);
    peripherals.append(&cap);
    let list = gtk::ListBox::new();
    list.add_css_class("boxed-list");
    let mut counts = vec![];
    for channel in 1..CHANNEL_COUNT {
        let h = bx(H, 5);
        pad(&h, 7);
        h.append(&label(&channel_name(channel), "caption"));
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
    let wire = area(
        state,
        areas,
        &s::mcu_node_signal_paths(),
        |s, e, c, w, h| draw::wiring(c, e, w, h, s.bus),
    );
    let diagram = bx(V, 0);
    diagram.add_css_class("card");
    let heading = bx(H, 6);
    pad(&heading, 10);
    heading.append(&label(&s::bench_title(), "heading"));
    heading.append(&flex());
    heading.append(&label(&s::status_sync_ok(), "caption"));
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
    detail.append(&label(&s::mcu_latest_title(), "heading"));
    detail.append(&gtk::Separator::new(H));
    detail.append(&recent);
    detail.set_height_request(183);
    right.append(&detail);
    let context = bx(V, 0);
    context.add_css_class("card");
    context.set_overflow(gtk::Overflow::Hidden);
    let open = bx(H, 6);
    open.set_margin_start(10);
    open.append(&label(&s::mcu_physical_context(), "heading"));
    open.append(&flex());
    let scenes = pages.downgrade();
    let back = button(&format!("{}  ›", s::mcu_open_scene()), move || {
        if let Some(sc) = scenes.upgrade() {
            sc.set_visible_child_name("sim")
        }
    });
    back.add_css_class("accent");
    back.add_css_class("caption-heading");
    open.append(&back);
    context.append(&open);
    let mini = area(state, areas, &s::mcu_room_context(), |_, e, c, w, h| {
        draw::scene(c, e, SceneView::default(), w, h, false)
    });
    mini.set_content_height(135);
    context.append(&mini);
    right.append(&context);
    layout.append(&right);
    focus.append(&layout);
    Focus {
        cpu,
        registers_rows,
        bench,
        counts,
        diagram,
        recent,
    }
}

struct Mechanics {
    stage: gtk::GLArea,
    joints: gtk::Label,
    seek: gtk::Scale,
    models: controls::Choice,
    subjects: controls::Choice,
    plate: gtk::Button,
    rollers: gtk::Box,
    caption: gtk::Label,
}

/// The Mechanics page: the 3D model and the physics history.
fn mechanics_page(
    state: &Shared,
    win: &adw::ApplicationWindow,
    pages: &adw::ViewStack,
    areas: &mut Vec<gtk::DrawingArea>,
) -> Mechanics {
    let mech = page(pages, "mechanics", &s::screen_mechanics());
    let stack = gtk::Stack::builder()
        .vexpand(true)
        .hhomogeneous(false)
        .vhomogeneous(false)
        .build();
    let stage = gl_area(state, false);
    stage.set_tooltip_text(Some(&s::view_hint_fit()));
    gestures(state, &stage, true);
    let stage_shell = bx(V, 6);
    stage_shell.append(&stage);
    stack.add_titled(&stage_shell, Some("model"), "3D model");
    let charts = bx(V, 6);
    let chartrow = bx(H, 8);
    let history = area(state, areas, &s::physics_history(), |s, e, c, w, h| {
        draw::history(c, e, w, h, s.cursor, s.plot_span)
    });
    history.add_css_class("card");
    chartrow.append(&history);
    let joints = label("", "monospace");
    joints.set_selectable(true);
    pad(&joints, 12);
    let jq = scroll(&joints);
    jq.set_min_content_width(345);
    chartrow.append(&jq);
    charts.append(&chartrow);
    let ch = bx(H, 6);
    ch.append(&combo(
        state,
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
    ch.append(&button(&s::mech_live(), move || sk.set_value(1.)));
    charts.append(&ch);
    stack.add_titled(&charts, Some("plots"), &s::screen_physics());
    let tools = bx(H, 8);
    let models = controls::Choice::new(
        &std::iter::once(s::mech_follow().as_str())
            .chain(ROBOTS.iter().map(|r| r.title))
            .collect::<Vec<_>>(),
        0,
        state,
        |s, i| {
            s.camera.model = std::iter::once(0)
                .chain(ROBOTS.iter().map(|r| r.id))
                .nth(i)
                .unwrap_or(0);
            s.camera.plate = false;
            s.preview.reset();
            s.camera.zoom = 1.;
        },
    );
    let subjects = controls::Choice::new(
        &[
            &s::robot_title(),
            &s::mech_robot_and_dock(),
            &s::mech_dock(),
        ],
        1,
        state,
        |s, i| {
            s.camera.subject = i;
            s.camera.plate = false;
            s.camera.zoom = 1.;
        },
    );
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
    bar.append(&action(state, &s::view_top(), |s| s.camera.preset(1)));
    bar.append(&action(state, &s::mech_underside(), |s| s.camera.preset(2)));
    let subject = subjects.rows[0].clone();
    let st = state.clone();
    let plate = button(&s::mech_label(), move || {
        subject.emit_clicked();
        st.borrow_mut().camera.preset(3);
    });
    bar.append(&plate);
    bar.append(&controls::inspector_action(state, win));
    bar.append(&flex());
    let rollers = bx(H, 2);
    rollers.append(&check_button(
        state,
        &s::layer_main_brush(),
        true,
        |s, b| s.preview.enabled[0] = b,
    ));
    rollers.append(&check_button(state, &s::mech_side(), true, |s, b| {
        s.preview.enabled[1] = b
    }));
    rollers.append(&check_button(state, "0.1×", false, |s, b| {
        s.preview.slow = b
    }));
    bar.append(&rollers);
    bar.append(&action(state, "−", |s| s.camera.scale(0.8)));
    bar.append(&action(state, &s::view_fit_short(), |s| s.camera.preset(0)));
    bar.append(&action(state, "+", |s| s.camera.scale(1.25)));
    stage_shell.append(&bar);
    let caption = label("", "caption");
    stage_shell.append(&caption);
    Mechanics {
        stage,
        joints,
        seek,
        models,
        subjects,
        plate,
        rollers,
        caption,
    }
}

struct Consoles {
    lp: gtk::Box,
    linux: gtk::TextView,
    linux_lines: gtk::Label,
    mp: gtk::Box,
    stm: gtk::TextView,
    stm_lines: gtk::Label,
    uart: gtk::Entry,
}

/// The two serial consoles.
fn consoles(state: &Shared) -> Consoles {
    let (lp, linux, linux_lines) = console(&s::panel_linux_console());
    let (mp, stm, stm_lines) = console(&s::panel_mcu_console());
    let readonly = label(&s::panel_readonly("USART1"), "caption");
    readonly.add_css_class("secondary");
    pad(&readonly, 12);
    mp.append(&readonly);
    let uart = gtk::Entry::builder()
        .placeholder_text(&s::console_command())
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
    tx.append(&button(&s::console_send(), move || ent.emit_activate()));
    lp.append(&tx);
    Consoles {
        lp,
        linux,
        linux_lines,
        mp,
        stm,
        stm_lines,
        uart,
    }
}

struct Analyzer {
    logic: gtk::Box,
    trace: gtk::Stack,
    bytes: gtk::TextView,
    review: gtk::Scale,
    cursor: gtk::Label,
}

/// The logic analyzer and the bytes it recorded.
fn analyzer(state: &Shared, areas: &mut Vec<gtk::DrawingArea>) -> Analyzer {
    let logic = bx(V, 3);
    logic.add_css_class("card");
    let logic_header = bx(H, 4);
    let trace = gtk::Stack::builder().vexpand(true).build();
    let analyzer = gtk::StackSwitcher::builder().stack(&trace).build();
    analyzer.add_css_class("caption-heading");
    logic_header.append(&analyzer);
    logic_header.append(&flex());
    logic_header.append(&check_button(state, "MCU", true, |s, b| s.mcu = b));
    logic_header.append(&check_button(state, &s::term_linux_cpu(), true, |s, b| {
        s.linux = b
    }));
    logic_header.append(&combo(state, &strs(&choices::span_labels()), 2, |s, i| {
        s.span = choices::span(i as usize)
    }));
    logic.append(&horizontal(&logic_header));

    let lines = area(state, areas, &s::analyzer_title(), |s, e, c, w, h| {
        draw::logic(c, e, w, h, s.review, s.span, s.mcu, s.linux)
    });
    lines.set_content_height(205);
    trace.add_titled(&scroll(&lines), Some("logic"), &s::analyzer_title());
    let bytes = gtk::TextView::builder()
        .editable(false)
        .monospace(true)
        .build();
    trace.add_titled(&scroll(&bytes), Some("bytes"), &s::analyzer_bytes());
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
    trail.append(&button(&s::analyzer_latest(), move || rv.set_value(1.)));
    logic.append(&trail);
    Analyzer {
        logic,
        trace,
        bytes,
        review,
        cursor,
    }
}

struct Dock {
    dock: gtk::Box,
    wide: gtk::Paned,
    narrow: gtk::Stack,
    tabs: gtk::StackSwitcher,
    bins: [adw::Bin; 3],
    slots: [adw::Bin; 3],
}

/// The bottom dock: three panes side by side, or tabs when narrow.
fn dock() -> Dock {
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
    for (i, (id, title)) in [
        ("linux", s::term_linux_cpu()),
        ("mcu", s::term_mcu()),
        ("analyzer", s::panel_analyzer()),
    ]
    .into_iter()
    .enumerate()
    {
        narrow.add_titled(&slots[i], Some(id), &title);
    }
    let tabs = gtk::StackSwitcher::builder()
        .stack(&narrow)
        .halign(gtk::Align::Center)
        .build();
    dock.append(&tabs);
    dock.append(&narrow);
    Dock {
        dock,
        wide,
        narrow,
        tabs,
        bins,
        slots,
    }
}
