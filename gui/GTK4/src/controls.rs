// SPDX-License-Identifier: Apache-2.0
use super::*;

// Keep selectors on the same GTK surface as the 3D viewport. No transient
// grab can be stranded when WSLg restores focus to a GLArea.
#[derive(Clone)]
pub struct Choice {
    pub button: gtk::ToggleButton,
    pub panel: gtk::Box,
    pub rows: Vec<gtk::Button>,
}
impl Choice {
    pub fn new(
        names: &[&str],
        selected: usize,
        state: &Shared,
        change: fn(&mut State, usize),
    ) -> Self {
        let b = gtk::ToggleButton::with_label(&format!("{}  ▾", names[selected]));
        b.set_width_request(210);
        let list = bx(V, 0);
        list.set_halign(gtk::Align::Start);
        list.set_valign(gtk::Align::Start);
        list.set_width_request(210);
        list.add_css_class("card");
        list.set_visible(false);
        let mut rows = vec![];
        for (i, name) in names.iter().enumerate() {
            let text = format!("{name}  ▾");
            let weak = b.downgrade();
            let st = state.clone();
            let row = button(name, move || {
                if let Some(b) = weak.upgrade() {
                    b.set_active(false);
                    b.set_label(&text);
                    b.grab_focus();
                }
                change(&mut st.borrow_mut(), i);
            });
            row.set_hexpand(true);
            list.append(&row);
            rows.push(row);
        }
        let panel = list.clone();
        b.connect_toggled(move |b| {
            panel.set_visible(b.is_active());
            if b.is_active() {
                panel.child_focus(gtk::DirectionType::TabForward);
            }
        });
        let key = gtk::EventControllerKey::new();
        let weak = b.downgrade();
        key.connect_key_pressed(move |_, k, _, _| {
            if k == gdk::Key::Escape {
                if let Some(b) = weak.upgrade() {
                    b.set_active(false);
                    b.grab_focus();
                }
                glib::Propagation::Stop
            } else {
                glib::Propagation::Proceed
            }
        });
        list.add_controller(key);
        Self {
            button: b,
            panel: list,
            rows,
        }
    }
    pub fn link(&self, other: &Self) {
        let weak = other.button.downgrade();
        self.button.connect_toggled(move |b| {
            if b.is_active() {
                if let Some(other) = weak.upgrade() {
                    other.set_active(false);
                }
            }
        });
    }
}
pub fn inspector_action(state: &Shared, win: &adw::ApplicationWindow) -> gtk::Button {
    inspector_tab(state, win, 0)
}
pub fn inspector_tab(state: &Shared, win: &adw::ApplicationWindow, tab: u32) -> gtk::Button {
    let weak = win.downgrade();
    let st = state.clone();
    button("Inspect", move || {
        let Some(win) = weak.upgrade() else { return };
        if let Some((w, cat, _)) = &st.borrow().inspector {
            cat.set_selected(tab);
            w.present();
            return;
        }
        let w = adw::Window::builder()
            .transient_for(&win)
            .destroy_with_parent(true)
            .title("Robot inspector")
            .default_width(550)
            .default_height(530)
            .build();
        let outer = bx(V, 0);
        outer.append(&adw::HeaderBar::new());
        let body = bx(V, 12);
        pad(&body, 18);
        let cat = gtk::DropDown::from_strings(&[
            "Chassis and joints",
            "Motors and encoders",
            "IMU and LiDAR",
            "Sensors and contacts",
            "R16 and MCU",
            "Power and compasses",
        ]);
        cat.set_selected(tab);
        let info = label("", "monospace");
        info.set_selectable(true);
        info.set_valign(gtk::Align::Start);
        body.append(&cat);
        body.append(&scroll(&info));
        outer.append(&body);
        w.set_content(Some(&outer));
        let state = Rc::downgrade(&st);
        w.connect_close_request(move |_| {
            if let Some(s) = state.upgrade() {
                s.borrow_mut().inspector = None;
            }
            glib::Propagation::Proceed
        });
        w.present();
        st.borrow_mut().inspector = Some((w, cat, info));
    })
}
pub fn bench(state: &Shared, win: &adw::ApplicationWindow) -> gtk::Box {
    let b = bx(V, 6);
    b.append(&label("STM32 bench", "heading"));
    let r = bx(H, 6);
    r.append(&combo(
        state,
        &["1 tick", "1 µs", "100 µs", "1 ms", "10 ms", "200 ms"],
        3,
        |s, i| s.step = sweepersim_desktop::desktop::STEPS[i as usize],
    ));
    r.append(&action(state, "Step", State::advance));
    b.append(&r);
    for (txt, key) in [
        ("Until version reply", "replies"),
        ("Until IMU read", "dataBytes"),
    ] {
        b.append(&action(state, txt, move |s| {
            if let Some(e) = &mut s.run {
                e.until_next(key == "replies");
            }
        }));
    }
    let forward = gtk::Scale::with_range(H, -300., 300., 10.);
    let turn = gtk::Scale::with_range(H, -1.5, 1.5, 0.05);
    for (name, widget) in [("Forward · mm/s", &forward), ("Turn · rad/s", &turn)] {
        b.append(&label(name, "caption"));
        widget.set_value(0.);
        widget.set_draw_value(true);
        b.append(widget);
    }
    let drive = bx(H, 4);
    for stop in [false, true] {
        let a = forward.clone();
        let v = turn.clone();
        drive.append(&action(
            state,
            if stop { "Brake" } else { "Drive" },
            move |s| {
                if let Some(e) = &mut s.run {
                    if stop {
                        a.set_value(0.);
                        v.set_value(0.);
                    }
                    e.drive(a.value(), v.value(), stop);
                }
            },
        ));
    }
    b.append(&drive);
    let weak = win.downgrade();
    let st = state.clone();
    b.append(&button("Starting pose…", move || {
        let Some(win) = weak.upgrade() else { return };
        let (r, (w, h)) = {
            let mut s = st.borrow_mut();
            let Some(e) = &mut s.run else { return };
            e.pause_for_pose();
            (e.live, e.plan.extent())
        };
        let dlg = adw::AlertDialog::builder()
            .heading("Place on the floor")
            .body("The bench stays paused.")
            .build();
        let x = gtk::SpinButton::with_range(0., w, 0.05);
        let y = gtk::SpinButton::with_range(0., h, 0.05);
        let angle = gtk::SpinButton::with_range(-360., 360., 1.);
        let form = bx(V, 6);
        for (name, field, value) in [
            ("X · m", &x, r.x),
            ("Y · m", &y, r.y),
            ("Heading · °", &angle, r.yaw.to_degrees()),
        ] {
            form.append(&label(name, "caption"));
            field.set_digits(3);
            field.set_value(value);
            form.append(field);
        }
        dlg.set_extra_child(Some(&form));
        dlg.add_response("cancel", "Cancel");
        dlg.add_response("apply", "Place");
        let state = st.clone();
        dlg.connect_response(Some("apply"), move |_, _| {
            if let Some(e) = &mut state.borrow_mut().run {
                e.place(x.value(), y.value(), angle.value().to_radians());
            }
        });
        dlg.present(Some(&win));
    }));
    b
}
fn choose(
    win: &adw::ApplicationWindow,
    title: &str,
    folder: bool,
    save: bool,
    f: impl Fn(PathBuf) + 'static,
) {
    let dlg = gtk::FileDialog::builder().title(title).build();
    let done = move |result: Result<gio::File, glib::Error>| {
        if let Some(path) = result.ok().and_then(|v| v.path()) {
            f(path)
        }
    };
    if folder {
        dlg.select_folder(Some(win), gio::Cancellable::NONE, done)
    } else if save {
        dlg.save(Some(win), gio::Cancellable::NONE, done)
    } else {
        dlg.open(Some(win), gio::Cancellable::NONE, done)
    }
}
/// One row per path of a session, each with a file chooser.
fn path_rows(win: &adw::ApplicationWindow, form: &gtk::Box) -> Vec<(gtk::ListBox, adw::EntryRow)> {
    let mut fields = Vec::new();
    for (i, key) in [
        "Scene JSON",
        "MCU library",
        "Navigation library",
        "STM32 flash",
        "Linux boot directory",
        "Kernel image",
        "New recording (optional)",
    ]
    .iter()
    .enumerate()
    {
        let entry = adw::EntryRow::builder().title(*key).build();
        let w = win.downgrade();
        let dst = entry.downgrade();
        let title = *key;
        let browse = button("Browse", move || {
            if let (Some(win), Some(e)) = (w.upgrade(), dst.upgrade()) {
                choose(&win, title, i == 4, i == 6, move |path| {
                    e.set_text(&path.to_string_lossy())
                })
            }
        });
        entry.add_suffix(&browse);
        let list = gtk::ListBox::new();
        list.add_css_class("boxed-list");
        list.set_selection_mode(gtk::SelectionMode::None);
        list.append(&entry);
        form.append(&list);
        fields.push((list, entry));
    }
    fields
}

/// Shows the rows the selected mode uses.
fn show_mode_rows(
    mode: &gtk::DropDown,
    fields: &Rc<Vec<(gtk::ListBox, adw::EntryRow)>>,
    power: &gtk::CheckButton,
    save_group: &gtk::ListBox,
) {
    let visibility = fields.clone();
    let p = power.clone();
    let save_visible = save_group.clone();
    let update = move |mode: &gtk::DropDown| {
        let m = mode.selected();
        for (i, (w, _)) in visibility.iter().enumerate() {
            w.set_visible(
                i == 0
                    || match m {
                        0 => matches!(i, 1 | 2 | 6),
                        1 => i >= 3,
                        _ => i == 3,
                    },
            );
        }
        p.set_visible(m == 1);
        save_visible.set_visible(m == 1);
        if m == 0 {
            let current = PathBuf::from(visibility[2].1.text().as_str());
            let selected = Settings::suggested_nav(&current);
            if selected != current {
                visibility[2].1.set_text(&selected.to_string_lossy());
            }
            if m == 0 && selected == Settings::native_library() {
                let mcu = PathBuf::from(visibility[1].1.text().as_str());
                if mcu.as_os_str().is_empty() || mcu == sweepersim_desktop::library() {
                    visibility[1].1.set_text(&selected.to_string_lossy());
                }
            }
        }
    };
    update(&mode);
    mode.connect_selected_notify(update);
}

/// The saved board paths: the row that says so, and the buttons that save and
/// remove them.
fn saved_paths(
    win: &adw::ApplicationWindow,
    save_row: &adw::ActionRow,
    hint: &gtk::Label,
    saved: &adw::ActionRow,
    saved_group: &gtk::ListBox,
    cfg: Rc<impl Fn() -> Result<Settings, String> + 'static>,
) {
    let note = hint.clone();
    let present = saved_group.downgrade();
    let save = button("Save paths", move || {
        match cfg().and_then(|cfg| cfg.save(&profile())) {
            Ok(()) => {
                note.set_label("Board paths saved.");
                if let Some(row) = present.upgrade() {
                    row.set_visible(true)
                }
            }
            Err(e) => note.set_label(&e),
        }
    });
    save.set_valign(gtk::Align::Center);
    save.remove_css_class("flat");
    save_row.add_suffix(&save);
    let note = hint.clone();
    let present = saved_group.downgrade();
    let window = win.downgrade();
    let forget = button("Remove…", move || {
        let Some(win) = window.upgrade() else { return };
        let question = adw::AlertDialog::builder()
            .heading("Remove saved board paths?")
            .body("The board files will stay on disk.")
            .build();
        question.add_response("keep", "Keep preset");
        question.add_response("remove", "Remove preset");
        question.set_default_response(Some("keep"));
        question.set_close_response("keep");
        question.set_response_appearance("remove", adw::ResponseAppearance::Destructive);
        let note = note.clone();
        let present = present.clone();
        question.connect_response(Some("remove"), move |_, _| {
            match std::fs::remove_file(profile()) {
                Ok(()) => {
                    note.set_label("Saved paths removed.");
                    if let Some(row) = present.upgrade() {
                        row.set_visible(false)
                    }
                }
                Err(e) => note.set_label(&e.to_string()),
            }
        });
        question.present(Some(&win));
    });
    forget.set_valign(gtk::Align::Center);
    forget.add_css_class("destructive-action");
    saved.add_suffix(&forget);
}

/// The three choices of a session: the house, the robot and what runs on each
/// of its two processors.
#[derive(Clone)]
struct Choices {
    house: gtk::DropDown,
    robot: gtk::DropDown,
    mcu: gtk::DropDown,
    ap: gtk::DropDown,
}

fn three_choices(form: &gtk::Box) -> Choices {
    let houses = sweepersim_desktop::houses();
    let names: Vec<_> = ROBOTS.iter().map(|r| r.app_title).collect();
    let choices = Choices {
        house: gtk::DropDown::from_strings(&[houses[0].0, houses[1].0, "Other scene file"]),
        robot: gtk::DropDown::from_strings(&names),
        mcu: gtk::DropDown::from_strings(&[
            "Native library",
            "Emulated Cortex-M3, from a flash image",
        ]),
        ap: gtk::DropDown::from_strings(&[
            "Native navigation library",
            "Emulated Cortex-A7, from a Linux boot directory",
            "Not simulated (MCU bench)",
        ]),
    };
    for (title, choice) in [
        ("1 · House", &choices.house),
        ("2 · Robot", &choices.robot),
        ("3 · MCU · STM32F103 (Cortex-M3)", &choices.mcu),
        ("Linux processor · Allwinner R16 (Cortex-A7)", &choices.ap),
    ] {
        form.append(&label(title, "heading"));
        form.append(choice);
    }
    choices
}

/// Keeps the choices, the session mode and the scene path consistent.
fn link_choices(choices: &Choices, mode: &gtk::DropDown, scene: &adw::EntryRow) {
    let Choices {
        house,
        robot,
        mcu: mcu_kind,
        ap: ap_kind,
    } = choices;
    // Libraries run both processors; emulation needs an emulated MCU.
    let (ap, m) = (ap_kind.clone(), mode.clone());
    mcu_kind.connect_selected_notify(move |mcu| {
        if mcu.selected() == 0 {
            ap.set_selected(0);
        } else if ap.selected() == 0 {
            ap.set_selected(1);
        }
        m.set_selected(match ap.selected() {
            0 => 0,
            n => n,
        });
    });
    let (mcu, m) = (mcu_kind.clone(), mode.clone());
    ap_kind.connect_selected_notify(move |ap| {
        mcu.set_selected(u32::from(ap.selected() != 0));
        m.set_selected(ap.selected());
    });
    let (mcu, ap) = (mcu_kind.clone(), ap_kind.clone());
    robot.connect_selected_notify(move |robot| {
        let emulation = ROBOTS
            .get(robot.selected() as usize)
            .is_some_and(|r| sweepersim_desktop::emulates(r.name));
        if !emulation {
            mcu.set_selected(0);
            ap.set_selected(0);
        }
        mcu.set_sensitive(emulation);
        ap.set_sensitive(emulation);
    });
    let houses = sweepersim_desktop::houses();
    let entry = scene.clone();
    let paths = houses.clone();
    house.connect_selected_notify(move |house| {
        if let Some((_, path)) = paths.get(house.selected() as usize) {
            entry.set_text(&path.to_string_lossy());
        }
    });
    let house = house.clone();
    scene.connect_changed(move |scene| {
        let found = houses
            .iter()
            .position(|h| h.1 == PathBuf::from(scene.text().as_str()));
        house.set_selected(found.unwrap_or(houses.len()) as u32);
    });
}

fn settings(st: &Shared, win: &adw::ApplicationWindow) {
    let dialog = adw::Dialog::builder()
        .title("Session settings")
        .content_height(650)
        .content_width(660)
        .build();
    let toolbar = adw::ToolbarView::new();
    let bar = adw::HeaderBar::new();
    toolbar.add_top_bar(&bar);
    let form = bx(V, 10);
    pad(&form, 18);
    let mode = gtk::DropDown::from_strings(&[
        "S50 · native MCU + navigation",
        "STM32 + R16 board",
        "STM32 bench",
    ]);
    // `mode` is not shown: the two processor choices drive it.
    let choices = three_choices(&form);
    let save_row = adw::ActionRow::builder()
        .title("Board paths")
        .subtitle("Save these inputs for this account")
        .build();
    let save_group = gtk::ListBox::new();
    save_group.set_selection_mode(gtk::SelectionMode::None);
    save_group.add_css_class("boxed-list");
    save_group.append(&save_row);
    let fields = path_rows(win, &form);
    let power = gtk::CheckButton::with_label("Record power and both compasses · TLM2");
    form.append(&power);
    form.append(&save_group);
    let hint = label("New recordings never overwrite existing files.", "caption");
    hint.set_wrap(true);
    form.append(&hint);
    let fields = Rc::new(fields);
    show_mode_rows(&mode, &fields, &power, &save_group);
    link_choices(&choices, &mode, &fields[0].1);
    let fill = {
        let f = fields.clone();
        let m = mode.clone();
        let p = power.clone();
        let Choices { robot, mcu, ap, .. } = choices.clone();
        Rc::new(move |opts: &Settings| {
            robot.set_selected(opts.robot_index() as u32);
            let (a, b) = if opts.board() {
                (1, 1)
            } else if opts.bench() {
                (1, 2)
            } else {
                (0, 0)
            };
            mcu.set_selected(a);
            ap.set_selected(b);
            m.set_selected(if opts.board() {
                1
            } else if opts.bench() {
                2
            } else {
                0
            });
            p.set_active(opts.power);
            for ((_, e), path) in f.iter().zip([
                &opts.scene,
                &opts.mcu,
                &opts.nav,
                &opts.flash,
                &opts.boot,
                &opts.kernel,
                &opts.record,
            ]) {
                e.set_text(&path.to_string_lossy());
            }
        })
    };
    fill(&st.borrow().settings);
    let get = {
        let mode = mode.clone();
        let robot = choices.robot.clone();
        // Not a field of this form: keep what the command line asked for.
        let map_saving = st.borrow().settings.map_saving;
        Rc::new(move || {
            let path = |i: usize| {
                if fields[i].0.is_visible() {
                    PathBuf::from(fields[i].1.text().trim())
                } else {
                    PathBuf::new()
                }
            };
            let cfg = Settings {
                scene: path(0),
                mcu: path(1),
                nav: path(2),
                flash: path(3),
                boot: path(4),
                kernel: path(5),
                record: path(6),
                power: mode.selected() == 1 && power.is_active(),
                start_at: None,
                map_saving,
                robot: ROBOTS[robot.selected() as usize].id,
            };
            if mode.selected() == 1 {
                cfg.validate_board()?;
            }
            if mode.selected() == 2 && !cfg.flash.is_file() {
                return Err("Select an STM32 image.".to_owned());
            }
            cfg.check()?;
            Ok(cfg)
        })
    };
    let saved = adw::ActionRow::builder()
        .title("Saved board paths")
        .subtitle("Removing the preset keeps your files on disk")
        .build();
    let saved_group = gtk::ListBox::new();
    saved_group.add_css_class("boxed-list");
    saved_group.set_selection_mode(gtk::SelectionMode::None);
    saved_group.append(&saved);
    form.append(&saved_group);
    saved_group.set_visible(profile().is_file());
    let note = hint.clone();
    let load = button("Load", move || match Settings::load(&profile()) {
        Ok(cfg) => {
            fill(&cfg);
            note.set_label("Saved paths loaded. Review them before starting.");
        }
        Err(e) => note.set_label(&e),
    });
    load.set_valign(gtk::Align::Center);
    load.remove_css_class("flat");
    saved.add_suffix(&load);
    saved_paths(win, &save_row, &hint, &saved, &saved_group, get.clone());
    let close = dialog.downgrade();
    bar.pack_start(&button("Cancel", move || {
        if let Some(d) = close.upgrade() {
            d.close();
        }
    }));
    bar.set_show_end_title_buttons(false);
    let d = dialog.downgrade();
    let s = st.clone();
    let apply = button("Start session", move || match get() {
        Ok(opts) => {
            if let Some(d) = d.upgrade() {
                d.close();
            }
            s.borrow_mut().restart(opts)
        }
        Err(e) => hint.set_label(&e),
    });
    apply.remove_css_class("flat");
    apply.add_css_class("suggested-action");
    bar.pack_end(&apply);
    toolbar.set_content(Some(&scroll(&form)));
    dialog.set_child(Some(&toolbar));
    dialog.present(Some(win));
}
pub fn menu(
    app: &adw::Application,
    win: &adw::ApplicationWindow,
    st: &Shared,
    pages: &adw::ViewStack,
    side: &adw::OverlaySplitView,
) -> gtk::MenuButton {
    let menu = gio::Menu::new();
    let main = gtk::MenuButton::builder()
        .icon_name("open-menu-symbolic")
        .tooltip_text("Main menu · F10")
        .menu_model(&menu)
        .build();
    let actions = Actions { app, win, menu };
    session_actions(&actions, st, pages, side);
    export_actions(&actions, st);
    app_actions(&actions, &main);
    main
}

/// The window's actions, their shortcuts and their menu entries.
struct Actions<'a> {
    app: &'a adw::Application,
    win: &'a adw::ApplicationWindow,
    menu: gio::Menu,
}

impl Actions<'_> {
    fn add(&self, name: &str, title: &str, key: &str, f: Box<dyn Fn()>) {
        let Actions { app, win, menu } = self;
        let action = gio::SimpleAction::new(name, None);
        action.connect_activate(move |_, _| f());
        win.add_action(&action);
        let id = format!("win.{name}");
        if !key.is_empty() {
            app.set_accels_for_action(&id, &[key]);
        }
        if !title.is_empty() {
            menu.append(Some(title), Some(&id));
        }
    }
}

/// Views, physical keys, the session and its run.
fn session_actions(
    actions: &Actions,
    st: &Shared,
    pages: &adw::ViewStack,
    side: &adw::OverlaySplitView,
) {
    let win = actions.win;
    for (i, name) in ["sim", "focus", "mechanics"].iter().enumerate() {
        let p = pages.clone();
        let n = *name;
        actions.add(
            name,
            "",
            &format!("<Control>{}", i + 1),
            Box::new(move || p.set_visible_child_name(n)),
        );
    }
    for ch in ['A', 'B', 'C'] {
        let s = st.clone();
        actions.add(
            &format!("key-{ch}"),
            "",
            &format!("<Alt>{ch}"),
            Box::new(move || s.borrow_mut().key(ch)),
        );
    }
    let s = st.clone();
    let w = win.downgrade();
    actions.add(
        "open",
        "Open scene…",
        "<Control>o",
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                let state = s.clone();
                choose(&w, "Open scene", false, false, move |path| {
                    let mut s = state.borrow_mut();
                    let mut cfg = s.settings.clone();
                    cfg.scene = path;
                    s.restart(cfg);
                });
            }
        }),
    );
    let s = st.clone();
    let w = win.downgrade();
    actions.add(
        "settings",
        "Session settings…",
        "<Control>comma",
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                settings(&s, &w)
            }
        }),
    );
    let b = side.clone();
    actions.add(
        "sidebar",
        "Show or hide robot",
        "<Control>i",
        Box::new(move || b.set_show_sidebar(!b.shows_sidebar())),
    );
    let inspector = inspector_action(st, win);
    actions.add(
        "inspect",
        "Robot inspector…",
        "<Control><Shift>i",
        Box::new(move || inspector.emit_clicked()),
    );
    let s = st.clone();
    let w = win.downgrade();
    actions.add(
        "play",
        "",
        "space",
        Box::new(move || {
            if w.upgrade()
                .and_then(|w| gtk::prelude::GtkWindowExt::focus(&w))
                .is_some_and(|f| f.is::<gtk::Text>() || f.is::<gtk::Button>())
            {
                return;
            }
            s.borrow_mut().play()
        }),
    );
    let s = st.clone();
    actions.add("step", "", "F8", Box::new(move || s.borrow_mut().advance()));
    let s = st.clone();
    actions.add(
        "restart",
        "",
        "<Control>r",
        Box::new(move || {
            let mut s = s.borrow_mut();
            let opt = s.settings.clone();
            s.restart(opt)
        }),
    );
    let s = st.clone();
    actions.add(
        "stop",
        "Stop session",
        "<Control>period",
        Box::new(move || s.borrow_mut().stop()),
    );
}

/// The CSV exports.
fn export_actions(actions: &Actions, st: &Shared) {
    let win = actions.win;
    for (name, title, rays) in [
        ("rays", "Export LiDAR CSV…", true),
        ("transfers", "Export transfers CSV…", false),
    ] {
        let state = st.clone();
        let w = win.downgrade();
        actions.add(
            name,
            title,
            "",
            Box::new(move || {
                if let Some(w) = w.upgrade() {
                    let state = state.clone();
                    choose(&w, title, false, true, move |path| {
                        use std::io::Write;
                        let mut s = state.borrow_mut();
                        if let Some(e) = &s.run {
                            let data = e.csv(rays, s.mcu, s.linux, s.review);
                            if let Err(error) = std::fs::File::create_new(path)
                                .and_then(|mut f| f.write_all(data.as_bytes()))
                            {
                                s.problem = error.to_string();
                            }
                        }
                    });
                }
            }),
        );
    }
}

/// The recording viewer, appearance, about, quit, the menu and its shortcuts.
fn app_actions(actions: &Actions, main: &gtk::MenuButton) {
    let win = actions.win;
    let w = win.downgrade();
    actions.add(
        "viewer",
        "Recording viewer…",
        "",
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                let uri = gio::File::for_path(
                    sweepersim_desktop::root().join("tools/telemetry/telemetry-view.html"),
                )
                .uri();
                gtk::UriLauncher::new(&uri).launch(Some(&w), gio::Cancellable::NONE, |_| {});
            }
        }),
    );
    for (name, title, mode) in [
        ("system", "System appearance", adw::ColorScheme::Default),
        ("light", "Light", adw::ColorScheme::ForceLight),
        ("dark", "Dark", adw::ColorScheme::ForceDark),
    ] {
        actions.add(
            name,
            title,
            "",
            Box::new(move || adw::StyleManager::default().set_color_scheme(mode)),
        );
    }
    let w = win.downgrade();
    actions.add(
        "about",
        "About SweeperSim",
        "",
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                adw::AboutDialog::builder()
                    .application_name("SweeperSim")
                    .developer_name("IoT Liberator")
                    .version(env!("CARGO_PKG_VERSION"))
                    .copyright("Copyright © 2026 Răzvan-Corneliu VILT")
                    .license_type(gtk::License::Apache20)
                    .application_icon("org.iotliberator.SweeperSim")
                    .build()
                    .present(Some(&w))
            }
        }),
    );
    let w = win.downgrade();
    actions.add(
        "quit",
        "Quit",
        "<Control>q",
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                w.close()
            }
        }),
    );
    let m = main.downgrade();
    actions.add(
        "menu",
        "",
        "F10",
        Box::new(move || {
            if let Some(b) = m.upgrade() {
                b.popup()
            }
        }),
    );
    let w = win.downgrade();
    actions.add(
        "shortcuts",
        "Keyboard shortcuts",
        "<Control>question",
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                let dialog=adw::AlertDialog::builder().heading("Keyboard shortcuts").body("Space    Run or pause\nF8    Single step\nCtrl + R    Restart\nCtrl + .    Stop\nCtrl + 1 / 2 / 3    Switch view\nCtrl + I    Robot sidebar\nCtrl + Shift + I    Inspector\nAlt + A / B / C    Physical keys\nCtrl + O    Open scene\nCtrl + ,    Session settings\nF10    Main menu").build();
                dialog.add_response("ok", "Close");
                dialog.present(Some(&w))
            }
        }),
    );
}
pub fn scope_button(
    st: &Shared,
    win: &adw::ApplicationWindow,
    name: &'static str,
    laser: bool,
) -> gtk::Button {
    let win = win.downgrade();
    let state = st.clone();
    let window = glib::WeakRef::<adw::Window>::new();
    button(name, move || {
        if let Some(w) = window.upgrade() {
            w.present();
            return;
        }
        let Some(parent) = win.upgrade() else { return };
        let w = adw::Window::builder()
            .transient_for(&parent)
            .destroy_with_parent(true)
            .title(name)
            .default_width(760)
            .default_height(610)
            .build();
        window.set(Some(&w));
        let content = bx(V, 3);
        let bar = adw::HeaderBar::new();
        let modes = if laser {
            &["1 m", "2 m", "4 m", "8 m"][..]
        } else {
            &["Robot map", "Registered map", "LiDAR reference + SLAM"][..]
        };
        let mode = gtk::DropDown::from_strings(modes);
        if laser {
            mode.set_selected(2);
        }
        bar.set_title_widget(Some(&mode));
        content.append(&bar);
        let area = gtk::DrawingArea::builder()
            .hexpand(true)
            .vexpand(true)
            .build();
        let st = state.clone();
        let view = mode.clone();
        area.set_draw_func(move |_, c, width, height| {
            let st = st.borrow();
            let Some(e) = st.run.as_ref() else { return };
            let (w, h) = (width as f64, height as f64);
            if laser {
                draw::laser(c, e, w, h, 2f64.powi(view.selected() as i32));
            } else {
                draw::scene(
                    c,
                    e,
                    Floor {
                        map: view.selected() + 1,
                        rays: false,
                        ..Floor::default()
                    },
                    w,
                    h,
                    false,
                );
            }
        });
        content.append(&area);
        let label = label("", "caption");
        pad(&label, 8);
        content.append(&label);
        w.set_content(Some(&content));
        let a = area.downgrade();
        let st = state.clone();
        glib::timeout_add_local(std::time::Duration::from_millis(100), move || {
            let Some(area) = a.upgrade() else {
                return glib::ControlFlow::Break;
            };
            if area.is_mapped() {
                if let Some(e) = &mut st.borrow_mut().run {
                    if !laser && mode.selected() == 2 {
                        e.request_reference();
                    }
                    label.set_label(&e.scope_summary(laser));
                }
                area.queue_draw();
            }
            glib::ControlFlow::Continue
        });
        w.present();
    })
}
