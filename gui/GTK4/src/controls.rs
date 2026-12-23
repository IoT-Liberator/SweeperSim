// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::cell::{Cell, RefCell};
use sweepersim_desktop::setup::{File, Setup};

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
/// A path the session needs, with its file chooser.
fn path_row(
    win: &adw::ApplicationWindow,
    form: &gtk::Box,
    title: &'static str,
    folder: bool,
    save: bool,
) -> (gtk::ListBox, adw::EntryRow) {
    let entry = adw::EntryRow::builder().title(title).build();
    let w = win.downgrade();
    let dst = entry.downgrade();
    let browse = button("Browse", move || {
        if let (Some(win), Some(e)) = (w.upgrade(), dst.upgrade()) {
            choose(&win, title, folder, save, move |path| {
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
    (list, entry)
}

/// The processors' rows of the session form: one picker for each slot of the
/// chosen robot and the files its choice takes, as `setup` says.
#[derive(Clone)]
struct Processors {
    setup: Rc<RefCell<Option<Setup>>>,
    /// Set while the widgets follow the setup, whose signals mean nothing then.
    updating: Rc<Cell<bool>>,
    note: gtk::Label,
    pickers: [(gtk::Label, gtk::DropDown); 2],
    options: Rc<RefCell<[Vec<String>; 2]>>,
    files: Rc<Vec<(File, gtk::ListBox, adw::EntryRow)>>,
    warning: gtk::Label,
    map_saving: gtk::CheckButton,
    library_board: gtk::CheckButton,
    /// What only a board has.
    board_only: Vec<gtk::Widget>,
}

impl Processors {
    fn new(win: &adw::ApplicationWindow, form: &gtk::Box, board_only: Vec<gtk::Widget>) -> Self {
        let note = label("", "caption");
        note.set_wrap(true);
        form.append(&note);
        let pickers =
            std::array::from_fn(|_| (label("", "heading"), gtk::DropDown::from_strings(&[])));
        let mut files = Vec::new();
        for (i, (title, picker)) in pickers.iter().enumerate() {
            form.append(title);
            form.append(picker);
            let slot: &[File] = if i == 0 {
                &[File::McuLibrary, File::McuImage]
            } else {
                &[
                    File::NavigationLibrary,
                    File::BootDirectory,
                    File::Kernel,
                    File::LinuxImage,
                ]
            };
            for &file in slot {
                let folder = file == File::BootDirectory;
                let (list, entry) = path_row(win, form, file.title(), folder, false);
                files.push((file, list, entry));
            }
        }
        let warning = label("", "warning");
        warning.set_wrap(true);
        form.append(&warning);
        let map_saving = gtk::CheckButton::with_label("Map saving");
        form.append(&map_saving);
        let library_board =
            gtk::CheckButton::with_label("Connect the libraries through the emulated board");
        form.append(&library_board);
        let this = Self {
            setup: Default::default(),
            updating: Default::default(),
            note,
            pickers,
            options: Default::default(),
            files: Rc::new(files),
            warning,
            map_saving,
            library_board,
            board_only,
        };
        for (row, (_, picker)) in this.pickers.iter().enumerate() {
            let p = this.clone();
            picker.connect_selected_notify(move |picker| {
                let option = picker.selected() as usize;
                p.change(|setup| setup.choose(row, option));
            });
        }
        let p = this.clone();
        this.map_saving.connect_toggled(move |check| {
            let on = check.is_active();
            p.change(|setup| setup.map_saving = on);
        });
        let p = this.clone();
        this.library_board.connect_toggled(move |check| {
            let on = check.is_active();
            p.change(|setup| setup.library_board = on);
        });
        for (_, _, entry) in this.files.iter() {
            let p = this.clone();
            entry.connect_changed(move |_| p.change(|_| {}));
        }
        this
    }

    fn change(&self, change: impl FnOnce(&mut Setup)) {
        if self.updating.get() {
            return;
        }
        if let Some(setup) = self.setup.borrow_mut().as_mut() {
            change(setup);
        }
        self.show();
    }

    /// Show the robot at `index` of the list as `cfg` asks for it.
    fn load(&self, index: usize, cfg: &Settings) -> Result<(), String> {
        let robot = sweepersim_desktop::catalog::robot(ROBOTS[index].name)?;
        *self.setup.borrow_mut() = Some(Setup::new(robot, cfg));
        self.updating.set(true);
        for (file, _, entry) in self.files.iter() {
            entry.set_text(&file.of_settings(cfg).to_string_lossy());
        }
        self.updating.set(false);
        self.show();
        Ok(())
    }

    fn path(&self, file: File) -> PathBuf {
        let found = self.files.iter().find(|f| f.0 == file);
        found.map_or_else(PathBuf::new, |f| PathBuf::from(f.2.text().trim()))
    }

    /// Put the rows into `cfg`.
    fn apply(&self, cfg: &mut Settings) {
        if let Some(setup) = self.setup.borrow().as_ref() {
            setup.apply(cfg, |file| self.path(file));
        }
    }

    fn show(&self) {
        let setup = self.setup.borrow();
        let Some(setup) = setup.as_ref() else { return };
        self.updating.set(true);
        let rows = setup.rows();
        self.note.set_label(setup.libraries_only().unwrap_or(""));
        self.note.set_visible(setup.libraries_only().is_some());
        for (i, (title, picker)) in self.pickers.iter().enumerate() {
            let row = rows.get(i);
            title.set_visible(row.is_some());
            picker.set_visible(row.is_some());
            let Some(row) = row else { continue };
            title.set_label(&row.title);
            // A new model only when the lines change, not under a selection.
            if self.options.borrow()[i] != row.options {
                let lines: Vec<&str> = row.options.iter().map(String::as_str).collect();
                picker.set_model(Some(&gtk::StringList::new(&lines)));
                self.options.borrow_mut()[i] = row.options.clone();
            }
            picker.set_selected(row.selected as u32);
            picker.set_sensitive(row.options.len() > 1);
        }
        let mut warning = None;
        for (file, list, entry) in self.files.iter() {
            let shown = rows.iter().any(|row| row.files.contains(file));
            list.set_visible(shown);
            if shown && !entry.text().is_empty() {
                warning = warning.or(setup.warning(*file));
            }
        }
        self.warning.set_label(warning.unwrap_or(""));
        self.warning.set_visible(warning.is_some());
        self.map_saving.set_visible(setup.offers_map_saving());
        self.map_saving.set_active(setup.map_saving);
        self.library_board.set_visible(setup.offers_library_board());
        self.library_board.set_active(setup.library_board);
        let mut cfg = Settings::default();
        setup.apply(&mut cfg, |file| PathBuf::from(file.title()));
        for widget in &self.board_only {
            widget.set_visible(cfg.board());
        }
        // Two libraries without the board: suggest the examples.
        let libraries = rows.iter().all(|row| {
            row.files
                .iter()
                .all(|f| matches!(f, File::McuLibrary | File::NavigationLibrary))
        });
        if libraries && !cfg.board() && rows.len() == 2 {
            self.suggest();
        }
        self.updating.set(false);
    }

    fn suggest(&self) {
        let entry = |file| self.files.iter().find(|f| f.0 == file).map(|f| &f.2);
        let (Some(mcu), Some(nav)) = (entry(File::McuLibrary), entry(File::NavigationLibrary))
        else {
            return;
        };
        let current = self.path(File::NavigationLibrary);
        let selected = Settings::suggested_nav(&current);
        if selected != current {
            nav.set_text(&selected.to_string_lossy());
        }
        if selected == Settings::native_library() {
            let mcu_path = self.path(File::McuLibrary);
            if mcu_path.as_os_str().is_empty() || mcu_path == sweepersim_desktop::library() {
                mcu.set_text(&selected.to_string_lossy());
            }
        }
    }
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

/// The house and the robot; returns their pickers.
fn house_and_robot(form: &gtk::Box) -> (gtk::DropDown, gtk::DropDown) {
    let houses = sweepersim_desktop::houses();
    let names: Vec<_> = ROBOTS.iter().map(|r| r.app_title).collect();
    let house = gtk::DropDown::from_strings(&[houses[0].0, houses[1].0, "Other scene file"]);
    let robot = gtk::DropDown::from_strings(&names);
    for (title, choice) in [("1 · House", &house), ("2 · Robot", &robot)] {
        form.append(&label(title, "heading"));
        form.append(choice);
    }
    (house, robot)
}

/// Keeps the house list and the scene path consistent.
fn link_house(house: &gtk::DropDown, scene: &adw::EntryRow) {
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
    let (house, robot) = house_and_robot(&form);
    let (_, scene) = path_row(win, &form, "Scene JSON", false, false);
    link_house(&house, &scene);
    let save_row = adw::ActionRow::builder()
        .title("Board paths")
        .subtitle("Save these inputs for this account")
        .build();
    let save_group = gtk::ListBox::new();
    save_group.set_selection_mode(gtk::SelectionMode::None);
    save_group.add_css_class("boxed-list");
    save_group.append(&save_row);
    let power = gtk::CheckButton::with_label("Record power and both compasses · TLM2");
    form.append(&label("3 · Processors", "heading"));
    let processors = Processors::new(
        win,
        &form,
        vec![power.clone().upcast(), save_group.clone().upcast()],
    );
    let (_, record) = path_row(win, &form, "New recording (optional)", false, true);
    form.append(&power);
    form.append(&save_group);
    let hint = label("New recordings never overwrite existing files.", "caption");
    hint.set_wrap(true);
    form.append(&hint);
    let fill = {
        let (p, robot, scene, record, power, hint) = (
            processors.clone(),
            robot.clone(),
            scene.clone(),
            record.clone(),
            power.clone(),
            hint.clone(),
        );
        Rc::new(move |opts: &Settings| {
            robot.set_selected(opts.robot_index() as u32);
            scene.set_text(&opts.scene.to_string_lossy());
            record.set_text(&opts.record.to_string_lossy());
            power.set_active(opts.power);
            if let Err(e) = p.load(opts.robot_index(), opts) {
                hint.set_label(&e);
            }
        })
    };
    fill(&st.borrow().settings);
    let (p, note) = (processors.clone(), hint.clone());
    robot.connect_selected_notify(move |robot| {
        let mut cfg = Settings::default();
        p.apply(&mut cfg);
        if let Err(e) = p.load(robot.selected() as usize, &cfg) {
            note.set_label(&e);
        }
    });
    let get = {
        let robot = robot.clone();
        Rc::new(move || {
            let mut cfg = Settings {
                scene: PathBuf::from(scene.text().trim()),
                record: PathBuf::from(record.text().trim()),
                robot: ROBOTS[robot.selected() as usize].id,
                ..Settings::default()
            };
            processors.apply(&mut cfg);
            cfg.power = cfg.board() && power.is_active();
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
