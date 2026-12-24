// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::cell::{Cell, RefCell};
use sweepersim_gui_shared::setup::{Change, File, Setup};
use sweepersim_gui_shared::strings as s;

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
    button(&s::menu_inspect(), move || {
        let Some(win) = weak.upgrade() else { return };
        if let Some((w, cat, _)) = &st.borrow().inspector {
            cat.set_selected(tab);
            w.present();
            return;
        }
        let w = adw::Window::builder()
            .transient_for(&win)
            .destroy_with_parent(true)
            .title(&s::inspector_title())
            .default_width(550)
            .default_height(530)
            .build();
        let outer = bx(V, 0);
        outer.append(&adw::HeaderBar::new());
        let body = bx(V, 12);
        pad(&body, 18);
        let cat = gtk::DropDown::from_strings(&[
            &s::inspector_page_chassis(),
            &s::inspector_page_motors(),
            &s::inspector_page_imu(),
            &s::inspector_page_sensors(),
            &s::inspector_page_processors(),
            &s::inspector_page_power(),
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
    b.append(&label(&s::bench_title(), "heading"));
    let r = bx(H, 6);
    r.append(&combo(state, &strs(&choices::step_labels()), 3, |s, i| {
        s.step = choices::STEPS[i as usize]
    }));
    r.append(&action(state, &s::cmd_step(), State::advance));
    b.append(&r);
    for (txt, key) in [
        (s::bench_waiting_reply(), "replies"),
        (s::bench_waiting_imu(), "dataBytes"),
    ] {
        b.append(&action(state, &txt, move |s| {
            if let Some(e) = &mut s.run {
                e.until_next(key == "replies");
            }
        }));
    }
    let forward = gtk::Scale::with_range(H, -300., 300., 10.);
    let turn = gtk::Scale::with_range(H, -1.5, 1.5, 0.05);
    for (name, widget) in [
        (s::bench_forward_unit(), &forward),
        (s::bench_turn_unit(), &turn),
    ] {
        b.append(&label(&name, "caption"));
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
            &if stop {
                s::bench_brake()
            } else {
                s::bench_drive()
            },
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
    b.append(&button(&s::bench_pose(), move || {
        let Some(win) = weak.upgrade() else { return };
        let (r, (w, h)) = {
            let mut s = st.borrow_mut();
            let Some(e) = &mut s.run else { return };
            e.pause_for_pose();
            (e.live, e.scene.extent())
        };
        let dlg = adw::AlertDialog::builder()
            .heading(&s::bench_place_title())
            .body(&s::bench_paused())
            .build();
        let x = gtk::SpinButton::with_range(0., w, 0.05);
        let y = gtk::SpinButton::with_range(0., h, 0.05);
        let angle = gtk::SpinButton::with_range(-360., 360., 1.);
        let form = bx(V, 6);
        for (name, field, value) in [
            (s::bench_x(), &x, r.x),
            (s::bench_y(), &y, r.y),
            (s::bench_heading(), &angle, r.yaw.to_degrees()),
        ] {
            form.append(&label(&name, "caption"));
            field.set_digits(3);
            field.set_value(value);
            form.append(field);
        }
        dlg.set_extra_child(Some(&form));
        dlg.add_response("cancel", &s::btn_cancel());
        dlg.add_response("apply", &s::bench_place());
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
    title: &str,
    folder: bool,
    save: bool,
) -> (gtk::ListBox, adw::EntryRow) {
    let entry = adw::EntryRow::builder().title(title).build();
    let title = title.to_owned();
    let w = win.downgrade();
    let dst = entry.downgrade();
    let browse = button(&s::btn_browse_short(), move || {
        if let (Some(win), Some(e)) = (w.upgrade(), dst.upgrade()) {
            choose(&win, &title, folder, save, move |path| {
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

/// Show `lines` with `selected` chosen; a new model only when the lines change,
/// not under a selection.
fn set_lines(picker: &gtk::DropDown, drawn: &mut Vec<String>, lines: Vec<String>, selected: usize) {
    if *drawn != lines {
        let model: Vec<&str> = lines.iter().map(String::as_str).collect();
        picker.set_model(Some(&gtk::StringList::new(&model)));
        *drawn = lines;
    }
    picker.set_selected(selected as u32);
}

/// The robot and processors of the session form: the robot list, one picker for
/// each slot and the files its choice takes, as `setup` says.
#[derive(Clone)]
struct Processors {
    setup: Rc<RefCell<Option<Setup>>>,
    /// Set while the widgets follow the setup, whose signals mean nothing then.
    updating: Rc<Cell<bool>>,
    robot: gtk::DropDown,
    note: gtk::Label,
    pickers: [(gtk::Label, gtk::DropDown); 2],
    /// The lines last drawn: of the two processors, then of the robot list.
    drawn: Rc<RefCell<[Vec<String>; 3]>>,
    /// Where the engine's refusal of a robot goes.
    hint: gtk::Label,
    files: Rc<Vec<(File, gtk::ListBox, adw::EntryRow)>>,
    warning: gtk::Label,
    map_saving: gtk::CheckButton,
    library_board: gtk::CheckButton,
    /// What only a board has.
    board_only: Vec<gtk::Widget>,
}

impl Processors {
    fn new(
        win: &adw::ApplicationWindow,
        form: &gtk::Box,
        hint: gtk::Label,
        board_only: Vec<gtk::Widget>,
    ) -> Self {
        form.append(&label(&s::settings_robot_heading(), "heading"));
        let robot_row = bx(H, 8);
        let robot = gtk::DropDown::from_strings(&[]);
        robot.set_hexpand(true);
        robot_row.append(&robot);
        form.append(&robot_row);
        form.append(&label(&s::settings_processors_heading(), "heading"));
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
                let (list, entry) = path_row(win, form, &file.title(), folder, false);
                files.push((file, list, entry));
            }
        }
        let warning = label("", "warning");
        warning.set_wrap(true);
        form.append(&warning);
        let map_saving = gtk::CheckButton::with_label(&s::settings_map_saving());
        form.append(&map_saving);
        let library_board = gtk::CheckButton::with_label(&s::settings_library_board());
        form.append(&library_board);
        let this = Self {
            setup: Default::default(),
            updating: Default::default(),
            robot,
            note,
            pickers,
            drawn: Default::default(),
            hint,
            files: Rc::new(files),
            warning,
            map_saving,
            library_board,
            board_only,
        };
        let p = this.clone();
        this.robot.connect_selected_notify(move |robot| {
            p.change(Change::Robot(robot.selected() as usize));
        });
        let (p, window) = (this.clone(), win.downgrade());
        robot_row.append(&button(&s::btn_browse(), move || {
            let Some(win) = window.upgrade() else { return };
            let p = p.clone();
            choose(
                &win,
                &s::settings_robot_model(),
                false,
                false,
                move |path| {
                    p.change(Change::RobotFile(&path.to_string_lossy()));
                },
            );
        }));
        for (row, (_, picker)) in this.pickers.iter().enumerate() {
            let p = this.clone();
            picker.connect_selected_notify(move |picker| {
                p.change(Change::Processor(row, picker.selected() as usize));
            });
        }
        let p = this.clone();
        this.map_saving.connect_toggled(move |check| {
            // While the widgets follow the setup, it is borrowed and they say
            // nothing new.
            if p.updating.get() {
                return;
            }
            if let Some(setup) = p.setup.borrow_mut().as_mut() {
                setup.map_saving = check.is_active();
            }
        });
        let p = this.clone();
        this.library_board.connect_toggled(move |check| {
            p.change(Change::LibraryBoard(check.is_active()));
        });
        for (_, _, entry) in this.files.iter() {
            let p = this.clone();
            entry.connect_changed(move |_| {
                if !p.updating.get() {
                    p.show();
                }
            });
        }
        this
    }

    /// Make a change the reader asked for and fill in the libraries it wants.
    fn change(&self, change: Change) {
        if self.updating.get() {
            return;
        }
        let done = match self.setup.borrow_mut().as_mut() {
            Some(setup) => setup.change(change, |file| self.path(file)),
            None => return,
        };
        self.updating.set(true);
        match done {
            Ok(fields) => {
                for (file, path) in fields {
                    if let Some((_, _, entry)) = self.files.iter().find(|f| f.0 == file) {
                        entry.set_text(&path.to_string_lossy());
                    }
                }
            }
            Err(e) => self.hint.set_label(&e),
        }
        self.updating.set(false);
        self.show();
    }

    /// Show the robot and processors as `cfg` asks for them.
    fn load(&self, cfg: &Settings) -> Result<(), String> {
        *self.setup.borrow_mut() = Some(Setup::new(cfg)?);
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

    /// Put the robot and the rows into `cfg`.
    fn apply(&self, cfg: &mut Settings) -> Result<(), String> {
        let setup = self.setup.borrow();
        let Some(setup) = setup.as_ref() else {
            return Ok(());
        };
        setup.apply(cfg, |file| self.path(file))
    }

    fn show(&self) {
        let setup = self.setup.borrow();
        let Some(setup) = setup.as_ref() else { return };
        self.updating.set(true);
        let mut drawn = self.drawn.borrow_mut();
        let (lines, chosen) = setup.robots();
        set_lines(&self.robot, &mut drawn[2], lines, chosen);
        let mut rows = setup.rows().into_iter();
        self.note.set_label(setup.libraries_only().unwrap_or(""));
        self.note.set_visible(setup.libraries_only().is_some());
        for ((title, picker), drawn) in self.pickers.iter().zip(drawn.iter_mut()) {
            let row = rows.next();
            title.set_visible(row.is_some());
            picker.set_visible(row.is_some());
            let Some(row) = row else { continue };
            title.set_label(&row.title);
            picker.set_sensitive(row.options.len() > 1);
            set_lines(picker, drawn, row.options, row.selected);
        }
        for (file, list, _) in self.files.iter() {
            list.set_visible(setup.shows(*file));
        }
        let warning = setup.warning(|file| self.path(file));
        self.warning.set_label(warning.unwrap_or(""));
        self.warning.set_visible(warning.is_some());
        self.map_saving.set_visible(setup.offers_map_saving());
        self.map_saving.set_active(setup.map_saving);
        self.library_board.set_visible(setup.offers_library_board());
        self.library_board.set_active(setup.library_board());
        for widget in &self.board_only {
            widget.set_visible(setup.is_board());
        }
        self.updating.set(false);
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
    let save = button(&s::settings_paths_save(), move || {
        match cfg().and_then(|cfg| cfg.save(&profile())) {
            Ok(()) => {
                note.set_label(&s::settings_paths_saved());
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
    let forget = button(&s::settings_paths_remove(), move || {
        let Some(win) = window.upgrade() else { return };
        let question = adw::AlertDialog::builder()
            .heading(&s::settings_paths_confirm())
            .body(&s::settings_paths_keeps_files())
            .build();
        question.add_response("keep", &s::settings_paths_keep());
        question.add_response("remove", &s::settings_paths_remove_preset());
        question.set_default_response(Some("keep"));
        question.set_close_response("keep");
        question.set_response_appearance("remove", adw::ResponseAppearance::Destructive);
        let note = note.clone();
        let present = present.clone();
        question.connect_response(Some("remove"), move |_, _| {
            match std::fs::remove_file(profile()) {
                Ok(()) => {
                    note.set_label(&s::settings_paths_removed());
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

/// The house's picker.
fn house_picker(form: &gtk::Box) -> gtk::DropDown {
    let houses = sweepersim_gui_shared::scenes();
    let house =
        gtk::DropDown::from_strings(&[&houses[0].0, &houses[1].0, &s::settings_scene_other()]);
    form.append(&label(&s::settings_scene_heading(), "heading"));
    form.append(&house);
    house
}

/// Keeps the house list and the scene path consistent.
fn link_house(house: &gtk::DropDown, scene: &adw::EntryRow) {
    let houses = sweepersim_gui_shared::scenes();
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
        .title(&s::settings_title())
        .content_height(650)
        .content_width(660)
        .build();
    let toolbar = adw::ToolbarView::new();
    let bar = adw::HeaderBar::new();
    toolbar.add_top_bar(&bar);
    let form = bx(V, 10);
    pad(&form, 18);
    let house = house_picker(&form);
    let (_, scene) = path_row(win, &form, &s::settings_scene_path(), false, false);
    link_house(&house, &scene);
    let save_row = adw::ActionRow::builder()
        .title(&s::settings_paths_row())
        .subtitle(&s::settings_paths_save_tip())
        .build();
    let save_group = gtk::ListBox::new();
    save_group.set_selection_mode(gtk::SelectionMode::None);
    save_group.add_css_class("boxed-list");
    save_group.append(&save_row);
    let power = gtk::CheckButton::with_label(&s::settings_record_power());
    let hint = label(&s::settings_record_hint(), "caption");
    hint.set_wrap(true);
    let processors = Processors::new(
        win,
        &form,
        hint.clone(),
        vec![power.clone().upcast(), save_group.clone().upcast()],
    );
    let (_, record) = path_row(win, &form, &s::settings_new_recording(), false, true);
    form.append(&power);
    form.append(&save_group);
    form.append(&hint);
    let fill = {
        let (p, scene, record, power, hint) = (
            processors.clone(),
            scene.clone(),
            record.clone(),
            power.clone(),
            hint.clone(),
        );
        Rc::new(move |opts: &Settings| {
            scene.set_text(&opts.scene.to_string_lossy());
            record.set_text(&opts.record.to_string_lossy());
            power.set_active(opts.power);
            if let Err(e) = p.load(opts) {
                hint.set_label(&e);
            }
        })
    };
    fill(&st.borrow().settings);
    let get = Rc::new(move || {
        let mut cfg = Settings {
            scene: PathBuf::from(scene.text().trim()),
            record: PathBuf::from(record.text().trim()),
            ..Settings::default()
        };
        processors.apply(&mut cfg)?;
        cfg.power = cfg.board() && power.is_active();
        cfg.check()?;
        Ok(cfg)
    });
    let saved = adw::ActionRow::builder()
        .title(&s::settings_paths_title())
        .subtitle(&s::settings_paths_removing())
        .build();
    let saved_group = gtk::ListBox::new();
    saved_group.add_css_class("boxed-list");
    saved_group.set_selection_mode(gtk::SelectionMode::None);
    saved_group.append(&saved);
    form.append(&saved_group);
    saved_group.set_visible(profile().is_file());
    let note = hint.clone();
    let load = button(&s::btn_load(), move || match Settings::load(&profile()) {
        Ok(cfg) => {
            fill(&cfg);
            note.set_label(&s::settings_paths_loaded());
        }
        Err(e) => note.set_label(&e),
    });
    load.set_valign(gtk::Align::Center);
    load.remove_css_class("flat");
    saved.add_suffix(&load);
    saved_paths(win, &save_row, &hint, &saved, &saved_group, get.clone());
    let close = dialog.downgrade();
    bar.pack_start(&button(&s::btn_cancel(), move || {
        if let Some(d) = close.upgrade() {
            d.close();
        }
    }));
    bar.set_show_end_title_buttons(false);
    let d = dialog.downgrade();
    let s = st.clone();
    let apply = button(&s::btn_start_session(), move || match get() {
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
        .tooltip_text(&s::menu_main_tip(&shortcuts::label(shortcuts::MAIN_MENU)))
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
    for (name, key) in [
        ("sim", shortcuts::SIMULATION),
        ("focus", shortcuts::MCU_FOCUS),
        ("mechanics", shortcuts::MECHANICS),
    ] {
        let p = pages.clone();
        actions.add(
            name,
            "",
            key,
            Box::new(move || p.set_visible_child_name(name)),
        );
    }
    for (ch, key) in [
        ('A', shortcuts::PANEL_KEY_A),
        ('B', shortcuts::PANEL_KEY_B),
        ('C', shortcuts::PANEL_KEY_C),
    ] {
        let s = st.clone();
        actions.add(
            &format!("key-{ch}"),
            "",
            key,
            Box::new(move || s.borrow_mut().key(ch)),
        );
    }
    let s = st.clone();
    let w = win.downgrade();
    actions.add(
        "open",
        &s::menu_open_scene(),
        shortcuts::OPEN_SCENE,
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                let state = s.clone();
                choose(&w, &s::open_panel_title(), false, false, move |path| {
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
        &s::menu_session_settings(),
        shortcuts::SESSION_SETTINGS,
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                settings(&s, &w)
            }
        }),
    );
    let b = side.clone();
    actions.add(
        "sidebar",
        &s::menu_show_robot(),
        shortcuts::ROBOT_SIDEBAR,
        Box::new(move || b.set_show_sidebar(!b.shows_sidebar())),
    );
    let inspector = inspector_action(st, win);
    actions.add(
        "inspect",
        &s::menu_inspector_window(),
        shortcuts::INSPECTOR,
        Box::new(move || inspector.emit_clicked()),
    );
    let s = st.clone();
    let w = win.downgrade();
    actions.add(
        "play",
        "",
        shortcuts::RUN_PAUSE,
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
    actions.add(
        "step",
        "",
        shortcuts::STEP,
        Box::new(move || s.borrow_mut().advance()),
    );
    let s = st.clone();
    actions.add(
        "restart",
        "",
        shortcuts::RESTART,
        Box::new(move || {
            let mut s = s.borrow_mut();
            let opt = s.settings.clone();
            s.restart(opt)
        }),
    );
    let s = st.clone();
    actions.add(
        "stop",
        &s::menu_stop_session(),
        shortcuts::STOP,
        Box::new(move || s.borrow_mut().stop()),
    );
}

/// The CSV exports.
fn export_actions(actions: &Actions, st: &Shared) {
    let win = actions.win;
    for (name, title, rays) in [
        ("rays", s::menu_export_lidar(), true),
        ("transfers", s::menu_export_transfers(), false),
    ] {
        let state = st.clone();
        let w = win.downgrade();
        actions.add(
            name,
            &title.clone(),
            "",
            Box::new(move || {
                if let Some(w) = w.upgrade() {
                    let state = state.clone();
                    choose(&w, &title, false, true, move |path| {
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
        &s::menu_viewer(),
        "",
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                let uri = gio::File::for_path(
                    sweepersim_gui_shared::root().join("tools/telemetry/telemetry-view.html"),
                )
                .uri();
                gtk::UriLauncher::new(&uri).launch(Some(&w), gio::Cancellable::NONE, |_| {});
            }
        }),
    );
    for (name, title, mode) in [
        ("system", s::menu_system(), adw::ColorScheme::Default),
        ("light", s::menu_light(), adw::ColorScheme::ForceLight),
        ("dark", s::menu_dark(), adw::ColorScheme::ForceDark),
    ] {
        actions.add(
            name,
            &title,
            "",
            Box::new(move || adw::StyleManager::default().set_color_scheme(mode)),
        );
    }
    let w = win.downgrade();
    actions.add(
        "about",
        &s::about_item(&s::app_name()),
        "",
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                adw::AboutDialog::builder()
                    .application_name(&s::app_name())
                    .developer_name("IoT Liberator")
                    .version(env!("CARGO_PKG_VERSION"))
                    .copyright(&s::about_copyright("2026"))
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
        &s::menu_quit(),
        shortcuts::QUIT,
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
        shortcuts::MAIN_MENU,
        Box::new(move || {
            if let Some(b) = m.upgrade() {
                b.popup()
            }
        }),
    );
    let w = win.downgrade();
    actions.add(
        "shortcuts",
        &s::menu_shortcuts(),
        shortcuts::SHORTCUTS,
        Box::new(move || {
            if let Some(w) = w.upgrade() {
                let view = [
                    shortcuts::SIMULATION,
                    shortcuts::MCU_FOCUS,
                    shortcuts::MECHANICS,
                ];
                let panel = [
                    shortcuts::PANEL_KEY_A,
                    shortcuts::PANEL_KEY_B,
                    shortcuts::PANEL_KEY_C,
                ];
                // `Ctrl+1 / 2 / 3`: the modifier once for a run of keys.
                let row = |keys: [&str; 3]| {
                    let [a, b, c] = keys;
                    format!(
                        "{} / {} / {}",
                        shortcuts::label(a),
                        shortcuts::key(b),
                        shortcuts::key(c)
                    )
                };
                let one = shortcuts::label;
                let body = [
                    (one(shortcuts::RUN_PAUSE), s::cmd_run_or_pause()),
                    (one(shortcuts::STEP), s::cmd_step()),
                    (one(shortcuts::RESTART), s::cmd_reset()),
                    (one(shortcuts::STOP), s::cmd_stop()),
                    (row(view), s::shortcut_switch_view()),
                    (one(shortcuts::ROBOT_SIDEBAR), s::shortcut_robot_sidebar()),
                    (one(shortcuts::INSPECTOR), s::inspector_short()),
                    (row(panel), s::shortcut_physical_keys()),
                    (one(shortcuts::OPEN_SCENE), s::open_panel_title()),
                    (one(shortcuts::SESSION_SETTINGS), s::settings_title()),
                    (one(shortcuts::MAIN_MENU), s::menu_main()),
                ]
                .map(|(key, what)| format!("{key}    {what}"))
                .join("\n");
                let dialog = adw::AlertDialog::builder()
                    .heading(&s::menu_shortcuts())
                    .body(&body)
                    .build();
                dialog.add_response("ok", &s::btn_close());
                dialog.present(Some(&w))
            }
        }),
    );
}
pub fn scope_button(
    st: &Shared,
    win: &adw::ApplicationWindow,
    name: &str,
    laser: bool,
) -> gtk::Button {
    let name = name.to_owned();
    let win = win.downgrade();
    let state = st.clone();
    let window = glib::WeakRef::<adw::Window>::new();
    button(&name.clone(), move || {
        if let Some(w) = window.upgrade() {
            w.present();
            return;
        }
        let Some(parent) = win.upgrade() else { return };
        let w = adw::Window::builder()
            .transient_for(&parent)
            .destroy_with_parent(true)
            .title(&name)
            .default_width(760)
            .default_height(610)
            .build();
        window.set(Some(&w));
        let content = bx(V, 3);
        let bar = adw::HeaderBar::new();
        let maps = [s::map_title(), s::map_registered(), s::map_reference_slam()];
        let modes = if laser {
            ["1 m", "2 m", "4 m", "8 m"].to_vec()
        } else {
            maps.iter().map(String::as_str).collect()
        };
        let mode = gtk::DropDown::from_strings(&modes);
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
                    SceneView {
                        map: view.selected() + 1,
                        rays: false,
                        ..SceneView::default()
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
