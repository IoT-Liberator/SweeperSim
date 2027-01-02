// SPDX-License-Identifier: Apache-2.0
//! The session settings form and the file dialog.
use crate::widgets::{button, bx, label, off_thread, pad, scroll};
use crate::{board_file, Shared};
use adw::prelude::*;
use gtk::gio;
use gtk::glib;
use gtk::Orientation::Horizontal as H;
use gtk::Orientation::Vertical as V;
use std::cell::{Cell, RefCell};
use std::path::PathBuf;
use std::rc::Rc;
use sweepersim_gui_shared::file_dialog::FileDialog;
use sweepersim_gui_shared::next_session::{house_of, house_path};
use sweepersim_gui_shared::setup::{Change, File, Setup};
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::{catalog, Settings};
use sweepersim_gui_shared::{chip_id, cpu_engine};

/// Ask with the desktop's file dialog for a file of `kind`, or a folder for the
/// boot files; `f` gets the path chosen.
pub(crate) fn choose(
    win: &adw::ApplicationWindow,
    title: &str,
    kind: FileDialog,
    f: impl Fn(PathBuf) + 'static,
) {
    let dlg = gtk::FileDialog::builder().title(title).build();
    if let Some((name, pattern)) = kind.filter() {
        let filter = gtk::FileFilter::new();
        filter.set_name(Some(&name));
        filter.add_pattern(&pattern);
        let filters = gio::ListStore::new::<gtk::FileFilter>();
        filters.append(&filter);
        dlg.set_filters(Some(&filters));
    }
    dlg.set_initial_name(kind.proposed_name().as_deref());
    let done = move |result: Result<gio::File, glib::Error>| {
        if let Some(path) = result.ok().and_then(|v| v.path()) {
            f(path)
        }
    };
    if kind == FileDialog::BootFolder {
        dlg.select_folder(Some(win), gio::Cancellable::NONE, done)
    } else if kind.saves() {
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
    kind: FileDialog,
    error: &gtk::Label,
) -> (gtk::ListBox, adw::EntryRow) {
    let entry = adw::EntryRow::builder().title(title).build();
    let title = title.to_owned();
    let w = win.downgrade();
    let dst = entry.downgrade();
    let error = error.clone();
    let browse = button(&s::btn_browse(), move || {
        if let (Some(win), Some(e)) = (w.upgrade(), dst.upgrade()) {
            let error = error.clone();
            choose(&win, &title, kind, move |path| {
                if kind != FileDialog::Recording {
                    return e.set_text(&path.to_string_lossy());
                }
                let (e, error) = (e.clone(), error.clone());
                off_thread(
                    move || FileDialog::chosen_recording(path),
                    move |chosen| match chosen {
                        Ok(path) => {
                            error.set_label("");
                            e.set_text(&path.to_string_lossy());
                        }
                        Err(why) => error.set_label(&why),
                    },
                );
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

/// A file's field, what stands beside it and the button that puts it back.
struct FileRow {
    file: File,
    list: gtk::ListBox,
    entry: adw::EntryRow,
    note: gtk::Label,
    back: gtk::Button,
}

/// The chip ID's field, hidden as a password, and what is said of it.
#[derive(Clone)]
struct ChipId {
    list: gtk::ListBox,
    entry: adw::PasswordEntryRow,
    note: gtk::Label,
    /// Where the app keeps the IDs; none reads none.
    folder: Option<PathBuf>,
    /// What the disk was last asked.
    asked: Rc<RefCell<Option<chip_id::Ask>>>,
}

impl ChipId {
    fn new(form: &gtk::Box, folder: Option<PathBuf>) -> Self {
        let entry = adw::PasswordEntryRow::builder()
            .title(&s::settings_chip_id())
            .build();
        let list = gtk::ListBox::new();
        list.add_css_class("boxed-list");
        list.set_selection_mode(gtk::SelectionMode::None);
        list.append(&entry);
        form.append(&list);
        let note = label("", "caption");
        note.set_wrap(true);
        form.append(&note);
        Self {
            list,
            entry,
            note,
            folder,
            asked: Default::default(),
        }
    }

    fn show(&self, row: Option<chip_id::Row>) {
        self.list.set_visible(row.is_some());
        self.note
            .set_visible(row.as_ref().is_some_and(|row| !row.note.is_empty()));
        let Some(row) = row else { return };
        if self.entry.text() != row.text {
            self.entry.set_text(&row.text);
        }
        self.note.set_label(&row.note);
        for widget in [
            self.entry.upcast_ref::<gtk::Widget>(),
            self.note.upcast_ref(),
        ] {
            if row.wrong {
                widget.add_css_class("error");
            } else {
                widget.remove_css_class("error");
            }
        }
    }
}

/// How the processor is run, where it can be run more than one way.
#[derive(Clone)]
struct CpuEngine {
    list: gtk::ListBox,
    choice: adw::ComboRow,
    /// Why a way is not listed.
    refused: gtk::Label,
    drawn: Rc<RefCell<Vec<String>>>,
}

impl CpuEngine {
    fn new(form: &gtk::Box) -> Self {
        let choice = adw::ComboRow::builder().subtitle_lines(0).build();
        let list = gtk::ListBox::new();
        list.add_css_class("boxed-list");
        list.set_selection_mode(gtk::SelectionMode::None);
        list.append(&choice);
        form.append(&list);
        let refused = label("", "caption");
        refused.set_wrap(true);
        form.append(&refused);
        Self {
            list,
            choice,
            refused,
            drawn: Default::default(),
        }
    }

    fn show(&self, row: Option<cpu_engine::Row>) {
        self.list.set_visible(row.is_some());
        let refused = row.as_ref().and_then(|row| row.refused.clone());
        self.refused.set_visible(refused.is_some());
        self.refused.set_label(refused.as_deref().unwrap_or(""));
        let Some(row) = row else { return };
        self.choice.set_title(&row.title);
        self.choice.set_subtitle(&row.help);
        let mut drawn = self.drawn.borrow_mut();
        if *drawn != row.options {
            let model: Vec<&str> = row.options.iter().map(String::as_str).collect();
            self.choice.set_model(Some(&gtk::StringList::new(&model)));
            *drawn = row.options;
        }
        self.choice.set_selected(row.selected as u32);
    }
}

/// The robot and processors of the session form: the robot list, one picker for
/// each slot and the files its choice takes, as `setup` says.
#[derive(Clone)]
struct Processors {
    setup: Rc<RefCell<Option<Setup>>>,
    /// Set while the widgets follow the setup, whose signals mean nothing then.
    updating: Rc<Cell<bool>>,
    robot: gtk::DropDown,
    /// The remembered robot whose description is gone.
    gone: gtk::Label,
    note: gtk::Label,
    pickers: [(gtk::Label, gtk::DropDown); 2],
    /// The lines last drawn: of the two processors, then of the robot list.
    drawn: Rc<RefCell<[Vec<String>; 3]>>,
    /// Where the engine's refusal of a robot goes.
    error: gtk::Label,
    files: Rc<Vec<FileRow>>,
    chip_id: ChipId,
    cpu: CpuEngine,
    warning: gtk::Label,
    map_saving: gtk::CheckButton,
    whole_robot: gtk::CheckButton,
    library_board: gtk::CheckButton,
    /// What the emulated board needs of the libraries.
    library_board_note: gtk::Label,
    /// What only a board has.
    board_only: Vec<gtk::Widget>,
}

impl Processors {
    fn new(
        win: &adw::ApplicationWindow,
        form: &gtk::Box,
        error: gtk::Label,
        board_only: Vec<gtk::Widget>,
        chip_ids: Option<PathBuf>,
    ) -> Self {
        form.append(&label(&s::settings_robot_heading(), "heading"));
        let robot_row = bx(H, 8);
        let robot = gtk::DropDown::from_strings(&[]);
        robot.set_hexpand(true);
        robot_row.append(&robot);
        form.append(&robot_row);
        let gone = label("", "warning");
        gone.set_wrap(true);
        gone.set_visible(false);
        form.append(&gone);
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
                &[File::RobotLibrary, File::McuLibrary, File::McuImage]
            } else {
                &[
                    File::NavigationLibrary,
                    File::BootDirectory,
                    File::Kernel,
                    File::LinuxImage,
                ]
            };
            for &file in slot {
                let (list, entry) =
                    path_row(win, form, &file.title(), FileDialog::of(file), &error);
                let note = label("", "caption");
                note.set_wrap(true);
                form.append(&note);
                let back = gtk::Button::new();
                back.set_valign(gtk::Align::Center);
                entry.add_suffix(&back);
                files.push(FileRow {
                    file,
                    list,
                    entry,
                    note,
                    back,
                });
            }
        }
        // Under the Linux processor's files.
        let cpu = CpuEngine::new(form);
        let chip_id = ChipId::new(form, chip_ids);
        let warning = label("", "warning");
        warning.set_wrap(true);
        form.append(&warning);
        let map_saving = gtk::CheckButton::with_label(&s::settings_map_saving());
        form.append(&map_saving);
        let whole_robot = gtk::CheckButton::with_label(&s::settings_whole_library());
        form.append(&whole_robot);
        let library_board = gtk::CheckButton::with_label(&s::settings_library_board());
        form.append(&library_board);
        let library_board_note = label(&s::settings_library_board_note(), "caption");
        library_board_note.set_wrap(true);
        form.append(&library_board_note);
        let this = Self {
            setup: Default::default(),
            updating: Default::default(),
            robot,
            gone,
            note,
            pickers,
            drawn: Default::default(),
            error,
            files: Rc::new(files),
            chip_id,
            cpu,
            warning,
            map_saving,
            whole_robot,
            library_board,
            library_board_note,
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
                FileDialog::Robot,
                move |path| {
                    let value = path.to_string_lossy().into_owned();
                    let (p, read) = (p.clone(), value.clone());
                    off_thread(
                        move || catalog::read(&read),
                        move |read| match read {
                            Ok(()) => p.change(Change::RobotFile(&value)),
                            Err(e) => p.error.set_label(&e),
                        },
                    );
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
        this.whole_robot.connect_toggled(move |check| {
            p.change(Change::WholeRobot(check.is_active()));
        });
        let p = this.clone();
        this.library_board.connect_toggled(move |check| {
            p.change(Change::LibraryBoard(check.is_active()));
        });
        let p = this.clone();
        this.cpu.choice.connect_selected_notify(move |choice| {
            if p.updating.get() {
                return;
            }
            if let Some(setup) = p.setup.borrow_mut().as_mut() {
                setup.set_cpu(choice.selected() as usize);
            }
        });
        let p = this.clone();
        this.chip_id.entry.connect_changed(move |entry| {
            if p.updating.get() {
                return;
            }
            if let Some(setup) = p.setup.borrow_mut().as_mut() {
                setup.set_chip_id(&entry.text());
            }
            p.show();
        });
        for row in this.files.iter() {
            let p = this.clone();
            row.entry.connect_changed(move |_| {
                if !p.updating.get() {
                    p.show();
                }
            });
            let (p, file) = (this.clone(), row.file);
            row.back.connect_clicked(move |_| p.put_back(file));
        }
        this
    }

    /// Put the bundled, default or empty value back into the field of `file`.
    fn put_back(&self, file: File) {
        let back = self
            .setup
            .borrow()
            .as_ref()
            .and_then(|setup| setup.field(file, &self.path(file)).back);
        if let (Some((_, path)), Some(row)) = (back, self.row(file)) {
            row.entry.set_text(&path.to_string_lossy());
        }
    }

    fn row(&self, file: File) -> Option<&FileRow> {
        self.files.iter().find(|row| row.file == file)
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
                    if let Some(row) = self.row(file) {
                        row.entry.set_text(&path.to_string_lossy());
                    }
                }
            }
            Err(e) => self.error.set_label(&e),
        }
        self.updating.set(false);
        self.show();
    }

    /// Show the robot and processors as `cfg` asks for them.
    fn load(&self, cfg: &Settings) -> Result<(), String> {
        *self.setup.borrow_mut() = Some(Setup::new(cfg)?);
        *self.chip_id.asked.borrow_mut() = None;
        self.updating.set(true);
        for row in self.files.iter() {
            row.entry
                .set_text(&row.file.of_settings(cfg).to_string_lossy());
        }
        self.updating.set(false);
        self.show();
        Ok(())
    }

    fn path(&self, file: File) -> PathBuf {
        self.row(file)
            .map_or_else(PathBuf::new, |row| PathBuf::from(row.entry.text().trim()))
    }

    /// Put the robot and the rows into `cfg`.
    fn apply(&self, cfg: &mut Settings) -> Result<(), String> {
        let setup = self.setup.borrow();
        let Some(setup) = setup.as_ref() else {
            return Ok(());
        };
        setup.apply(cfg, |file| self.path(file))
    }

    /// Read the disk for the chip ID field, off the window's thread, where
    /// the question is a new one.
    fn look(&self, ask: Option<chip_id::Ask>) {
        let Some(ask) = ask else { return };
        if self.chip_id.asked.borrow().as_ref() == Some(&ask) {
            return;
        }
        *self.chip_id.asked.borrow_mut() = Some(ask.clone());
        let p = self.clone();
        off_thread(
            move || ask.look(),
            move |looked| {
                if let Some(setup) = p.setup.borrow_mut().as_mut() {
                    setup.chip_id_looked(looked);
                }
                p.show();
            },
        );
    }

    fn show(&self) {
        let setup = self.setup.borrow();
        let Some(setup) = setup.as_ref() else { return };
        self.updating.set(true);
        let mut drawn = self.drawn.borrow_mut();
        let (lines, chosen) = setup.robots();
        set_lines(&self.robot, &mut drawn[2], lines, chosen);
        let gone = setup.gone_robot();
        self.gone.set_label(gone.as_deref().unwrap_or(""));
        self.gone.set_visible(gone.is_some());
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
        for row in self.files.iter() {
            let shown = setup.shows(row.file);
            let field = setup.field(row.file, &self.path(row.file));
            row.list.set_visible(shown);
            row.note.set_visible(shown && field.note.is_some());
            row.note.set_label(field.note.as_deref().unwrap_or(""));
            row.back.set_visible(field.back.is_some());
            if let Some((title, _)) = &field.back {
                row.back.set_label(title);
            }
        }
        self.cpu.show(setup.cpu());
        let kept = self.chip_id.folder.as_ref();
        self.chip_id
            .show(kept.and_then(|_| setup.chip_id(|file| self.path(file))));
        self.look(kept.and_then(|folder| setup.chip_id_ask(folder, |file| self.path(file))));
        let warning = setup.warning(|file| self.path(file));
        self.warning.set_label(warning.unwrap_or(""));
        self.warning.set_visible(warning.is_some());
        self.map_saving.set_visible(setup.offers_map_saving());
        self.map_saving.set_active(setup.map_saving);
        self.whole_robot.set_visible(setup.offers_whole_robot());
        self.whole_robot.set_active(setup.is_whole());
        self.library_board.set_visible(setup.offers_library_board());
        self.library_board_note
            .set_visible(setup.offers_library_board());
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
    error: &gtk::Label,
    saved: &adw::ActionRow,
    saved_group: &gtk::ListBox,
    cfg: Rc<impl Fn() -> Result<Settings, String> + 'static>,
) {
    let (note, failed) = (hint.clone(), error.clone());
    let present = saved_group.downgrade();
    let save = button(&s::settings_paths_save(), move || match cfg() {
        Ok(cfg) => {
            let (note, failed) = (note.clone(), failed.clone());
            let (present, file) = (present.clone(), board_file());
            off_thread(
                move || cfg.check().and_then(|()| cfg.save(&file)),
                move |saved| match saved {
                    Ok(()) => {
                        note.set_label(&s::settings_paths_saved());
                        if let Some(row) = present.upgrade() {
                            row.set_visible(true)
                        }
                    }
                    Err(e) => failed.set_label(&e),
                },
            );
        }
        Err(e) => failed.set_label(&e),
    });
    save.set_valign(gtk::Align::Center);
    save.remove_css_class("flat");
    save_row.add_suffix(&save);
    let (note, failed) = (hint.clone(), error.clone());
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
        let (note, failed) = (note.clone(), failed.clone());
        let present = present.clone();
        question.connect_response(Some("remove"), move |_, _| {
            let (note, failed) = (note.clone(), failed.clone());
            let (present, file) = (present.clone(), board_file());
            off_thread(
                move || std::fs::remove_file(file),
                move |removed| match removed {
                    Ok(()) => {
                        note.set_label(&s::settings_paths_removed());
                        if let Some(row) = present.upgrade() {
                            row.set_visible(false)
                        }
                    }
                    Err(e) => failed.set_label(&e.to_string()),
                },
            );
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
    let other = s::settings_scene_other();
    let names: Vec<&str> = houses
        .iter()
        .map(|house| house.0.as_str())
        .chain([other.as_str()])
        .collect();
    let house = gtk::DropDown::from_strings(&names);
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
        let chosen = house.selected() as usize;
        if let Some(path) = house_path(&paths, chosen, &entry.text()) {
            entry.set_text(&path.to_string_lossy());
        }
    });
    let house = house.clone();
    scene.connect_changed(move |scene| {
        house.set_selected(house_of(&houses, &scene.text()) as u32);
    });
}

/// The session settings, with the robot of the description `robot` chosen
/// where one is given.
pub(crate) fn settings(st: &Shared, win: &adw::ApplicationWindow, robot: Option<&str>) {
    // The robots are read with the first session; the form lists them.
    if !catalog::ready() {
        return;
    }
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
    // Under the header, in sight wherever the form is scrolled to.
    let error = label("", "error");
    error.set_wrap(true);
    error.set_visible(false);
    pad(&error, 12);
    error.connect_label_notify(|error| error.set_visible(!error.label().is_empty()));
    toolbar.add_top_bar(&error);
    let (_, scene) = path_row(
        win,
        &form,
        &s::settings_scene_path(),
        FileDialog::Scene,
        &error,
    );
    link_house(&house, &scene);
    let processors = Processors::new(
        win,
        &form,
        error.clone(),
        vec![power.clone().upcast(), save_group.clone().upcast()],
        st.borrow().host.chip_id_folder().map(PathBuf::from),
    );
    let (_, record) = path_row(
        win,
        &form,
        &s::settings_new_recording(),
        FileDialog::Recording,
        &error,
    );
    form.append(&power);
    form.append(&save_group);
    form.append(&hint);
    let fill = {
        let (p, scene, record, power, error) = (
            processors.clone(),
            scene.clone(),
            record.clone(),
            power.clone(),
            error.clone(),
        );
        Rc::new(move |opts: &Settings| {
            scene.set_text(&opts.scene.to_string_lossy());
            record.set_text(&opts.record.to_string_lossy());
            power.set_active(opts.power);
            if let Err(e) = p.load(opts) {
                error.set_label(&e);
            }
        })
    };
    fill(&st.borrow().host.form());
    if let Some(robot) = robot {
        processors.change(Change::RobotFile(robot));
    }
    let get = Rc::new(move || {
        let mut cfg = Settings {
            scene: PathBuf::from(scene.text().trim()),
            record: PathBuf::from(record.text().trim()),
            ..Settings::default()
        };
        processors.apply(&mut cfg)?;
        cfg.power = cfg.board() && power.is_active();
        Ok::<_, String>(cfg)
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
    saved_group.set_visible(false);
    let (present, file) = (saved_group.downgrade(), board_file());
    off_thread(
        move || file.is_file(),
        move |there| {
            if let Some(group) = present.upgrade() {
                group.set_visible(there)
            }
        },
    );
    let (note, failed) = (hint.clone(), error.clone());
    let load = button(&s::btn_load(), move || {
        let (note, fill, file) = (note.clone(), fill.clone(), board_file());
        let failed = failed.clone();
        off_thread(
            move || Settings::load_board(&file),
            move |loaded| match loaded {
                Ok(cfg) => {
                    fill(&cfg);
                    note.set_label(&s::settings_paths_loaded());
                }
                Err(e) => failed.set_label(&e),
            },
        );
    });
    load.set_valign(gtk::Align::Center);
    load.remove_css_class("flat");
    saved.add_suffix(&load);
    saved_paths(
        win,
        &save_row,
        &hint,
        &error,
        &saved,
        &saved_group,
        get.clone(),
    );
    let close = dialog.downgrade();
    bar.pack_start(&button(&s::btn_cancel(), move || {
        if let Some(d) = close.upgrade() {
            d.close();
        }
    }));
    bar.set_show_end_title_buttons(false);
    let d = dialog.downgrade();
    let s = st.clone();
    let apply = button(&s::btn_start_session(), move || {
        error.set_label("");
        let cfg = match get() {
            Ok(cfg) => cfg,
            Err(e) => return error.set_label(&e),
        };
        let (d, s, error) = (d.clone(), s.clone(), error.clone());
        off_thread(
            move || cfg.check().map(|()| cfg),
            move |checked| match checked {
                Ok(opts) => {
                    if let Some(d) = d.upgrade() {
                        d.close();
                    }
                    let mut state = s.borrow_mut();
                    state.host.chosen.remember(&opts);
                    state.restart(opts)
                }
                Err(e) => error.set_label(&e),
            },
        );
    });
    apply.remove_css_class("flat");
    apply.add_css_class("suggested-action");
    bar.pack_end(&apply);
    toolbar.set_content(Some(&scroll(&form)));
    dialog.set_child(Some(&toolbar));
    // Space runs or pauses again, and does not open the settings: nothing
    // keeps the focus once GTK has given it back.
    let window = win.downgrade();
    dialog.connect_closed(move |_| {
        let window = window.clone();
        glib::idle_add_local_once(move || {
            if let Some(window) = window.upgrade() {
                gtk::prelude::GtkWindowExt::set_focus(&window, None::<&gtk::Widget>);
            }
        });
    });
    dialog.present(Some(win));
}
