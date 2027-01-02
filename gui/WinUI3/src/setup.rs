// SPDX-License-Identifier: Apache-2.0
//! The settings page, the file dialogs and the export of a run's tables.
use super::*;
use crate::remembered::config_folder;
use naui_winui3::IWindowNative;
use naui_winui3::Microsoft::UI::Xaml::Controls::Primitives::ToggleButton;
use naui_winui3::Microsoft::UI::Xaml::Controls::{Control, PasswordBox};
use naui_winui3::Microsoft::UI::Xaml::{UIElement, Visibility};
use std::path::PathBuf;
use sweepersim_gui_shared::catalog;
use sweepersim_gui_shared::file_dialog::FileDialog;
use sweepersim_gui_shared::next_session::{house_of, house_path};
use sweepersim_gui_shared::setup::{Change, File, Row as ProcessorRow, Setup};
use sweepersim_gui_shared::OpenedFile;
use windows::Foundation::{IReference, PropertyValue};
use windows::Win32::{
    Foundation::HWND,
    System::Com::{
        CoCreateInstance, CoInitializeEx, CoTaskMemFree, CoUninitialize, CLSCTX_INPROC_SERVER,
        COINIT_APARTMENTTHREADED,
    },
    UI::Shell::{
        Common::COMDLG_FILTERSPEC, FileOpenDialog, FileSaveDialog, IFileDialog,
        FOS_FORCEFILESYSTEM, FOS_OVERWRITEPROMPT, FOS_PATHMUSTEXIST, FOS_PICKFOLDERS,
        SIGDN_FILESYSPATH,
    },
};

/// The page's name for a file's text box, row and button.
fn element(file: File) -> &'static str {
    match file {
        File::RobotLibrary => "Whole",
        File::McuLibrary => "Mcu",
        File::NavigationLibrary => "Nav",
        File::McuImage => "Flash",
        File::BootDirectory => "Boot",
        File::Kernel => "Kernel",
        File::LinuxImage => "LinuxImage",
    }
}
/// The picker of a processor's row.
fn combo(row: &ProcessorRow) -> &'static str {
    if row.motion {
        "McuKind"
    } else {
        "ApKind"
    }
}
fn board_file() -> PathBuf {
    Settings::board_file(&config_folder())
}
/// The dialog of a field, or of an export button.
fn dialog_of(field: &str) -> FileDialog {
    match field {
        "Scene" => FileDialog::Scene,
        "Robot" => FileDialog::Robot,
        "Record" => FileDialog::Recording,
        "ExportScan" => FileDialog::ScanCsv,
        "ExportEvents" => FileDialog::TransfersCsv,
        _ => File::ALL
            .into_iter()
            .find(|&file| element(file) == field)
            .map_or(FileDialog::Image, FileDialog::of),
    }
}
/// Ask for the path of a file of `kind`, on the calling thread; `owner` is the
/// window the dialog belongs to. Keep it off the thread that draws, which must
/// go on.
fn choose(owner: isize, kind: FileDialog) -> std::result::Result<Option<PathBuf>, String> {
    let said = |e: windows_core::Error| e.message().to_string();
    // SAFETY: COM is initialised on this thread for the dialog and uninitialised once after it.
    unsafe {
        CoInitializeEx(None, COINIT_APARTMENTTHREADED)
            .ok()
            .map_err(said)?;
        let chosen = dialog(HWND(owner as *mut _), kind).map_err(said);
        CoUninitialize();
        chosen
    }
}
fn dialog(owner: HWND, kind: FileDialog) -> Result<Option<PathBuf>> {
    // SAFETY: the strings live through each call; the name Windows returns is freed once, after
    // copying.
    unsafe {
        let dlg: IFileDialog = CoCreateInstance(
            if kind.saves() {
                &FileSaveDialog
            } else {
                &FileOpenDialog
            },
            None,
            CLSCTX_INPROC_SERVER,
        )?;
        let mut flags = dlg.GetOptions()? | FOS_FORCEFILESYSTEM | FOS_PATHMUSTEXIST;
        if kind == FileDialog::BootFolder {
            flags |= FOS_PICKFOLDERS;
        }
        // A run takes no recording that is there: replacing one is not offered.
        if kind == FileDialog::Recording {
            flags &= !FOS_OVERWRITEPROMPT;
        }
        dlg.SetOptions(flags)?;
        if let Some(name) = kind.proposed_name() {
            dlg.SetFileName(&HSTRING::from(name))?;
        }
        if let Some((name, pattern)) = kind.filter() {
            let (name, pattern) = (HSTRING::from(name), HSTRING::from(pattern));
            dlg.SetFileTypes(&[COMDLG_FILTERSPEC {
                pszName: windows_core::PCWSTR(name.as_ptr()),
                pszSpec: windows_core::PCWSTR(pattern.as_ptr()),
            }])?;
            if kind.saves() {
                // Added to a name typed without one.
                let extension = HSTRING::from(pattern.to_string().trim_start_matches("*."));
                dlg.SetDefaultExtension(&extension)?;
            }
        }
        if let Err(e) = dlg.Show(Some(owner)) {
            if e.code().0 as u32 == 0x800704c7 {
                return Ok(None);
            }
            return Err(e);
        }
        let item = dlg.GetResult()?;
        let ptr = item.GetDisplayName(SIGDN_FILESYSPATH)?;
        let value = ptr.to_string();
        CoTaskMemFree(Some(ptr.0.cast()));
        value.map(|path| Some(path.into())).map_err(fail)
    }
}
impl Screen {
    fn path(&self, key: &str) -> Result<TextBox> {
        get(&self.root, &format!("{key}Path"))
    }
    fn select(&self, name: &str, index: usize) -> Result<()> {
        if self.pick(name)? != index {
            get::<ComboBox>(&self.root, name)?.SetSelectedIndex(index as i32)?;
        }
        Ok(())
    }
    pub(crate) fn set_checked(&self, key: &str, on: bool) -> Result<()> {
        if self.checked(key)? == on {
            return Ok(());
        }
        let value = PropertyValue::CreateBoolean(on)?.cast::<IReference<bool>>()?;
        get::<ToggleButton>(&self.root, key)?.SetIsChecked(&value)
    }
    fn path_text(&self, file: File) -> PathBuf {
        let text = self.path(element(file)).and_then(|b| b.Text());
        PathBuf::from(
            text.map_or_else(|_| String::new(), |t| t.to_string())
                .trim(),
        )
    }
    /// Keep the house list and the scene path consistent.
    fn scene_choice(&self) -> Result<()> {
        let houses = sweepersim_gui_shared::scenes();
        let path = self.path("Scene")?;
        let now = self.pick("House")?;
        let text = path.Text()?.to_string();
        let changed = now != self.setup_house.get();
        match changed.then(|| house_path(&houses, now, &text)).flatten() {
            Some(house) => path.SetText(&HSTRING::from(house.as_os_str()))?,
            // The list says which house the path is: "Other scene file" for none.
            None => self.select("House", house_of(&houses, &text))?,
        }
        self.setup_house.set(self.pick("House")?);
        Ok(())
    }
    /// Make a change the reader asked for and fill in the libraries it wants.
    fn change(&self, change: Change) -> Result<()> {
        let fields = match self.setup.borrow_mut().as_mut() {
            Some(setup) => setup
                .change(change, |file| self.path_text(file))
                .map_err(fail)?,
            None => return Ok(()),
        };
        for (file, path) in fields {
            self.path(element(file))?
                .SetText(&HSTRING::from(path.as_os_str()))?;
        }
        Ok(())
    }
    /// Take what the reader changed on the page into the setup.
    fn take_choices(&self) -> Result<()> {
        let change = {
            let mut setup = self.setup.borrow_mut();
            let Some(setup) = setup.as_mut() else {
                return Ok(());
            };
            setup.map_saving = self.checked("MapSaving")?;
            if let Some(cpu) = setup.cpu() {
                let line = self.pick("CpuEngine")?;
                if line != cpu.selected {
                    setup.set_cpu(line);
                }
            }
            let (robot, board) = (self.pick("Robot")?, self.checked("LibraryBoard")?);
            let whole = self.checked("WholeRobot")?;
            let rows = setup.rows();
            let mut picked = None;
            for (i, row) in rows.iter().enumerate() {
                let option = self.pick(combo(row))?;
                if option != row.selected {
                    picked = Some(Change::Processor(i, option));
                }
            }
            if robot != setup.robots().1 {
                Some(Change::Robot(robot))
            } else if setup.offers_whole_robot() && whole != setup.is_whole() {
                Some(Change::WholeRobot(whole))
            } else if board != setup.library_board() {
                Some(Change::LibraryBoard(board))
            } else {
                picked
            }
        };
        if let Some(change) = change {
            if let Err(e) = self.change(change) {
                self.block("Hint", &e.message().to_string())?;
            }
        }
        Ok(())
    }
    /// Show `lines` in the picker `name` with `selected` chosen; new items only
    /// when they change, not under a selection.
    fn set_lines(
        &self,
        name: &str,
        slot: usize,
        header: &str,
        lines: Vec<String>,
        selected: usize,
    ) -> Result<()> {
        let drawn = (header.to_owned(), lines);
        if self.setup_options.borrow()[slot] == drawn {
            return self.select(name, selected);
        }
        let picker = get::<ComboBox>(&self.root, name)?;
        if !header.is_empty() {
            picker.SetHeader(&PropertyValue::CreateString(&HSTRING::from(header))?)?;
        }
        let items = picker.Items()?;
        items.Clear()?;
        for line in &drawn.1 {
            items.Append(&PropertyValue::CreateString(&HSTRING::from(line))?)?;
        }
        // Emptied, the picker has no selection, which `pick` reads as the first.
        picker.SetSelectedIndex(selected as i32)?;
        self.setup_options.borrow_mut()[slot] = drawn;
        Ok(())
    }
    /// Draw the setup: the robot list, a picker for each slot and the files its
    /// choice takes.
    fn show_setup(&self) -> Result<()> {
        let setup = self.setup.borrow();
        let Some(setup) = setup.as_ref() else {
            return Ok(());
        };
        let (robots, robot) = setup.robots();
        self.set_lines("Robot", 2, "", robots, robot)?;
        let gone = setup.gone_robot();
        self.block("RobotGone", gone.as_deref().unwrap_or(""))?;
        self.show("RobotGone", gone.is_some())?;
        let rows = setup.rows();
        for name in ["McuKind", "ApKind"] {
            // Hiding a list closes it, so one that stays is left alone.
            if !rows.iter().any(|row| combo(row) == name) {
                self.show(name, false)?;
            }
        }
        for row in rows {
            let name = combo(&row);
            self.show(name, true)?;
            get::<Control>(&self.root, name)?.SetIsEnabled(row.options.len() > 1)?;
            let slot = usize::from(name == "ApKind");
            self.set_lines(name, slot, &row.title, row.options, row.selected)?;
        }
        for file in File::ALL {
            let name = element(file);
            self.show(&format!("{name}Row"), setup.shows(file))?;
            let field = setup.field(file, &self.path_text(file));
            let back = format!("Back{name}");
            self.show(&back, field.back.is_some())?;
            if let Some((label, _)) = &field.back {
                self.label(&back, label)?;
            }
            let note = format!("{name}Note");
            self.show(&note, field.note.is_some())?;
            self.block(&note, field.note.as_deref().unwrap_or(""))?;
        }
        let cpu = setup.cpu();
        self.show("CpuEngineRow", cpu.is_some())?;
        if let Some(cpu) = cpu {
            self.set_lines("CpuEngine", 3, &cpu.title, cpu.options, cpu.selected)?;
            self.block("CpuEngineHelp", &cpu.help)?;
            let refused = cpu.refused.as_deref();
            self.block("CpuEngineRefused", refused.unwrap_or(""))?;
            self.show("CpuEngineRefused", refused.is_some())?;
        }
        let chip_id = setup.chip_id(|file| self.path_text(file));
        let kept = self.host.chip_id_folder().is_some();
        self.show("ChipIdRow", kept && chip_id.is_some())?;
        if let Some(row) = chip_id {
            let field = get::<PasswordBox>(&self.root, "ChipId")?;
            if field.Password()? != row.text {
                field.SetPassword(&HSTRING::from(row.text))?;
            }
            self.block("ChipIdNote", &row.note)?;
        }
        let warning = setup.warning(|file| self.path_text(file));
        self.block("FileWarning", warning.unwrap_or(""))?;
        self.show("FileWarning", warning.is_some())?;
        self.block("ProcessorNote", setup.libraries_only().unwrap_or(""))?;
        self.show("ProcessorNote", setup.libraries_only().is_some())?;
        self.show("MapSaving", setup.offers_map_saving())?;
        self.set_checked("MapSaving", setup.map_saving)?;
        self.show("WholeRobot", setup.offers_whole_robot())?;
        self.set_checked("WholeRobot", setup.is_whole())?;
        self.show("LibraryBoard", setup.offers_library_board())?;
        self.show("LibraryBoardNote", setup.offers_library_board())?;
        self.set_checked("LibraryBoard", setup.library_board())?;
        self.show("BoardActions", setup.is_board())?;
        self.show("Power", setup.is_board())
    }
    /// Take what the chip ID field holds. Only its own changes and "Start
    /// session" do: a field not yet drawn must not empty a kept ID.
    pub(crate) fn chip_id_typed(&self) -> Result<()> {
        let text = get::<PasswordBox>(&self.root, "ChipId")?.Password()?;
        if let Some(setup) = self.setup.borrow_mut().as_mut() {
            if setup.chip_id(|file| self.path_text(file)).is_some() {
                setup.set_chip_id(&text.to_string());
            }
        }
        Ok(())
    }
    /// Read the disk for the chip ID field, off the window's thread, where
    /// the question is a new one.
    pub(crate) fn chip_id_look(&mut self) -> Result<()> {
        let Some(folder) = self.host.chip_id_folder() else {
            return Ok(());
        };
        let ask = self
            .setup
            .borrow()
            .as_ref()
            .and_then(|setup| setup.chip_id_ask(folder, |file| self.path_text(file)));
        let Some(ask) = ask.filter(|ask| self.chip_id_asked.as_ref() != Some(ask)) else {
            return Ok(());
        };
        self.chip_id_asked = Some(ask.clone());
        self.off_thread(
            move || ask.look(),
            |screen, looked| {
                if let Some(setup) = screen.setup.borrow_mut().as_mut() {
                    setup.chip_id_looked(looked);
                }
                screen.show_setup()
            },
        );
        Ok(())
    }
    pub fn fields(&self) -> Result<()> {
        self.scene_choice()?;
        self.take_choices()?;
        self.show_setup()
    }
    pub(crate) fn populate(&mut self, cfg: &Settings) -> Result<()> {
        *self.setup.borrow_mut() = Some(Setup::new(cfg).map_err(fail)?);
        self.chip_id_asked = None;
        let houses = sweepersim_gui_shared::scenes();
        let house = house_of(&houses, &cfg.scene.to_string_lossy());
        self.select("House", house)?;
        self.setup_house.set(house);
        self.path("Scene")?
            .SetText(&HSTRING::from(cfg.scene.as_os_str()))?;
        self.path("Record")?
            .SetText(&HSTRING::from(cfg.record.as_os_str()))?;
        for file in File::ALL {
            let path = file.of_settings(cfg);
            self.path(element(file))?
                .SetText(&HSTRING::from(path.as_os_str()))?;
        }
        get::<ComboBox>(&self.root, "Power")?.SetSelectedIndex(cfg.power as i32)?;
        self.show_setup()
    }
    fn read_settings(&self) -> Result<Settings> {
        let path = |key: &str| -> Result<PathBuf> {
            Ok(PathBuf::from(self.path(key)?.Text()?.to_string().trim()))
        };
        let mut cfg = Settings {
            scene: path("Scene")?,
            record: path("Record")?,
            ..Default::default()
        };
        // What was pasted a moment ago may not have been told yet.
        self.chip_id_typed()?;
        if let Some(setup) = self.setup.borrow().as_ref() {
            setup
                .apply(&mut cfg, |file| self.path_text(file))
                .map_err(fail)?;
        }
        cfg.power = cfg.board() && self.pick("Power")? == 1;
        Ok(cfg)
    }
    pub fn settings_page(&mut self, active: bool) -> Result<()> {
        for id in ["SessionBar", "Nav", "SessionDock", "StatusBar"] {
            self.show(id, !active)?;
        }
        self.show("Setup", active)?;
        self.show("ConfirmRemoval", false)?;
        self.show("SavedRow", false)?;
        if active {
            let file = board_file();
            self.off_thread(
                move || file.is_file(),
                |screen, there| screen.show("SavedRow", there),
            );
        }
        if active {
            use naui_winui3::Microsoft::UI::Xaml::FocusState;
            let _ = get::<Control>(&self.root, "House")?.Focus(FocusState::Programmatic);
        } else {
            // Space runs or pauses again, and does not open the settings.
            crate::panels::focus_play_after_the_click()?;
        }
        Ok(())
    }
    fn owner(&self) -> Result<isize> {
        let window = self.win.native_window().cast::<IWindowNative>()?;
        // SAFETY: `window` is the live window just cast.
        Ok(unsafe { window.WindowHandle()? }.0 as isize)
    }
    fn hint(&self, text: &str) -> Result<()> {
        get::<TextBlock>(&self.root, "Hint")?.SetText(&HSTRING::from(text))
    }
    /// Ask where, then write the scans or the events there.
    fn export(&mut self, scans: bool) -> Result<()> {
        let owner = self.owner()?;
        let kind = dialog_of(if scans { "ExportScan" } else { "ExportEvents" });
        self.off_thread(
            move || choose(owner, kind),
            move |screen, chosen| {
                let path = match chosen {
                    Ok(Some(path)) => path,
                    Ok(None) => return Ok(()),
                    Err(e) => {
                        screen.host.problem = e;
                        return Ok(());
                    }
                };
                let (mcu, linux) = screen.domains()?;
                let end = screen.analyzer_cursor.follow(&screen.root, &screen.sim)?;
                let csv = screen.sim.csv(scans, mcu, linux, end);
                screen.off_thread(
                    move || kind.export(path, &csv()),
                    |screen, written| {
                        if let Err(why) = written {
                            screen.host.problem = why;
                        }
                        Ok(())
                    },
                );
                Ok(())
            },
        );
        Ok(())
    }
    /// Ask for the path of the field `name`.
    fn pick_path(&mut self, name: &'static str) -> Result<()> {
        let owner = self.owner()?;
        let kind = dialog_of(name);
        self.off_thread(
            move || {
                let chosen = choose(owner, kind)?;
                match chosen {
                    Some(path) if kind == FileDialog::Recording => {
                        FileDialog::chosen_recording(path).map(Some)
                    }
                    chosen => Ok(chosen),
                }
            },
            move |screen, chosen| match chosen {
                Ok(Some(path)) => screen.path(name)?.SetText(&HSTRING::from(path.as_os_str())),
                Ok(None) => Ok(()),
                Err(e) => screen.hint(&e),
            },
        );
        Ok(())
    }
    /// Ask for a description file and read its robot.
    fn pick_robot(&mut self) -> Result<()> {
        let owner = self.owner()?;
        self.off_thread(
            move || {
                let chosen = choose(owner, FileDialog::Robot)?
                    .map(|file| file.to_string_lossy().into_owned());
                if let Some(file) = &chosen {
                    catalog::read(file)?;
                }
                Ok::<_, String>(chosen)
            },
            |screen, chosen| match chosen {
                Ok(Some(file)) => {
                    screen.change(Change::RobotFile(&file))?;
                    screen.show_setup()
                }
                Ok(None) => Ok(()),
                Err(e) => screen.hint(&e),
            },
        );
        Ok(())
    }
    /// A file dropped on the window or named on the command line. Not while
    /// the settings are open, which it is not for.
    pub(crate) fn open_dropped(&mut self, file: OpenedFile) -> Result<()> {
        if get::<UIElement>(&self.root, "Setup")?.Visibility()? == Visibility::Visible {
            return Ok(());
        }
        match file {
            OpenedFile::Scene(path) => {
                self.click("Sim")?;
                self.open_scene_file(path);
            }
            OpenedFile::Robot(path) => {
                let value = path.to_string_lossy().into_owned();
                self.off_thread(
                    move || catalog::read(&value).map(|()| value),
                    |screen, read| match read {
                        Ok(value) => {
                            screen.click("Settings")?;
                            screen.change(Change::RobotFile(&value))?;
                            screen.show_setup()
                        }
                        Err(why) => {
                            screen.host.problem = why;
                            Ok(())
                        }
                    },
                );
            }
        }
        Ok(())
    }
    /// Ask for a scene file and start a session in it.
    pub(crate) fn open_chooser(&mut self) -> Result<()> {
        let owner = self.owner()?;
        self.off_thread(
            move || choose(owner, FileDialog::Scene),
            |screen, chosen| {
                match chosen {
                    Ok(Some(file)) => screen.open_scene_file(file),
                    Ok(None) => {}
                    Err(e) => screen.host.problem = e,
                }
                Ok(())
            },
        );
        Ok(())
    }
    /// Put the bundled, default or empty value back into the field of `file`.
    fn put_back(&self, file: File) -> Result<()> {
        let back = self
            .setup
            .borrow()
            .as_ref()
            .and_then(|setup| setup.field(file, &self.path_text(file)).back);
        if let Some((_, path)) = back {
            self.path(element(file))?
                .SetText(&HSTRING::from(path.as_os_str()))?;
            self.show_setup()?;
        }
        Ok(())
    }
    pub fn settings_action(&mut self, cmd: &str) -> Result<()> {
        if let Some(name) = cmd.strip_prefix("Back").filter(|name| !name.is_empty()) {
            if let Some(file) = File::ALL.into_iter().find(|&file| element(file) == name) {
                return self.put_back(file);
            }
        }
        if matches!(cmd, "ExportScan" | "ExportEvents") {
            return self.export(cmd == "ExportScan");
        }
        let hint = get::<TextBlock>(&self.root, "Hint")?;
        let result = (|| -> Result<String> {
            match cmd {
                "Settings" => {
                    self.populate(&self.host.form().repeat())?;
                    self.settings_page(true)?;
                    return Ok(s::settings_goes_on());
                }
                "Cancel" | "Back" => self.settings_page(false)?,
                "SaveBoard" => {
                    let cfg = self.read_settings()?;
                    let file = board_file();
                    self.off_thread(
                        move || cfg.check().and_then(|()| cfg.save(&file)),
                        |screen, saved| {
                            if let Err(e) = saved {
                                return screen.hint(&e);
                            }
                            screen.show("SavedRow", true)?;
                            screen.show("ConfirmRemoval", false)?;
                            screen.hint(&s::settings_paths_saved())
                        },
                    );
                }
                "LoadBoard" => {
                    let file = board_file();
                    self.off_thread(
                        move || Settings::load_board(&file),
                        |screen, loaded| match loaded {
                            Ok(cfg) => screen.populate(&cfg),
                            Err(e) => screen.hint(&e),
                        },
                    );
                }
                "Forget" => {
                    self.show("SavedRow", false)?;
                    self.show("ConfirmRemoval", true)?;
                }
                "Keep" => {
                    self.show("SavedRow", true)?;
                    self.show("ConfirmRemoval", false)?;
                }
                "RemovePreset" => {
                    self.show("ConfirmRemoval", false)?;
                    let file = board_file();
                    self.off_thread(
                        move || match std::fs::remove_file(file) {
                            Err(e) if e.kind() != std::io::ErrorKind::NotFound => Err(e),
                            _ => Ok(()),
                        },
                        |screen, removed| match removed {
                            Ok(()) => screen.hint(&s::settings_paths_removed()),
                            Err(e) => screen.hint(&e.to_string()),
                        },
                    );
                }
                "Apply" => {
                    let cfg = self.read_settings()?;
                    self.off_thread(
                        move || cfg.check().map(|()| cfg),
                        |screen, checked| match checked {
                            Ok(cfg) => {
                                screen.settings_page(false)?;
                                screen.host.chosen.remember(&cfg);
                                screen.replace(cfg);
                                Ok(())
                            }
                            Err(e) => screen.hint(&e),
                        },
                    );
                }
                "PickRobot" => self.pick_robot()?,
                _ => {
                    for name in [
                        "Scene",
                        "Whole",
                        "Mcu",
                        "Nav",
                        "Flash",
                        "Boot",
                        "Kernel",
                        "LinuxImage",
                        "Record",
                    ] {
                        if cmd.strip_prefix("Pick") == Some(name) {
                            self.pick_path(name)?;
                        }
                    }
                }
            }
            Ok(s::settings_record_hint())
        })();
        hint.SetText(&HSTRING::from(
            result.unwrap_or_else(|e| e.message().to_string()),
        ))
    }
}
