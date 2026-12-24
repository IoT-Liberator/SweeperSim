// SPDX-License-Identifier: Apache-2.0
use super::*;
use naui_winui3::IWindowNative;
use naui_winui3::Microsoft::UI::Xaml::Controls::Control;
use naui_winui3::Microsoft::UI::Xaml::Controls::Primitives::ToggleButton;
use std::path::PathBuf;
use sweepersim_gui_shared::setup::{Change, File, Setup};
use windows::Foundation::{IReference, PropertyValue};
use windows::Win32::{
    System::Com::{CoCreateInstance, CoTaskMemFree, CLSCTX_INPROC_SERVER},
    UI::Shell::{
        FileOpenDialog, FileSaveDialog, IFileDialog, FOS_FORCEFILESYSTEM, FOS_PATHMUSTEXIST,
        FOS_PICKFOLDERS, SIGDN_FILESYSPATH,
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
/// The picker of row `row`: a robot with one processor has the Linux one only.
fn combo(row: usize, rows: usize) -> &'static str {
    if row == 0 && rows == 2 {
        "McuKind"
    } else {
        "ApKind"
    }
}
fn profile() -> PathBuf {
    PathBuf::from(std::env::var_os("LOCALAPPDATA").unwrap_or_default())
        .join("SweeperSim/board.json")
}
fn choose(win: &Window, field: &str) -> Result<Option<String>> {
    unsafe {
        let owner = win
            .native_window()
            .cast::<IWindowNative>()?
            .WindowHandle()?;
        let dlg: IFileDialog = CoCreateInstance(
            if matches!(field, "Record" | "ExportScan" | "ExportEvents") {
                &FileSaveDialog
            } else {
                &FileOpenDialog
            },
            None,
            CLSCTX_INPROC_SERVER,
        )?;
        let mut flags = dlg.GetOptions()? | FOS_FORCEFILESYSTEM | FOS_PATHMUSTEXIST;
        if field == "Boot" {
            flags |= FOS_PICKFOLDERS;
        }
        if field.starts_with("Export") {
            dlg.SetDefaultExtension(windows_core::w!("csv"))?;
            dlg.SetFileName(if field == "ExportScan" {
                windows_core::w!("lidar.csv")
            } else {
                windows_core::w!("events.csv")
            })?;
        }
        dlg.SetOptions(flags)?;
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
        value.map(Some).map_err(fail)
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
    fn set_checked(&self, key: &str, on: bool) -> Result<()> {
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
        if now != self.setup_house.get() && now < houses.len() {
            path.SetText(&HSTRING::from(houses[now].1.as_os_str()))?;
        } else {
            let text = PathBuf::from(path.Text()?.to_string());
            let found = houses.iter().position(|h| h.1 == text);
            // "Other scene file" stays chosen until a path is typed or browsed.
            self.select("House", found.unwrap_or(houses.len()))?;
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
            let (robot, board) = (self.pick("Robot")?, self.checked("LibraryBoard")?);
            let whole = self.checked("WholeRobot")?;
            let rows = setup.rows();
            let mut picked = None;
            for (i, row) in rows.iter().enumerate() {
                let option = self.pick(combo(i, rows.len()))?;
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
        let rows = setup.rows();
        let count = rows.len();
        for name in ["McuKind", "ApKind"] {
            self.show(name, false)?;
        }
        for (i, row) in rows.into_iter().enumerate() {
            let name = combo(i, count);
            self.show(name, true)?;
            get::<Control>(&self.root, name)?.SetIsEnabled(row.options.len() > 1)?;
            let slot = usize::from(name == "ApKind");
            self.set_lines(name, slot, &row.title, row.options, row.selected)?;
        }
        for file in File::ALL {
            self.show(&format!("{}Row", element(file)), setup.shows(file))?;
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
        self.set_checked("LibraryBoard", setup.library_board())?;
        self.show("BoardActions", setup.is_board())?;
        self.show("Power", setup.is_board())
    }
    pub fn fields(&self) -> Result<()> {
        self.scene_choice()?;
        self.take_choices()?;
        self.show_setup()
    }
    fn populate(&self, cfg: &Settings) -> Result<()> {
        *self.setup.borrow_mut() = Some(Setup::new(cfg).map_err(fail)?);
        let houses = sweepersim_gui_shared::scenes();
        let house = houses.iter().position(|h| h.1 == cfg.scene);
        let house = house.unwrap_or(houses.len());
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
        if let Some(setup) = self.setup.borrow().as_ref() {
            setup
                .apply(&mut cfg, |file| self.path_text(file))
                .map_err(fail)?;
        }
        cfg.power = cfg.board() && self.pick("Power")? == 1;
        cfg.check().map_err(fail)?;
        Ok(cfg)
    }
    pub fn settings_page(&self, active: bool) -> Result<()> {
        for id in ["SessionBar", "Nav", "SessionDock"] {
            self.show(id, !active)?;
        }
        self.show("Setup", active)?;
        self.show("ConfirmRemoval", false)?;
        self.show("SavedRow", active && profile().is_file())?;
        if active {
            use naui_winui3::Microsoft::UI::Xaml::FocusState;
            let _ = get::<Control>(&self.root, "House")?.Focus(FocusState::Programmatic);
        }
        Ok(())
    }
    pub fn settings_action(&mut self, cmd: &str) -> Result<()> {
        if matches!(cmd, "ExportScan" | "ExportEvents") {
            if let Some(path) = choose(&self.win, cmd)? {
                let (mcu, linux) = self.domains()?;
                let end = self
                    .sim
                    .review_tick(get::<Slider>(&self.root, "Review")?.Value()? / 1000.);
                let data = self.sim.csv(cmd == "ExportScan", mcu, linux, end);
                self.problem = std::fs::write(path, data)
                    .err()
                    .map(|e| s::error_csv(&e.to_string()))
                    .unwrap_or_default();
            }
            return Ok(());
        }
        let hint = get::<TextBlock>(&self.root, "Hint")?;
        let result = (|| -> Result<String> {
            match cmd {
                "Settings" => {
                    self.populate(&self.sim.config.repeat())?;
                    self.settings_page(true)?;
                    return Ok(s::settings_goes_on());
                }
                "Cancel" | "Back" => self.settings_page(false)?,
                "Example" => {
                    let mut cfg = Settings::default_scene();
                    cfg.fill_offered();
                    self.populate(&cfg)?
                }
                "SaveBoard" => {
                    let cfg = self.read_settings()?;
                    let file = profile();
                    self.off_thread(
                        move || cfg.save(&file),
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
                    let file = profile();
                    self.off_thread(
                        move || load_board(&file),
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
                    if profile().is_file() {
                        std::fs::remove_file(profile()).map_err(fail)?;
                    }
                    return Ok(s::settings_paths_removed());
                }
                "Apply" => {
                    let cfg = self.read_settings()?;
                    self.settings_page(false)?;
                    self.replace(cfg);
                }
                "PickRobot" => {
                    if let Some(file) = choose(&self.win, "Robot")? {
                        self.change(Change::RobotFile(&file))?;
                        self.show_setup()?;
                    }
                }
                _ => {
                    if let Some(field) = cmd.strip_prefix("Pick") {
                        if let Some(value) = choose(&self.win, field)? {
                            self.path(field)?.SetText(&HSTRING::from(value))?;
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
