// SPDX-License-Identifier: Apache-2.0
use super::*;
use naui_winui3::IWindowNative;
use naui_winui3::Microsoft::UI::Xaml::Controls::Control;
use naui_winui3::Microsoft::UI::Xaml::Controls::Primitives::ToggleButton;
use std::path::PathBuf;
use sweepersim_desktop::setup::{File, Setup};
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
        let houses = sweepersim_desktop::houses();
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
    /// The processors of the chosen robot, as `cfg` asks for them.
    fn load_setup(&self, robot: usize, cfg: &Settings) -> Result<()> {
        let entry = &sweepersim_desktop::model::ROBOTS[robot];
        let listed = sweepersim_desktop::catalog::robot(entry.name).map_err(fail)?;
        *self.setup.borrow_mut() = Some(Setup::new(listed, cfg));
        self.setup_robot.set(robot);
        Ok(())
    }
    /// Take what the reader changed on the page into the setup.
    fn take_choices(&self) -> Result<()> {
        let robot = self.pick("Robot")?;
        if robot != self.setup_robot.get() {
            let mut cfg = Settings::default();
            if let Some(setup) = self.setup.borrow().as_ref() {
                setup.apply(&mut cfg, |file| self.path_text(file));
            }
            return self.load_setup(robot, &cfg);
        }
        let mut setup = self.setup.borrow_mut();
        let Some(setup) = setup.as_mut() else {
            return Ok(());
        };
        let rows = setup.rows();
        for (i, row) in rows.iter().enumerate() {
            let picked = self.pick(combo(i, rows.len()))?;
            if picked != row.selected {
                setup.choose(i, picked);
                break;
            }
        }
        setup.map_saving = self.checked("MapSaving")?;
        setup.library_board = self.checked("LibraryBoard")?;
        Ok(())
    }
    /// Draw the setup: a picker for each slot and the files its choice takes.
    fn show_setup(&self) -> Result<()> {
        let setup = self.setup.borrow();
        let Some(setup) = setup.as_ref() else {
            return Ok(());
        };
        let rows = setup.rows();
        for name in ["McuKind", "ApKind"] {
            self.show(name, false)?;
        }
        for (i, row) in rows.iter().enumerate() {
            let name = combo(i, rows.len());
            let picker = get::<ComboBox>(&self.root, name)?;
            self.show(name, true)?;
            let slot = usize::from(name == "ApKind");
            // New items only when the lines change, not under a selection.
            if self.setup_options.borrow()[slot] != (row.title.clone(), row.options.clone()) {
                picker.SetHeader(&PropertyValue::CreateString(&HSTRING::from(&row.title))?)?;
                let items = picker.Items()?;
                items.Clear()?;
                for option in &row.options {
                    items.Append(&PropertyValue::CreateString(&HSTRING::from(option))?)?;
                }
                self.setup_options.borrow_mut()[slot] = (row.title.clone(), row.options.clone());
            }
            self.select(name, row.selected)?;
            get::<Control>(&self.root, name)?.SetIsEnabled(row.options.len() > 1)?;
        }
        let mut warning = None;
        for file in File::ALL {
            let shown = rows.iter().any(|row| row.files.contains(&file));
            self.show(&format!("{}Row", element(file)), shown)?;
            if shown && !self.path_text(file).as_os_str().is_empty() {
                warning = warning.or(setup.warning(file));
            }
        }
        self.block("FileWarning", warning.unwrap_or(""))?;
        self.show("FileWarning", warning.is_some())?;
        self.block("ProcessorNote", setup.libraries_only().unwrap_or(""))?;
        self.show("ProcessorNote", setup.libraries_only().is_some())?;
        self.show("MapSaving", setup.offers_map_saving())?;
        self.set_checked("MapSaving", setup.map_saving)?;
        self.show("LibraryBoard", setup.offers_library_board())?;
        self.set_checked("LibraryBoard", setup.library_board)?;
        let mut cfg = Settings::default();
        setup.apply(&mut cfg, |file| PathBuf::from(file.title()));
        self.show("BoardActions", cfg.board())?;
        self.show("Power", cfg.board())?;
        let libraries = !cfg.board()
            && rows.len() == 2
            && rows.iter().all(|row| {
                row.files
                    .iter()
                    .all(|f| matches!(f, File::McuLibrary | File::NavigationLibrary))
            });
        if libraries {
            self.suggest_libraries()?;
        }
        Ok(())
    }
    fn suggest_libraries(&self) -> Result<()> {
        let nav = self.path("Nav")?;
        let current = PathBuf::from(nav.Text()?.to_string());
        let suggested = Settings::suggested_nav(&current);
        if current != suggested {
            nav.SetText(&HSTRING::from(suggested.as_os_str()))?;
        }
        if suggested == Settings::native_library() {
            let mcu = self.path("Mcu")?;
            let value = PathBuf::from(mcu.Text()?.to_string());
            if value.as_os_str().is_empty() || value == sweepersim_desktop::library() {
                mcu.SetText(&HSTRING::from(suggested.as_os_str()))?;
            }
        }
        Ok(())
    }
    pub fn fields(&self) -> Result<()> {
        self.scene_choice()?;
        self.take_choices()?;
        self.show_setup()
    }
    fn populate(&self, cfg: &Settings) -> Result<()> {
        self.select("Robot", cfg.robot_index())?;
        let houses = sweepersim_desktop::houses();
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
        self.load_setup(cfg.robot_index(), cfg)?;
        self.show_setup()
    }
    fn read_settings(&self) -> Result<Settings> {
        let path = |key: &str| -> Result<PathBuf> {
            Ok(PathBuf::from(self.path(key)?.Text()?.to_string().trim()))
        };
        let mut cfg = Settings {
            scene: path("Scene")?,
            record: path("Record")?,
            robot: sweepersim_desktop::model::ROBOTS[self.pick("Robot")?].id,
            ..Default::default()
        };
        if let Some(setup) = self.setup.borrow().as_ref() {
            setup.apply(&mut cfg, |file| self.path_text(file));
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
                    .map(|e| format!("CSV export failed · {e}"))
                    .unwrap_or_default();
            }
            return Ok(());
        }
        let hint = get::<TextBlock>(&self.root, "Hint")?;
        let result = (|| -> Result<&str> {
            match cmd {
                "Settings" => {
                    self.populate(&self.sim.config.repeat())?;
                    self.settings_page(true)?;
                    return Ok("The current simulation continues until you start a new session.");
                }
                "Cancel" | "Back" => self.settings_page(false)?,
                "Example" => self.populate(&Settings::default_scene())?,
                "SaveBoard" => {
                    self.read_settings()?.save(&profile()).map_err(fail)?;
                    self.show("SavedRow", true)?;
                    self.show("ConfirmRemoval", false)?;
                    return Ok("Board paths saved for this account.");
                }
                "LoadBoard" => self.populate(&Settings::load(&profile()).map_err(fail)?)?,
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
                    return Ok("Board preset removed.");
                }
                "Apply" => {
                    let cfg = self.read_settings()?;
                    self.settings_page(false)?;
                    self.replace(cfg);
                }
                _ => {
                    if let Some(field) = cmd.strip_prefix("Pick") {
                        if let Some(value) = choose(&self.win, field)? {
                            self.path(field)?.SetText(&HSTRING::from(value))?;
                        }
                    }
                }
            }
            Ok("Choose a new file to record, or leave it blank.")
        })();
        hint.SetText(&HSTRING::from(
            result
                .map(str::to_string)
                .unwrap_or_else(|e| e.message().to_string()),
        ))
    }
}
