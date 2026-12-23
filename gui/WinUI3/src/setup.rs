// SPDX-License-Identifier: Apache-2.0
use super::*;
use naui_winui3::IWindowNative;
use naui_winui3::Microsoft::UI::Xaml::Controls::Control;
use std::path::PathBuf;
use windows::Win32::{
    System::Com::{CoCreateInstance, CoTaskMemFree, CLSCTX_INPROC_SERVER},
    UI::Shell::{
        FileOpenDialog, FileSaveDialog, IFileDialog, FOS_FORCEFILESYSTEM, FOS_PATHMUSTEXIST,
        FOS_PICKFOLDERS, SIGDN_FILESYSPATH,
    },
};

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
    /// The session kind the processor choices stand for: 0 native libraries,
    /// 1 emulated board, 2 MCU bench.
    fn mode(&self) -> Result<usize> {
        Ok(match (self.pick("McuKind")?, self.pick("ApKind")?) {
            (0, _) => 0,
            (_, 1) => 1,
            _ => 2,
        })
    }
    fn select(&self, name: &str, index: usize) -> Result<()> {
        if self.pick(name)? != index {
            get::<ComboBox>(&self.root, name)?.SetSelectedIndex(index as i32)?;
        }
        Ok(())
    }
    /// Keep the house list, the scene path and the two processors consistent.
    fn choices(&self) -> Result<()> {
        let [house, mcu, ap] = self.setup_choices.get();
        let houses = sweepersim_desktop::houses();
        let path = self.path("Scene")?;
        let now = self.pick("House")?;
        if now != house && now < houses.len() {
            path.SetText(&HSTRING::from(houses[now].1.as_os_str()))?;
        } else {
            let text = PathBuf::from(path.Text()?.to_string());
            let found = houses.iter().position(|h| h.1 == text);
            // "Other scene file" stays chosen until a path is typed or browsed.
            self.select("House", found.unwrap_or(houses.len()))?;
        }
        let emulation = sweepersim_desktop::model::ROBOTS
            .get(self.pick("Robot")?)
            .is_some_and(|r| sweepersim_desktop::emulates(r.name));
        for name in ["McuEmulated", "ApEmulated", "ApNone"] {
            get::<Control>(&self.root, name)?.SetIsEnabled(emulation)?;
        }
        if !emulation {
            self.select("McuKind", 0)?;
            self.select("ApKind", 0)?;
        } else if self.pick("ApKind")? != ap {
            // Libraries run both processors; emulation needs an emulated MCU.
            self.select("McuKind", usize::from(self.pick("ApKind")? != 0))?;
        } else if self.pick("McuKind")? != mcu {
            self.select("ApKind", usize::from(self.pick("McuKind")? != 0))?;
        }
        self.setup_choices.set([
            self.pick("House")?,
            self.pick("McuKind")?,
            self.pick("ApKind")?,
        ]);
        self.block(
            "ProcessorNote",
            if emulation {
                "Libraries stand in for both processors. An emulated R16 needs the emulated STM32."
            } else {
                "This robot runs native libraries only; emulated processors exist for the Roborock S50."
            },
        )
    }
    pub fn fields(&self) -> Result<()> {
        self.choices()?;
        let mode = self.mode()?;
        for (name, show) in [
            ("Mcu", mode == 0),
            ("Nav", mode == 0),
            ("Flash", matches!(mode, 1 | 2)),
            ("Boot", mode == 1),
            ("Kernel", mode == 1),
        ] {
            self.show(&format!("{name}Row"), show)?;
        }
        if self.setup_mode.replace(Some(mode)) != Some(mode) && mode == 0 {
            let nav = self.path("Nav")?;
            let current = PathBuf::from(nav.Text()?.to_string());
            let suggested = Settings::suggested_nav(&current);
            if current != suggested {
                nav.SetText(&HSTRING::from(suggested.as_os_str()))?;
            }
            if mode == 0 && suggested == Settings::native_library() {
                let mcu = self.path("Mcu")?;
                let value = PathBuf::from(mcu.Text()?.to_string());
                if value.as_os_str().is_empty() || value == sweepersim_desktop::library() {
                    mcu.SetText(&HSTRING::from(suggested.as_os_str()))?;
                }
            }
        }
        self.show("BoardActions", mode == 1)?;
        self.show("Power", mode == 1)
    }
    fn populate(&self, cfg: &Settings) -> Result<()> {
        let (mcu, ap) = if cfg.board() {
            (1, 1)
        } else if cfg.bench() {
            (1, 2)
        } else {
            (0, 0)
        };
        self.select("Robot", cfg.robot_index())?;
        self.select("McuKind", mcu)?;
        self.select("ApKind", ap)?;
        let houses = sweepersim_desktop::houses();
        let house = houses.iter().position(|h| h.1 == cfg.scene);
        let house = house.unwrap_or(houses.len());
        self.select("House", house)?;
        self.setup_choices.set([house, mcu, ap]);
        for (name, path) in [
            ("Scene", &cfg.scene),
            ("Mcu", &cfg.mcu),
            ("Nav", &cfg.nav),
            ("Flash", &cfg.flash),
            ("Boot", &cfg.boot),
            ("Kernel", &cfg.kernel),
            ("Record", &cfg.record),
        ] {
            self.path(name)?.SetText(&HSTRING::from(path.as_os_str()))?;
        }
        get::<ComboBox>(&self.root, "Power")?.SetSelectedIndex(cfg.power as i32)?;
        self.fields()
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
        match self.mode()? {
            0 => {
                cfg.mcu = path("Mcu")?;
                cfg.nav = path("Nav")?;
            }
            mode => {
                cfg.flash = path("Flash")?;
                if !cfg.flash.is_file() {
                    return Err(fail("Choose an STM32 image"));
                }
                if mode == 1 {
                    cfg.boot = path("Boot")?;
                    cfg.kernel = path("Kernel")?;
                    cfg.power = self.pick("Power")? == 1;
                    cfg.validate_board().map_err(fail)?;
                }
            }
        }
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
