// SPDX-License-Identifier: Apache-2.0
//! The robot and processors of the session screen: the robot list, one row for
//! each slot as the engine's catalog lists them, and what follows from the
//! choices. It holds no rule of its own about any robot.
use crate::{
    assets::ROBOTS,
    beside,
    catalog::{Form, Kind, Processor, Robot},
    Result, Settings,
};
use std::path::{Path, PathBuf};

/// A file a row asks for.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum File {
    McuLibrary,
    NavigationLibrary,
    McuImage,
    BootDirectory,
    Kernel,
    LinuxImage,
}
impl File {
    pub const ALL: [File; 6] = [
        File::McuLibrary,
        File::NavigationLibrary,
        File::McuImage,
        File::BootDirectory,
        File::Kernel,
        File::LinuxImage,
    ];
    pub fn title(self) -> &'static str {
        match self {
            File::McuLibrary => "MCU library",
            File::NavigationLibrary => "Navigation library",
            File::McuImage => "MCU flash image",
            File::BootDirectory => "Linux boot directory",
            File::Kernel => "Linux kernel (optional)",
            File::LinuxImage => "Flash image",
        }
    }
    /// What the screen says while a needed file is empty; the kernel never is.
    fn missing(self) -> &'static str {
        match self {
            File::McuLibrary => "Choose an MCU library.",
            File::NavigationLibrary => "Choose a navigation library.",
            File::McuImage => "Choose an MCU flash image.",
            File::BootDirectory => "Choose a Linux boot directory.",
            File::LinuxImage | File::Kernel => "Choose a flash image.",
        }
    }
    /// The catalog's name of an image file.
    fn of(name: &str) -> Option<File> {
        match name {
            "flash" => Some(File::McuImage),
            "boot_directory" => Some(File::BootDirectory),
            "kernel" => Some(File::Kernel),
            "flash_image" => Some(File::LinuxImage),
            _ => None,
        }
    }
    /// Where the settings keep it.
    pub fn of_settings(self, cfg: &Settings) -> &PathBuf {
        let all = [&cfg.mcu, &cfg.nav, &cfg.flash, &cfg.boot, &cfg.kernel];
        all.get(self as usize).copied().unwrap_or(&cfg.linux_image)
    }
}

/// What fills a slot: a library, a form of the chip's image, or nothing while
/// the motion processor runs alone.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Fill {
    Library,
    Image(usize),
    Bench,
}
/// The fill with its image form left open, as the engine's sets name it.
fn kind(fill: Fill) -> Fill {
    match fill {
        Fill::Image(_) => Fill::Image(0),
        other => other,
    }
}

/// The two slots: the motion processor, then the navigating one.
const MOTION: usize = 0;
const LINUX: usize = 1;

/// One processor's picker.
pub struct Row {
    pub title: String,
    pub options: Vec<String>,
    pub selected: usize,
}

/// What the reader changes on the screen, apart from the files.
pub enum Change<'a> {
    /// Line `.1` of the picker of row `.0`.
    Processor(usize, usize),
    LibraryBoard(bool),
    /// A line of the robot list.
    Robot(usize),
    /// A description file of the user's own.
    RobotFile(&'a str),
}

pub struct Setup {
    robot: Robot,
    /// What `--robot` takes for it.
    value: String,
    /// The user's description file, listed after the built-in robots.
    own: Option<String>,
    /// The choices, also while the robot does not offer them.
    fills: [Fill; 2],
    library_board: bool,
    pub map_saving: bool,
    /// Where the example libraries are, and the profile of the SIL one.
    examples: (PathBuf, Option<u32>),
}

impl Setup {
    /// The screen as `cfg` asks for it.
    pub fn new(cfg: &Settings) -> Result<Self> {
        let value = cfg.robot_value().to_owned();
        let profile = profile_of(&Settings::native_library());
        let mut setup = Self {
            robot: crate::catalog::robot(&value)?,
            own: sweepersim_robots::by_name(&value)
                .is_none()
                .then(|| value.clone()),
            value,
            fills: [Fill::Library; 2],
            library_board: cfg.board() && cfg.linux_library && cfg.flash.as_os_str().is_empty(),
            map_saving: cfg.map_saving,
            examples: (crate::output(), profile),
        };
        if !cfg.flash.as_os_str().is_empty() {
            setup.fills[MOTION] = Fill::Image(0);
        }
        if cfg.bench() {
            setup.fills[LINUX] = Fill::Bench;
        } else if !cfg.linux_image.as_os_str().is_empty() {
            setup.fills[LINUX] = setup.form_with(File::LinuxImage);
        } else if !cfg.boot.as_os_str().is_empty() {
            setup.fills[LINUX] = setup.form_with(File::BootDirectory);
        }
        Ok(setup)
    }

    /// The lines of the robot picker and the chosen one.
    pub fn robots(&self) -> (Vec<String>, usize) {
        let own = self.own.iter().map(|value| {
            let name = Path::new(value).file_name();
            name.map_or_else(|| value.clone(), |n| n.to_string_lossy().into_owned())
        });
        let lines = ROBOTS.iter().map(|r| r.app_title.to_owned()).chain(own);
        let chosen = ROBOTS.iter().position(|r| r.name == self.value);
        (lines.collect(), chosen.unwrap_or(ROBOTS.len()))
    }

    /// Make a change and say which library fields to fill or empty for it; the
    /// engine's sentence when it refuses a robot.
    pub fn change(
        &mut self,
        change: Change,
        path: impl Fn(File) -> PathBuf,
    ) -> Result<Vec<(File, PathBuf)>> {
        let before = (self.value.clone(), self.fills, self.library_board);
        let robot = match change {
            Change::Processor(row, option) => {
                self.choose(row, option);
                None
            }
            Change::LibraryBoard(on) => {
                self.library_board = on;
                None
            }
            Change::Robot(line) => {
                let built_in = ROBOTS.get(line).map(|r| r.name.to_owned());
                built_in.or_else(|| self.own.clone())
            }
            Change::RobotFile(file) => Some(file.to_owned()),
        };
        // A refused robot changes nothing; another one keeps the choices.
        if let Some(value) = robot {
            self.robot = crate::catalog::robot(&value)?;
            if sweepersim_robots::by_name(&value).is_none() {
                self.own = Some(value.clone());
            }
            self.value = value;
        }
        if before == (self.value.clone(), self.fills, self.library_board) {
            return Ok(Vec::new());
        }
        Ok(self.suggestions(path))
    }

    fn processor(&self, slot: usize) -> Option<&Processor> {
        self.robot
            .processors
            .iter()
            .find(|p| (p.role == "motion") == (slot == MOTION))
    }

    /// The slots the robot has, the motion processor first.
    fn slots(&self) -> impl Iterator<Item = usize> + '_ {
        [MOTION, LINUX]
            .into_iter()
            .filter(|&slot| self.processor(slot).is_some())
    }

    fn forms(&self, slot: usize) -> &[Form] {
        self.processor(slot).map_or(&[][..], |p| &p.images)
    }

    fn form_with(&self, file: File) -> Fill {
        self.forms(LINUX)
            .iter()
            .position(|f| f.files.iter().any(|name| File::of(name) == Some(file)))
            .map_or(Fill::Library, Fill::Image)
    }

    /// The engine's sets as the two rows show them, and the bench.
    fn offered(&self) -> Vec<[Fill; 2]> {
        let sets = self.robot.choices.iter().map(|choice| {
            [MOTION, LINUX].map(|slot| {
                match self.processor(slot).and_then(|p| choice.get(&p.slot)) {
                    Some(Kind::Image) => Fill::Image(0),
                    _ => Fill::Library,
                }
            })
        });
        let bench = self
            .robot
            .mcu_bench
            .then_some([Fill::Image(0), Fill::Bench]);
        sets.chain(bench).collect()
    }

    /// The choices, or two libraries where the robot does not offer them.
    fn effective(&self) -> [Fill; 2] {
        if self.offered().contains(&self.fills.map(kind)) {
            self.fills
        } else {
            [Fill::Library; 2]
        }
    }

    /// The lines of a slot's picker.
    fn options(&self, slot: usize) -> Vec<(Fill, &'static str)> {
        let offered = self.offered();
        let has = |fill| offered.iter().any(|set| set[slot] == fill);
        let mut options = Vec::new();
        if has(Fill::Library) {
            let title = ["Native library", "Native navigation library"][slot];
            options.push((Fill::Library, title));
        }
        if has(Fill::Image(0)) {
            for (i, form) in self.forms(slot).iter().enumerate() {
                let linux = form.files.iter().any(|f| f == "boot_directory");
                let title = if linux {
                    "Emulated, from a Linux boot directory"
                } else {
                    "Emulated, from a flash image"
                };
                options.push((Fill::Image(i), title));
            }
        }
        if has(Fill::Bench) {
            options.push((Fill::Bench, "Not simulated (MCU bench)"));
        }
        options
    }

    fn form(&self, slot: usize) -> Option<&Form> {
        let forms = self.forms(slot);
        match self.effective()[slot] {
            Fill::Image(i) => forms.get(i).or(forms.first()),
            _ => None,
        }
    }

    /// The files the chosen form of a slot takes, the needed one first.
    fn files(&self, slot: usize) -> Vec<File> {
        match self.effective()[slot] {
            Fill::Library => vec![[File::McuLibrary, File::NavigationLibrary][slot]],
            Fill::Image(_) => self.form(slot).map_or_else(Vec::new, |form| {
                form.files.iter().filter_map(|f| File::of(f)).collect()
            }),
            Fill::Bench => Vec::new(),
        }
    }

    pub fn shows(&self, file: File) -> bool {
        self.slots().any(|slot| self.files(slot).contains(&file))
    }

    pub fn rows(&self) -> Vec<Row> {
        self.slots()
            .filter_map(|slot| {
                let options = self.options(slot);
                let fill = self.effective()[slot];
                Some(Row {
                    title: title(self.processor(slot)?),
                    selected: options.iter().position(|o| o.0 == fill).unwrap_or(0),
                    options: options.into_iter().map(|o| o.1.to_owned()).collect(),
                })
            })
            .collect()
    }

    /// Choose line `option` of row `row`; the other processor follows where the
    /// two must match.
    fn choose(&mut self, row: usize, option: usize) {
        let Some(slot) = self.slots().nth(row) else {
            return;
        };
        let Some(&(fill, _)) = self.options(slot).get(option) else {
            return;
        };
        let mut fills = self.effective();
        fills[slot] = fill;
        let offered = self.offered();
        if !offered.contains(&fills.map(kind)) {
            if let Some(set) = offered.iter().find(|set| set[slot] == kind(fill)) {
                fills[1 - slot] = set[1 - slot];
            }
        }
        self.fills = fills;
    }

    /// Why the robot's rows offer libraries only.
    pub fn libraries_only(&self) -> Option<&str> {
        self.robot.libraries_only.as_deref()
    }

    /// Libraries may take the processors' places on the emulated board.
    pub fn offers_library_board(&self) -> bool {
        self.effective() == [Fill::Library; 2]
            && self
                .robot
                .choices
                .iter()
                .any(|c| c.values().all(|k| *k == Kind::ProcessorLibrary))
    }

    pub fn library_board(&self) -> bool {
        self.library_board
    }

    /// The session runs on the emulated board.
    pub fn is_board(&self) -> bool {
        match self.effective() {
            [_, Fill::Image(_)] => true,
            [mcu, Fill::Library] => {
                mcu != Fill::Library || self.library_board && self.offers_library_board()
            }
            [_, Fill::Bench] => false,
        }
    }

    pub fn offers_map_saving(&self) -> bool {
        self.form(LINUX).is_some_and(|f| f.map_saving)
    }

    /// What to show once the Linux processor's needed file is chosen.
    pub fn warning(&self, path: impl Fn(File) -> PathBuf) -> Option<&str> {
        let chosen = !path(*self.files(LINUX).first()?).as_os_str().is_empty();
        self.form(LINUX)?.warning.as_deref().filter(|_| chosen)
    }

    /// The library fields a change touches: those that are empty or hold an
    /// example that no longer fits get the one that does, if it is there.
    fn suggestions(&self, path: impl Fn(File) -> PathBuf) -> Vec<(File, PathBuf)> {
        let (folder, profile) = &self.examples;
        let [fw, any, board_linux] = [
            "sweepersim_fw_s50",
            "native_firmware_example",
            "sweepersim_node_s50_ap",
        ]
        .map(|name| beside(folder, name));
        let board = self.is_board();
        let sil = if *profile == Some(self.robot.profile) {
            vec![&fw, &any]
        } else {
            vec![&any]
        };
        let fitting = |file| match file {
            File::McuLibrary if board => vec![&fw],
            // The board examples have no part for one processor that does all.
            _ if self.processor(MOTION).is_none() && file == File::NavigationLibrary => Vec::new(),
            _ if board => vec![&board_linux],
            _ => sil.clone(),
        };
        [File::McuLibrary, File::NavigationLibrary]
            .into_iter()
            .filter(|&file| self.shows(file))
            .filter_map(|file| {
                let current = path(file);
                let fitting = fitting(file);
                let example = [&fw, &any, &board_linux].contains(&&current);
                let replace =
                    current.as_os_str().is_empty() || example && !fitting.contains(&&current);
                let new = fitting.into_iter().find(|f| f.is_file());
                let new = new.cloned().unwrap_or_default();
                (replace && new != current).then_some((file, new))
            })
            .collect()
    }

    /// Put the robot, the choices and their files into `cfg`; the sentence for
    /// the first needed file that is empty.
    pub fn apply(&self, cfg: &mut Settings, path: impl Fn(File) -> PathBuf) -> Result<()> {
        [
            cfg.mcu,
            cfg.nav,
            cfg.flash,
            cfg.boot,
            cfg.kernel,
            cfg.linux_image,
        ] = File::ALL.map(|file| {
            let shown = self.shows(file);
            shown.then(|| path(file)).unwrap_or_default()
        });
        cfg.robot = self.value.clone();
        cfg.linux_library = self.effective()[LINUX] == Fill::Library && self.is_board();
        cfg.map_saving = self.map_saving && self.offers_map_saving();
        // The Linux processor of a board is asked for first.
        let mut order = [MOTION, LINUX];
        if self.is_board() {
            order.reverse();
        }
        let empty = order
            .into_iter()
            .filter(|&slot| self.processor(slot).is_some())
            .filter_map(|slot| self.files(slot).first().copied())
            .find(|&file| path(file).as_os_str().is_empty());
        empty.map_or(Ok(()), |file| Err(file.missing().into()))
    }
}

/// The firmware profile a SIL library says it is for.
fn profile_of(library: &Path) -> Option<u32> {
    // SAFETY: an example library of this package, and the symbol has the type
    // the firmware interface gives it.
    unsafe {
        let library = libloading::Library::new(library).ok()?;
        let profile = library
            .get::<unsafe extern "C" fn() -> u32>(b"sweepersim_fw_profile_v1\0")
            .ok()?;
        Some(profile())
    }
}

/// The title of a processor's picker, from what the catalog tells of it.
fn title(p: &Processor) -> String {
    let name = match p.linux {
        Some(true) => "Linux processor".to_owned(),
        Some(false) => "MCU".to_owned(),
        None => format!("Processor {}", p.slot),
    };
    let core = p.core.as_ref().map(|c| format!("({c})"));
    let chip = [p.chip.clone(), core]
        .into_iter()
        .flatten()
        .collect::<Vec<_>>()
        .join(" ");
    if chip.is_empty() {
        name
    } else {
        format!("{name} · {chip}")
    }
}

#[cfg(test)]
mod tests;
