// SPDX-License-Identifier: Apache-2.0
//! The processors of the session screen: one row for each slot, as the engine's
//! catalog lists them. It holds no rule of its own about any robot.
use crate::{
    catalog::{Form, Kind, Processor, Robot},
    Settings,
};
use std::path::PathBuf;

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
        match self {
            File::McuLibrary => &cfg.mcu,
            File::NavigationLibrary => &cfg.nav,
            File::McuImage => &cfg.flash,
            File::BootDirectory => &cfg.boot,
            File::Kernel => &cfg.kernel,
            File::LinuxImage => &cfg.linux_image,
        }
    }
    fn set(self, cfg: &mut Settings, path: PathBuf) {
        *match self {
            File::McuLibrary => &mut cfg.mcu,
            File::NavigationLibrary => &mut cfg.nav,
            File::McuImage => &mut cfg.flash,
            File::BootDirectory => &mut cfg.boot,
            File::Kernel => &mut cfg.kernel,
            File::LinuxImage => &mut cfg.linux_image,
        } = path;
    }
}

/// What fills a slot: a library, a form of the chip's image, or nothing while
/// the motion processor runs alone.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Fill {
    Library,
    Image(usize),
    Bench,
}

/// One processor's picker and the files its choice takes.
pub struct Row {
    pub title: String,
    pub options: Vec<String>,
    pub selected: usize,
    pub files: Vec<File>,
}

/// The kinds of the two processors, before a form is chosen.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Sides {
    motion: Side,
    navigation: Side,
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Side {
    Library,
    Image,
    Bench,
}
fn side(fill: Fill) -> Side {
    match fill {
        Fill::Library => Side::Library,
        Fill::Image(_) => Side::Image,
        Fill::Bench => Side::Bench,
    }
}

pub struct Setup {
    robot: Robot,
    mcu: Fill,
    linux: Fill,
    /// With two libraries: each takes its processor's place on the emulated
    /// board.
    pub library_board: bool,
    pub map_saving: bool,
}

impl Setup {
    /// The screen as `cfg` asks for it.
    pub fn new(robot: Robot, cfg: &Settings) -> Self {
        let mut setup = Self {
            robot,
            mcu: Fill::Library,
            linux: Fill::Library,
            library_board: cfg.board() && cfg.linux_library && cfg.flash.as_os_str().is_empty(),
            map_saving: cfg.map_saving,
        };
        if !cfg.flash.as_os_str().is_empty() {
            setup.mcu = Fill::Image(0);
        }
        if cfg.bench() {
            setup.linux = Fill::Bench;
        } else if !cfg.linux_image.as_os_str().is_empty() {
            setup.linux = setup.form_with(File::LinuxImage);
        } else if !cfg.boot.as_os_str().is_empty() {
            setup.linux = setup.form_with(File::BootDirectory);
        }
        setup
    }

    fn processor(&self, motion: bool) -> Option<&Processor> {
        self.robot
            .processors
            .iter()
            .find(|p| (p.role == "motion") == motion)
    }

    fn form_with(&self, file: File) -> Fill {
        let forms = self.processor(false).map_or(&[][..], |p| &p.images);
        forms
            .iter()
            .position(|f| f.files.iter().any(|name| File::of(name) == Some(file)))
            .map_or(Fill::Library, Fill::Image)
    }

    /// The engine's sets as the two rows show them, and the bench.
    fn offered(&self) -> Vec<Sides> {
        let kind = |motion: bool, choice: &std::collections::BTreeMap<String, Kind>| match self
            .processor(motion)
            .and_then(|p| choice.get(&p.slot))
        {
            Some(Kind::Image) => Side::Image,
            _ => Side::Library,
        };
        let mut sets = Vec::new();
        for choice in &self.robot.choices {
            let set = Sides {
                motion: kind(true, choice),
                navigation: kind(false, choice),
            };
            if !sets.contains(&set) {
                sets.push(set);
            }
        }
        if self.robot.mcu_bench {
            sets.push(Sides {
                motion: Side::Image,
                navigation: Side::Bench,
            });
        }
        sets
    }

    /// The choice, or two libraries where the robot does not offer it.
    fn effective(&self) -> (Fill, Fill) {
        let chosen = Sides {
            motion: side(self.mcu),
            navigation: side(self.linux),
        };
        if self.offered().contains(&chosen) {
            (self.mcu, self.linux)
        } else {
            (Fill::Library, Fill::Library)
        }
    }

    /// The lines of a slot's picker.
    fn options(&self, motion: bool) -> Vec<(Fill, &'static str)> {
        let offered = self.offered();
        let has = |side: Side| {
            offered
                .iter()
                .any(|s| side == if motion { s.motion } else { s.navigation })
        };
        let mut options = Vec::new();
        if has(Side::Library) {
            let title = if motion {
                "Native library"
            } else {
                "Native navigation library"
            };
            options.push((Fill::Library, title));
        }
        if has(Side::Image) {
            let forms = self.processor(motion).map_or(&[][..], |p| &p.images);
            for (i, form) in forms.iter().enumerate() {
                let linux = form.files.iter().any(|f| f == "boot_directory");
                let title = if linux {
                    "Emulated, from a Linux boot directory"
                } else {
                    "Emulated, from a flash image"
                };
                options.push((Fill::Image(i), title));
            }
        }
        if has(Side::Bench) {
            options.push((Fill::Bench, "Not simulated (MCU bench)"));
        }
        options
    }

    fn form(&self, motion: bool) -> Option<&Form> {
        let (mcu, linux) = self.effective();
        match if motion { mcu } else { linux } {
            Fill::Image(i) => self.processor(motion)?.images.get(i),
            _ => None,
        }
    }

    fn files(&self, motion: bool) -> Vec<File> {
        let (mcu, linux) = self.effective();
        match if motion { mcu } else { linux } {
            Fill::Library if motion => vec![File::McuLibrary],
            Fill::Library => vec![File::NavigationLibrary],
            Fill::Image(_) => self.form(motion).map_or_else(Vec::new, |form| {
                form.files.iter().filter_map(|f| File::of(f)).collect()
            }),
            Fill::Bench => Vec::new(),
        }
    }

    /// The slots the robot has, the motion processor first.
    fn slots(&self) -> impl Iterator<Item = bool> + '_ {
        [true, false]
            .into_iter()
            .filter(|&motion| self.processor(motion).is_some())
    }

    pub fn rows(&self) -> Vec<Row> {
        let (mcu, linux) = self.effective();
        self.slots()
            .filter_map(|motion| {
                let p = self.processor(motion)?;
                let options = self.options(motion);
                let fill = if motion { mcu } else { linux };
                Some(Row {
                    title: title(p),
                    selected: options.iter().position(|o| o.0 == fill).unwrap_or(0),
                    options: options.into_iter().map(|o| o.1.to_owned()).collect(),
                    files: self.files(motion),
                })
            })
            .collect()
    }

    /// Choose line `option` of row `row`; the other processor follows where the
    /// two must match.
    pub fn choose(&mut self, row: usize, option: usize) {
        let Some(motion) = self.slots().nth(row) else {
            return;
        };
        let Some(&(fill, _)) = self.options(motion).get(option) else {
            return;
        };
        (self.mcu, self.linux) = self.effective();
        *(if motion {
            &mut self.mcu
        } else {
            &mut self.linux
        }) = fill;
        let offered = self.offered();
        let chosen = Sides {
            motion: side(self.mcu),
            navigation: side(self.linux),
        };
        if offered.contains(&chosen) {
            return;
        }
        let matching = offered.iter().find(|s| {
            if motion {
                s.motion == chosen.motion
            } else {
                s.navigation == chosen.navigation
            }
        });
        if let Some(set) = matching {
            let follow = |side| match side {
                Side::Library => Fill::Library,
                Side::Image => Fill::Image(0),
                Side::Bench => Fill::Bench,
            };
            if motion {
                self.linux = follow(set.navigation);
            } else {
                self.mcu = follow(set.motion);
            }
        }
    }

    /// Why the robot's rows offer libraries only.
    pub fn libraries_only(&self) -> Option<&str> {
        self.robot.libraries_only.as_deref()
    }

    /// Libraries may take the processors' places on the emulated board.
    pub fn offers_library_board(&self) -> bool {
        let both = self.effective() == (Fill::Library, Fill::Library);
        both && self
            .robot
            .choices
            .iter()
            .any(|c| c.values().all(|k| *k == Kind::ProcessorLibrary))
    }

    pub fn offers_map_saving(&self) -> bool {
        self.form(false).is_some_and(|f| f.map_saving)
    }

    /// What to show beside `file` once it is chosen.
    pub fn warning(&self, file: File) -> Option<&str> {
        let form = self.form(false)?;
        let first = form.files.first().and_then(|f| File::of(f));
        (first == Some(file))
            .then_some(form.warning.as_deref())
            .flatten()
    }

    /// Put the rows' choices and their files into `cfg`.
    pub fn apply(&self, cfg: &mut Settings, path: impl Fn(File) -> PathBuf) {
        let (mcu, linux) = self.effective();
        let shown: Vec<File> = self.slots().flat_map(|motion| self.files(motion)).collect();
        for file in File::ALL {
            let value = if shown.contains(&file) {
                path(file)
            } else {
                PathBuf::new()
            };
            file.set(cfg, value);
        }
        let library_board = self.library_board && self.offers_library_board();
        cfg.linux_library =
            linux == Fill::Library && (matches!(mcu, Fill::Image(_)) || library_board);
        cfg.map_saving = self.map_saving && self.offers_map_saving();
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
