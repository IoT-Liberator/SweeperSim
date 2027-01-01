// SPDX-License-Identifier: Apache-2.0
//! The robot and processors of the session screen: the robot list, one row for
//! each slot as the engine's catalog lists them, and what follows from the
//! choices. It holds no rule of its own about any robot.
use crate::chip_id;
use crate::chosen::Files;
use crate::cpu_engine::{self, CpuEngine};
use crate::parts::Parts;
use crate::strings as s;
use crate::{
    catalog::{Form, Processor, Robot},
    robot_model::ROBOTS,
    Result, Settings,
};
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet},
    path::{Path, PathBuf},
};
use sweepersim_engine::{host::ImageKind, session::ImageArtifacts};

/// A file a row asks for.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum File {
    /// One firmware library that is the whole robot.
    RobotLibrary,
    McuLibrary,
    NavigationLibrary,
    McuImage,
    BootDirectory,
    Kernel,
    LinuxImage,
}
impl File {
    pub const ALL: [File; 7] = [
        File::RobotLibrary,
        File::McuLibrary,
        File::NavigationLibrary,
        File::McuImage,
        File::BootDirectory,
        File::Kernel,
        File::LinuxImage,
    ];
    pub fn title(self) -> String {
        match self {
            File::RobotLibrary => s::settings_robot_library(),
            File::McuLibrary => s::settings_mcu_library(),
            File::NavigationLibrary => s::settings_linux_library(),
            File::McuImage => s::settings_mcu_flash(),
            File::BootDirectory => s::settings_boot_directory(),
            File::Kernel => s::settings_kernel(),
            File::LinuxImage => s::settings_linux_flash(),
        }
    }
    /// What the screen says while a needed file is empty; the kernel never is.
    fn missing(self) -> String {
        match self {
            File::RobotLibrary => s::error_no_robot_library(),
            File::McuLibrary => s::error_no_mcu_library(),
            File::NavigationLibrary => s::error_no_nav_library(),
            File::McuImage => s::error_no_flash(),
            File::BootDirectory => s::error_no_boot(),
            File::LinuxImage | File::Kernel => s::error_no_linux_image(),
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
            File::RobotLibrary => &cfg.whole,
            File::McuLibrary => &cfg.mcu,
            File::NavigationLibrary => &cfg.nav,
            File::McuImage => &cfg.flash,
            File::BootDirectory => &cfg.boot,
            File::Kernel => &cfg.kernel,
            File::LinuxImage => &cfg.linux_image,
        }
    }
}

/// What fills a slot: a library, a form of the chip's image, or nothing while
/// the motion processor runs alone.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Serialize, Deserialize)]
pub(crate) enum Fill {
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
    /// The processor is the one that drives the motors.
    pub motion: bool,
    pub title: String,
    pub options: Vec<String>,
    pub selected: usize,
}

/// What the screen says beside a file's field.
pub struct Field {
    /// What an empty field stands for, or that the path is the bundled one.
    pub note: Option<String>,
    /// The button that puts the field back: its label and what it writes.
    pub back: Option<(String, PathBuf)>,
}

/// What the reader changes on the screen, apart from the files.
pub enum Change<'a> {
    /// Line `.1` of the picker of row `.0`.
    Processor(usize, usize),
    WholeRobot(bool),
    LibraryBoard(bool),
    /// A line of the robot list.
    Robot(usize),
    /// A description file of the user's own.
    RobotFile(&'a str),
}

#[derive(Clone)]
pub struct Setup {
    robot: Robot,
    /// What `--robot` takes for it.
    value: String,
    /// The user's description file, listed after the built-in robots.
    own: Option<String>,
    /// The files of each robot that was left, by its `--robot` value.
    others: BTreeMap<String, Files>,
    /// Remembered files that are not there any more.
    gone: BTreeSet<PathBuf>,
    /// The remembered robot description that is not there any more.
    gone_robot: Option<String>,
    /// The choices, also while the robot does not offer them.
    fills: [Fill; 2],
    /// One library for the whole robot, where the robot offers it; `None` as
    /// the offered example is.
    whole: Option<bool>,
    library_board: bool,
    pub map_saving: bool,
    /// How the processor is to be run, also while the robot does not offer it.
    cpu: CpuEngine,
    /// Where the example libraries are.
    examples: PathBuf,
    /// The chip ID field.
    chip_id: chip_id::Field,
}

impl Setup {
    /// The screen as `cfg` asks for it.
    pub fn new(cfg: &Settings) -> Result<Self> {
        let value = crate::catalog::canonical(cfg.robot_value()).to_owned();
        let mut setup = Self {
            robot: crate::catalog::robot(&value)?,
            own: sweepersim_robot_catalog::by_name(&value)
                .is_none()
                .then(|| value.clone()),
            value,
            fills: [Fill::Library; 2],
            whole: if !cfg.whole.as_os_str().is_empty() {
                Some(true)
            } else if cfg.mcu.as_os_str().is_empty() && cfg.nav.as_os_str().is_empty() {
                None
            } else {
                Some(false)
            },
            library_board: false,
            map_saving: cfg.map_saving,
            cpu: cfg.cpu,
            others: cfg.others.clone(),
            gone: cfg.gone.clone(),
            gone_robot: cfg.gone_robot.clone(),
            examples: crate::libraries(),
            chip_id: Default::default(),
        };
        setup.take_sources(&Files::of(cfg));
        Ok(setup)
    }

    /// Fill the slots as `files` were left, or as the files themselves say.
    fn take_sources(&mut self, files: &Files) {
        let given = |file: &Path| !file.as_os_str().is_empty();
        if let Some(fills) = files.fills {
            (self.fills, self.library_board) = (fills, files.linux_library);
            return;
        }
        let board = files.linux_library || given(&files.boot) || given(&files.linux_image);
        self.library_board = files.linux_library && !given(&files.flash);
        self.fills = [Fill::Library; 2];
        if given(&files.flash) {
            self.fills[MOTION] = Fill::Image(0);
        }
        if given(&files.flash) && !board {
            self.fills[LINUX] = Fill::Bench;
        } else if given(&files.linux_image) {
            self.fills[LINUX] = self.form_with(File::LinuxImage);
        } else if given(&files.boot) {
            self.fills[LINUX] = self.form_with(File::BootDirectory);
        }
    }

    /// What to say of the remembered robot, if its description is gone.
    pub fn gone_robot(&self) -> Option<String> {
        self.gone_robot.as_deref().map(s::error_missing_file)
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
        let before = (
            self.value.clone(),
            self.fills,
            self.whole,
            self.library_board,
        );
        let robot = match change {
            Change::Processor(row, option) => {
                self.choose(row, option);
                None
            }
            Change::WholeRobot(on) => {
                self.whole = Some(on);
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
        // A refused robot changes nothing; another one brings its own choices.
        let mut restored = Vec::new();
        if let Some(value) = robot {
            self.robot = crate::catalog::robot(&value)?;
            if sweepersim_robot_catalog::by_name(&value).is_none() {
                self.own = Some(value.clone());
            }
            if value != self.value {
                restored = self.change_files(&value, &path);
                self.value = value;
            }
        }
        if before
            == (
                self.value.clone(),
                self.fills,
                self.whole,
                self.library_board,
            )
        {
            return Ok(Vec::new());
        }
        // What the fields hold once the robot's own files are back in them.
        let held = |file: File| {
            let back = restored.iter().find(|field| field.0 == file);
            back.map_or_else(|| path(file), |field| field.1.clone())
        };
        let suggested = self.suggestions(held);
        let kept = restored
            .iter()
            .filter(|field| suggested.iter().all(|other| other.0 != field.0))
            .cloned();
        Ok(kept.chain(suggested.iter().cloned()).collect())
    }

    /// Put away the choices and files of the robot that is left and take those
    /// of `next`, which is read: its own, else those of a first start. Says
    /// which fields to change.
    fn change_files(&mut self, next: &str, path: impl Fn(File) -> PathBuf) -> Vec<(File, PathBuf)> {
        let mine = |file| {
            let library = path(file);
            if library.parent() == Some(&self.examples) {
                PathBuf::new()
            } else {
                library
            }
        };
        let left = Files {
            flash: path(File::McuImage),
            boot: path(File::BootDirectory),
            kernel: path(File::Kernel),
            linux_library: self.library_board,
            linux_image: path(File::LinuxImage),
            whole: mine(File::RobotLibrary),
            mcu: mine(File::McuLibrary),
            nav: mine(File::NavigationLibrary),
            one_library: self.whole,
            fills: Some(self.fills),
            cpu: self.cpu,
        };
        let chosen = self.others.remove(next).unwrap_or_default();
        self.others.insert(self.value.clone(), left);
        self.cpu = chosen.cpu;
        self.whole = chosen.takes_one_library();
        self.take_sources(&chosen);
        File::ALL
            .into_iter()
            .map(|file| {
                let new = match file {
                    File::RobotLibrary => &chosen.whole,
                    File::McuLibrary => &chosen.mcu,
                    File::NavigationLibrary => &chosen.nav,
                    File::McuImage => &chosen.flash,
                    File::BootDirectory => &chosen.boot,
                    File::Kernel => &chosen.kernel,
                    File::LinuxImage => &chosen.linux_image,
                };
                (file, new.clone())
            })
            .filter(|(file, new)| *new != path(*file))
            .collect()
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

    /// The engine's sets as the two rows show them. One that leaves the Linux
    /// processor out runs the MCU alone, on the bench.
    fn offered(&self) -> Vec<[Fill; 2]> {
        let sets = self.robot.choices.iter().map(|choice| {
            [MOTION, LINUX].map(
                |slot| match self.processor(slot).map(|p| choice.get(&p.slot)) {
                    Some(Some(ImageKind::Image)) => Fill::Image(0),
                    Some(None) if slot == LINUX && !choice.contains_key("all") => Fill::Bench,
                    _ => Fill::Library,
                },
            )
        });
        sets.collect()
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
    fn options(&self, slot: usize) -> Vec<(Fill, String)> {
        let offered = self.offered();
        let has = |fill| offered.iter().any(|set| set[slot] == fill);
        let mut options = Vec::new();
        if has(Fill::Library) {
            options.push((Fill::Library, s::settings_native_library()));
        }
        if has(Fill::Image(0)) {
            // A form whose needed file this app does not know is not offered.
            let known = |form: &Form| form.files.first().is_some_and(|f| File::of(f).is_some());
            for (i, form) in self
                .forms(slot)
                .iter()
                .enumerate()
                .filter(|(_, f)| known(f))
            {
                let linux = form.files.iter().any(|f| f == "boot_directory");
                // Where the engine is chosen below, the line says nothing of it.
                let either_way = self
                    .processor(slot)
                    .is_some_and(|p| p.virtualisable.is_some());
                let title = if linux {
                    s::settings_emulated_cpu()
                } else if either_way {
                    s::settings_flash_image()
                } else {
                    s::settings_emulated_mcu()
                };
                options.push((Fill::Image(i), title));
            }
        }
        if has(Fill::Bench) {
            options.push((Fill::Bench, s::settings_not_simulated()));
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
            // One field for both, shown with the first row.
            Fill::Library if self.is_whole() => {
                if slot == MOTION {
                    vec![File::RobotLibrary]
                } else {
                    Vec::new()
                }
            }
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
                    motion: slot == MOTION,
                    title: title(self.processor(slot)?),
                    selected: options.iter().position(|o| o.0 == fill).unwrap_or(0),
                    options: options.into_iter().map(|o| o.1).collect(),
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

    /// The engine takes one library as the whole robot, and both processors
    /// are set to libraries.
    pub fn offers_whole_robot(&self) -> bool {
        self.effective() == [Fill::Library; 2]
            && self.robot.choices.iter().any(|c| c.contains_key("all"))
    }

    /// One library is the whole robot.
    pub fn is_whole(&self) -> bool {
        let whole = self
            .whole
            .unwrap_or_else(|| self.robot.offered.contains_key("all"));
        whole && self.offers_whole_robot()
    }

    /// Libraries may take the processors' places on the emulated board.
    pub fn offers_library_board(&self) -> bool {
        self.effective() == [Fill::Library; 2]
            && !self.is_whole()
            && self
                .robot
                .choices
                .iter()
                .any(|c| c.values().all(|k| *k == ImageKind::RegisterLibrary))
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

    /// The example that comes with the app for `file`, if the engine offers one.
    pub fn bundled(&self, file: File) -> Option<&Path> {
        let of = |slot: usize| self.processor(slot).map(|p| p.slot.as_str());
        // On the emulated board the fields take register libraries, of which
        // there is no example.
        let slot = match file {
            File::RobotLibrary => Some("all"),
            _ if self.is_board() => None,
            File::McuLibrary => of(MOTION),
            File::NavigationLibrary => of(LINUX),
            _ => None,
        };
        slot.and_then(|slot| self.robot.offered.get(slot))
            .map(PathBuf::as_path)
    }

    /// The note and the way back of the field of `file`, which holds `current`.
    pub fn field(&self, file: File, current: &Path) -> Field {
        let mut field = self.way_back(file, current);
        if self.gone.contains(current) {
            field.note = Some(s::error_missing_file(&current.display().to_string()));
        }
        field
    }

    /// What a field says of what stands in it, and the way back from it.
    fn way_back(&self, file: File, current: &Path) -> Field {
        let bundled = self.bundled(file);
        let empty = current.as_os_str().is_empty();
        if let Some(bundled) = bundled {
            let name = bundled.file_name().unwrap_or_default().to_string_lossy();
            let is_bundled = current == bundled;
            return Field {
                note: is_bundled.then(|| s::settings_bundled_example(&name)),
                back: (!is_bundled).then(|| (s::btn_use_bundled(), bundled.to_owned())),
            };
        }
        let kernel = file == File::Kernel;
        let note = empty.then(|| {
            if kernel {
                s::settings_kernel_default()
            } else {
                s::settings_none_selected()
            }
        });
        let label = if kernel {
            s::btn_use_default
        } else {
            s::btn_clear
        };
        Field {
            note,
            back: (!empty).then(|| (label(), PathBuf::new())),
        }
    }

    pub fn offers_map_saving(&self) -> bool {
        self.form(LINUX).is_some_and(|f| f.map_saving)
    }

    /// Whether this computer can virtualise the emulated Linux processor, for
    /// one that can be run either way.
    fn virtualisable(&self) -> Option<bool> {
        let processor = self.processor(LINUX)?;
        processor.virtualisable.filter(|_| self.emulates_linux())
    }

    /// The choice of how the processor is run, where there is one.
    pub fn cpu(&self) -> Option<cpu_engine::Row> {
        self.virtualisable()
            .map(|can| cpu_engine::Row::of(self.cpu, can))
    }

    /// Choose line `line` of [`cpu`](Self::cpu)'s list.
    pub fn set_cpu(&mut self, line: usize) {
        let chosen = self
            .virtualisable()
            .and_then(|can| cpu_engine::Row::at(line, can));
        self.cpu = chosen.unwrap_or(self.cpu);
    }

    /// What to show once the Linux processor's needed file is chosen: that of
    /// the engine's form for the image, such as that a run changes a flash
    /// image (`description/choices.rs` in the engine).
    pub fn warning(&self, path: impl Fn(File) -> PathBuf) -> Option<&str> {
        let chosen = !path(*self.files(LINUX).first()?).as_os_str().is_empty();
        self.form(LINUX)?.warning.as_deref().filter(|_| chosen)
    }

    /// The library fields a change touches: those that are empty or hold an
    /// example that no longer fits get the one that does, if it is there.
    fn suggestions(&self, path: impl Fn(File) -> PathBuf) -> Vec<(File, PathBuf)> {
        [
            File::RobotLibrary,
            File::McuLibrary,
            File::NavigationLibrary,
        ]
        .into_iter()
        .filter(|&file| self.shows(file))
        .filter_map(|file| {
            let current = path(file);
            let fitting = self.bundled(file);
            // An example that came with the app gives way; the reader's stays.
            let example = current.parent() == Some(&self.examples);
            let replace =
                current.as_os_str().is_empty() || example && fitting != Some(current.as_path());
            let new = fitting.map(Path::to_owned).unwrap_or_default();
            (replace && new != current).then_some((file, new))
        })
        .collect()
    }

    /// What the choices give a run, whatever files are chosen for them.
    pub fn parts(&self) -> Parts {
        let mut cfg = Settings::default();
        // Which file is missing is not asked here: the parts follow from which
        // fields are filled.
        let _ = self.apply(&mut cfg, |_| PathBuf::from("chosen"));
        Parts::of(&self.robot, &cfg)
    }

    /// The motor controller runs alone, on the bench.
    pub fn is_bench(&self) -> bool {
        self.effective()[LINUX] == Fill::Bench
    }

    /// The Linux processor runs its own image.
    pub fn emulates_linux(&self) -> bool {
        matches!(self.effective()[LINUX], Fill::Image(_))
    }

    /// The motor controller, or what stands in its place, is a library.
    pub fn motion_is_library(&self) -> bool {
        self.effective()[MOTION] == Fill::Library
    }

    /// The files each row of [`rows`](Self::rows) takes, the needed one first.
    pub fn row_files(&self) -> Vec<Vec<File>> {
        self.slots().map(|slot| self.files(slot)).collect()
    }

    /// The robot's emulated Linux chip takes an ID here.
    fn offers_chip_id(&self) -> bool {
        self.robot.chip_id && self.emulates_linux()
    }

    /// Where the ID file beside the chosen image would be.
    fn chip_id_beside(&self, path: impl Fn(File) -> PathBuf) -> Option<PathBuf> {
        let file = *self.files(LINUX).first()?;
        let image = Some(path(file)).filter(|path| !path.as_os_str().is_empty())?;
        match file {
            File::LinuxImage => ImageArtifacts::FlashImage(image),
            _ => ImageArtifacts::BootDirectory {
                root: image,
                kernel: None,
            },
        }
        .chip_id_beside()
    }

    /// What is to be read from the disk for the chip ID field, where the field
    /// is shown: off the window's thread, then back to [`Self::chip_id_looked`].
    pub fn chip_id_ask(
        &self,
        folder: &Path,
        path: impl Fn(File) -> PathBuf,
    ) -> Option<chip_id::Ask> {
        self.offers_chip_id().then(|| chip_id::Ask {
            folder: folder.to_owned(),
            robot: self.robot.name.clone(),
            beside: self.chip_id_beside(path),
        })
    }

    pub fn chip_id_looked(&mut self, looked: chip_id::Looked) {
        self.chip_id.looked(looked);
    }

    /// What was typed or pasted into the chip ID field.
    pub fn set_chip_id(&mut self, text: &str) {
        self.chip_id.set(&self.robot.name, text);
    }

    /// The chip ID field and what is said beside it, where the robot's chip
    /// takes an ID.
    pub fn chip_id(&self, path: impl Fn(File) -> PathBuf) -> Option<chip_id::Row> {
        self.offers_chip_id().then(|| {
            self.chip_id
                .row(&self.robot.name, self.chip_id_beside(path).as_deref())
        })
    }

    /// A run has taken the form's choices: what was typed is kept by now.
    pub fn chip_id_used(&mut self) {
        self.chip_id.used();
    }

    /// The change to the kept ID that the field asks for, or why it is wrong.
    fn chip_id_edit(&self) -> Result<Option<chip_id::Edit>> {
        if !self.offers_chip_id() {
            return Ok(None);
        }
        self.chip_id.edit(&self.robot.name)
    }

    /// Put the robot, the choices and their files into `cfg`; the sentence for
    /// the first needed file that is empty, or for a wrong chip ID.
    pub fn apply(&self, cfg: &mut Settings, path: impl Fn(File) -> PathBuf) -> Result<()> {
        [
            cfg.whole,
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
        let chip_id = self.chip_id_edit();
        cfg.chip_id = chip_id.clone().unwrap_or_default();
        cfg.others = self.others.clone();
        cfg.robot = self.value.clone();
        cfg.linux_library = self.effective()[LINUX] == Fill::Library && self.is_board();
        cfg.map_saving = self.map_saving && self.offers_map_saving();
        // The robot's own choice, kept while its processor takes another form.
        let can = self.processor(LINUX).and_then(|p| p.virtualisable);
        cfg.cpu = can.map(|can| self.cpu.within(can)).unwrap_or_default();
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
        empty.map_or(Ok(()), |file| Err(file.missing()))?;
        chip_id.map(drop)
    }
}

/// The title of a processor's picker, from what the catalog tells of it.
fn title(p: &Processor) -> String {
    let name = match p.linux {
        Some(true) => s::term_linux_cpu(),
        Some(false) => s::term_mcu(),
        None => s::settings_processor(&p.slot),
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
