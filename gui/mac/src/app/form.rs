// SPDX-License-Identifier: Apache-2.0
//! The session screen: the choices for the next run and the draft the screen
//! changes, both over `Setup` of `gui/shared` with the paths of its fields.
use serde::Deserialize;
use serde_json::{json, Value};
use std::path::{Path, PathBuf};
use sweepersim_gui_shared::{
    chip_id,
    setup::{Change, File, Setup},
    strings as s, Settings,
};

/// The names of the file fields in JSON, in the order of `File::ALL`.
const NAMES: [&str; 7] = [
    "robot_library",
    "mcu_library",
    "navigation_library",
    "mcu_image",
    "boot_directory",
    "kernel",
    "linux_image",
];

fn index(file: File) -> usize {
    let at = File::ALL.iter().position(|&other| other == file);
    at.expect("File::ALL holds every file")
}

fn named(name: &str) -> Result<File, String> {
    let at = NAMES.iter().position(|&other| other == name);
    at.map(|at| File::ALL[at])
        .ok_or_else(|| format!("there is no field {name}"))
}

/// What the screen asks to change.
#[derive(Deserialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum FormChange {
    /// Show the choices for the next run, as a new draft.
    Open,
    /// A line of the robot list.
    Robot(usize),
    /// A description of the person's own, which a job has read.
    RobotFile(String),
    /// Line `.1` of the picker of row `.0`.
    Processor(usize, usize),
    WholeRobot(bool),
    LibraryBoard(bool),
    MapSaving(bool),
    /// A line of the CPU engine's list.
    Cpu(usize),
    /// What the chip ID field holds.
    ChipId(String),
    /// The job that reads the disk for the chip ID field has finished.
    ChipIdLooked,
    Power(bool),
    /// The new telemetry file; empty records where runs are recorded.
    Record(PathBuf),
    /// A file field and what it holds.
    File(String, PathBuf),
    /// Put the bundled, default or empty value back into a field.
    Back(String),
    /// What the job that loads the board paths has given.
    Loaded(String),
    /// The draft becomes the choices for the next run.
    Apply,
}

/// The robot, its processors and their files, and what a run records.
#[derive(Clone)]
pub(super) struct Form {
    setup: Setup,
    paths: [PathBuf; 7],
    record: PathBuf,
    power: bool,
    /// Why the robot asked for cannot be read; another stands in its place.
    problem: Option<String>,
    /// What `--robot` takes for it.
    robot: String,
}

impl Form {
    pub(super) fn of(cfg: &Settings) -> Result<Self, String> {
        let setup = Setup::new(cfg)?;
        Ok(Self {
            paths: File::ALL.map(|file| file.of_settings(cfg).clone()),
            record: cfg.record.clone(),
            power: cfg.power,
            problem: None,
            robot: cfg.robot_value().to_owned(),
            setup,
        })
    }

    /// As [`of`](Self::of); a robot that cannot be read is named, and the
    /// default one stands in its place.
    pub(super) fn or_default(cfg: &Settings) -> Self {
        Self::of(cfg).unwrap_or_else(|why| {
            let other = Settings {
                robot: String::new(),
                ..cfg.clone()
            };
            let mut form = Self::of(&other).expect("the default robot is built in");
            form.problem = Some(why);
            form.robot = cfg.robot_value().to_owned();
            form
        })
    }

    fn path(&self, file: File) -> PathBuf {
        self.paths[index(file)].clone()
    }

    fn set(&mut self, change: Change) -> Result<(), String> {
        let paths = self.paths.clone();
        let fields = self
            .setup
            .change(change, |file| paths[index(file)].clone())?;
        for (file, path) in fields {
            self.paths[index(file)] = path;
        }
        Ok(())
    }

    fn set_robot(&mut self, change: Change) -> Result<(), String> {
        self.set(change)?;
        self.problem = None;
        self.robot = self.settings(Path::new("")).0.robot;
        Ok(())
    }

    pub(super) fn change(&mut self, change: FormChange) -> Result<(), String> {
        match change {
            FormChange::Robot(line) => self.set_robot(Change::Robot(line))?,
            FormChange::RobotFile(file) => self.set_robot(Change::RobotFile(&file))?,
            FormChange::Processor(row, option) => self.set(Change::Processor(row, option))?,
            FormChange::WholeRobot(on) => self.set(Change::WholeRobot(on))?,
            FormChange::LibraryBoard(on) => self.set(Change::LibraryBoard(on))?,
            FormChange::MapSaving(on) => self.setup.map_saving = on,
            FormChange::Cpu(line) => self.setup.set_cpu(line),
            FormChange::ChipId(text) => self.setup.set_chip_id(&text),
            FormChange::Power(on) => self.power = on,
            FormChange::Record(file) => self.record = file,
            FormChange::File(name, path) => self.paths[index(named(&name)?)] = path,
            FormChange::Back(name) => {
                let file = named(&name)?;
                if let Some((_, path)) = self.setup.field(file, &self.paths[index(file)]).back {
                    self.paths[index(file)] = path;
                }
            }
            FormChange::Loaded(json) => {
                let cfg: Settings = serde_json::from_str(&json).map_err(|e| e.to_string())?;
                // What a run records is not part of the saved paths.
                *self = Self {
                    record: self.record.clone(),
                    power: self.power,
                    ..Self::of(&cfg)?
                };
            }
            // The handle does these: they are about two forms, or a job.
            FormChange::Open | FormChange::Apply | FormChange::ChipIdLooked => {}
        }
        Ok(())
    }

    /// The settings of a run in `scene`, and why it cannot start.
    fn settings(&self, scene: &Path) -> (Settings, Result<(), String>) {
        let mut cfg = Settings {
            scene: scene.to_owned(),
            record: self.record.clone(),
            ..Settings::default()
        };
        let mut done = self.setup.apply(&mut cfg, |file| self.path(file));
        if let Some(why) = &self.problem {
            done = Err(why.clone());
        } else if self.setup.is_bench() && !self.record.as_os_str().is_empty() {
            done = Err(s::error_bench_no_record());
        }
        cfg.power = self.power && self.setup.is_board();
        (cfg, done)
    }

    /// The settings a run in `scene` starts with.
    pub(super) fn run(&self, scene: &Path) -> Result<Settings, String> {
        let (cfg, done) = self.settings(scene);
        done.map(|()| cfg)
    }

    /// What a job is to read from the disk for the chip ID field.
    pub(super) fn chip_id_ask(&self, folder: &Path) -> Option<chip_id::Ask> {
        self.setup.chip_id_ask(folder, |file| self.path(file))
    }

    pub(super) fn chip_id_looked(&mut self, looked: chip_id::Looked) {
        self.setup.chip_id_looked(looked);
    }

    /// A run has taken the choices: a recording file is one run's, and the
    /// chip ID is in its file.
    pub(super) fn used(&mut self) {
        self.record = PathBuf::new();
        self.setup.chip_id_used();
    }

    /// The same choices, as far as a run is concerned.
    pub(super) fn same(&self, other: &Self) -> bool {
        let of = |form: &Self| {
            let cfg = form.settings(Path::new("")).0;
            let said = serde_json::to_string(&cfg).unwrap_or_default();
            (
                said,
                form.paths.clone(),
                cfg.record,
                cfg.power,
                form.robot.clone(),
            )
        };
        of(self) == of(other)
    }

    /// The screen as it is to be drawn.
    pub(super) fn view(&self, gone_robot: bool) -> Value {
        let setup = &self.setup;
        let (robots, robot) = setup.robots();
        let rows = setup.rows();
        let files: Vec<Value> = (setup.row_files().into_iter().enumerate())
            .flat_map(|(row, files)| files.into_iter().map(move |file| (row, file)))
            .map(|(row, file)| self.field(row, file))
            .collect();
        let rows: Vec<Value> = rows
            .into_iter()
            .map(|r| {
                json!({"motion": r.motion, "title": r.title, "options": r.options,
                    "selected": r.selected})
            })
            .collect();
        let chip_id = setup.chip_id(|file| self.path(file)).map(|row| {
            json!({"text": row.text, "note": row.note, "wrong": row.wrong,
                "unread": row.unread})
        });
        let cpu = setup.cpu().map(|row| {
            json!({"title": row.title, "options": row.options, "selected": row.selected,
                "help": row.help, "refused": row.refused})
        });
        json!({
            "cpu": cpu,
            "chip_id": chip_id,
            "robots": robots,
            "robot": robot,
            "gone_robot": setup.gone_robot().filter(|_| gone_robot),
            "libraries_only": setup.libraries_only(),
            "rows": rows,
            "files": files,
            "whole_robot": setup.offers_whole_robot().then(|| setup.is_whole()),
            "map_saving": setup.offers_map_saving().then_some(setup.map_saving),
            "library_board": setup.offers_library_board().then(|| setup.library_board()),
            "board": setup.is_board(),
            "bench": setup.is_bench(),
            "record": self.record.display().to_string(),
            "power": self.power,
            "refusal": self.settings(Path::new("")).1.err(),
        })
    }

    /// The row of one file, under the picker of row `row`.
    fn field(&self, row: usize, file: File) -> Value {
        let current = &self.paths[index(file)];
        let field = self.setup.field(file, current);
        let path = current.display().to_string();
        let empty = current.as_os_str().is_empty();
        // What an empty field stands for, or that it holds the bundled file.
        let stands = empty || self.setup.bundled(file) == Some(current.as_path());
        let note = field.note.filter(|_| !path.is_empty() || stands);
        let (value, mut warning) = match note {
            Some(note) if stands => (note, None),
            gone => (path.clone(), gone),
        };
        if warning.is_none() && file == File::LinuxImage {
            let warned = self.setup.warning(|file| self.path(file));
            warning = warned.map(str::to_owned);
        }
        json!({
            "file": NAMES[index(file)],
            "title": file.title(),
            "row": row,
            "path": path,
            "value": value,
            "warning": warning,
            "back": field.back.map(|(label, _)| label),
            "directory": file == File::BootDirectory,
            "library": matches!(file, File::RobotLibrary | File::McuLibrary | File::NavigationLibrary),
        })
    }

    /// What the window asks of the choices for the next run.
    pub(super) fn chosen(&self, revision: u64) -> Value {
        let setup = &self.setup;
        let parts = setup.parts();
        let bench = setup.is_bench();
        let board = setup.is_board() || bench;
        let motion_library = board && setup.motion_is_library();
        let file = if !board && setup.is_whole() {
            File::RobotLibrary
        } else if motion_library || !board {
            File::McuLibrary
        } else {
            File::McuImage
        };
        let mcu_file = self.paths[index(file)].file_name();
        json!({
            "robot": self.robot,
            "board": board,
            "linux": board && setup.emulates_linux(),
            "bench": bench,
            "local_mcu": motion_library,
            "motor_controller": parts.motor_controller,
            "logic_analyzer": parts.logic_analyzer,
            "robot_map": parts.robot_map,
            "console_input": parts.console_input,
            "mcu_file": mcu_file.map(|name| name.to_string_lossy()),
            "power": self.power && setup.is_board(),
            "revision": revision,
        })
    }
}
