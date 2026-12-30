// SPDX-License-Identifier: Apache-2.0
//! What the next session takes, and the saved paths of an emulated board.
use crate::chosen::Files;
use crate::setup::File;
use crate::strings as s;
use crate::{err, example, library, recording, root, Result};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    path::{Path, PathBuf},
};
use sweepersim_engine::PACKAGED_SCENES;

#[derive(Clone, Default, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Settings {
    pub scene: PathBuf,
    pub flash: PathBuf,
    pub boot: PathBuf,
    pub kernel: PathBuf,
    /// A flash image the emulated Linux boots in place of its boot directory.
    pub linux_image: PathBuf,
    /// The files last chosen for each other robot, by its `--robot` value: a
    /// Linux image and libraries are a robot's own.
    #[serde(skip)]
    pub others: BTreeMap<String, Files>,
    /// Remembered files that are not there any more, which the form says.
    #[serde(skip)]
    pub gone: BTreeSet<PathBuf>,
    /// The remembered robot description that is not there any more.
    #[serde(skip)]
    pub gone_robot: Option<String>,
    /// The navigation library takes the Linux processor's place on the
    /// emulated board.
    pub linux_library: bool,
    /// The robot's "Map saving" setting on its fresh data partition; off
    /// unless asked for.
    pub map_saving: bool,
    /// One firmware library that is the whole robot, in place of `mcu` and
    /// `nav`.
    pub whole: PathBuf,
    pub mcu: PathBuf,
    pub nav: PathBuf,
    #[serde(skip)]
    pub record: PathBuf,
    #[serde(skip)]
    pub power: bool,
    #[serde(skip)]
    pub start_at: Option<f64>,
    /// What `--robot` takes; empty means the default robot.
    pub robot: String,
    /// The empty library fields are still to get the robot's example ones.
    #[serde(skip)]
    pub offer: bool,
}
/// The app records the telemetry of every run by itself, so what only a
/// telemetry file holds needs no chosen one.
fn own_telemetry() -> bool {
    crate::paths::recordings().telemetry
}
/// The scenes that ship with the simulator, each with its title, the default
/// first.
pub fn scenes() -> Vec<(String, PathBuf)> {
    let scenes = PACKAGED_SCENES.iter();
    scenes
        .map(|scene| (scene.name.to_string(), packaged(scene.file)))
        .collect()
}
/// The entry of the house list that stands for `path`: the house's place in
/// `houses`, or the one after them, which is "Other scene file".
pub fn house_of(houses: &[(String, PathBuf)], path: &str) -> usize {
    let path = Path::new(path);
    let found = houses.iter().position(|house| house.1 == path);
    found.unwrap_or(houses.len())
}
/// What choosing the list's entry `chosen` writes into a path field that holds
/// `path`: nothing if the field stands for that entry already, so that a list
/// and a field that follow each other come to rest, and nothing for "Other
/// scene file".
pub fn house_path<'a>(
    houses: &'a [(String, PathBuf)],
    chosen: usize,
    path: &str,
) -> Option<&'a Path> {
    let other = chosen != house_of(houses, path);
    houses
        .get(chosen)
        .filter(|_| other)
        .map(|house| house.1.as_path())
}
/// A packaged scene's file. Its parts are joined one by one, so that the path
/// reads in the platform's own way.
fn packaged(file: &str) -> PathBuf {
    let folder = root().join("scenes");
    file.split('/').fold(folder, |path, part| path.join(part))
}
impl Settings {
    /// What the engine is given for the chosen robot.
    pub fn robot_value(&self) -> &str {
        if self.robot.is_empty() {
            sweepersim_robot_catalog::default_robot().name
        } else {
            &self.robot
        }
    }
    /// The default scene, the robot with the firmware it is offered.
    pub fn default_scene() -> Self {
        Self {
            scene: packaged(PACKAGED_SCENES[0].file),
            offer: true,
            ..Self::default()
        }
    }
    /// Fill the empty library fields with the robot's examples, where they
    /// were asked for. It may read the robots.
    pub fn fill_offered(&mut self) {
        if !std::mem::take(&mut self.offer) {
            return;
        }
        let Ok(robot) = crate::catalog::robot(self.robot_value()) else {
            return;
        };
        let fill = |field: &mut PathBuf, slot: &str| {
            if field.as_os_str().is_empty() {
                *field = robot.offered.get(slot).cloned().unwrap_or_default();
            }
        };
        fill(&mut self.whole, "all");
        for processor in &robot.processors {
            let library = if processor.role == "motion" {
                &mut self.mcu
            } else {
                &mut self.nav
            };
            fill(library, &processor.slot);
        }
    }
    /// The smallest example firmware in the example room.
    pub fn example() -> Self {
        Self {
            scene: example(),
            whole: library(),
            ..Self::default()
        }
    }
    /// Linux is emulated, from a boot directory or a flash image.
    fn emulated_linux(&self) -> bool {
        !self.boot.as_os_str().is_empty() || !self.linux_image.as_os_str().is_empty()
    }
    pub fn board(&self) -> bool {
        self.emulated_linux() || self.linux_library
    }
    pub fn bench(&self) -> bool {
        !self.board() && !self.flash.as_os_str().is_empty()
    }
    /// The files of a board: what boots Linux or stands in for it, and the
    /// MCU's image or library where the robot has an MCU of its own.
    pub fn validate_board(&self) -> Result<()> {
        let linux = if self.linux_library {
            self.nav.is_file()
        } else if self.linux_image.as_os_str().is_empty() {
            self.boot.is_dir()
        } else {
            self.linux_image.is_file()
        };
        let robot = crate::catalog::robot(self.robot_value())?;
        let mcu = if !robot.processors.iter().any(|p| p.role == "motion") {
            true
        } else if self.flash.as_os_str().is_empty() {
            self.mcu.is_file()
        } else {
            self.flash.is_file()
        };
        let kernel = self.kernel.as_os_str().is_empty() || self.kernel.is_file();
        if !self.scene.is_file() || !linux || !mcu || !kernel {
            return Err(s::error_no_files());
        }
        Ok(())
    }
    /// Where the Linux and Windows apps keep the board paths a person saves,
    /// in the app's own configuration folder.
    pub fn board_file(folder: &Path) -> PathBuf {
        folder.join("board.json")
    }
    /// The saved board paths, with their robot read for the settings form. It
    /// reads files: not for the window's thread.
    pub fn load_board(file: &Path) -> Result<Self> {
        let settings = Self::load(file)?;
        crate::catalog::robot(settings.robot_value())?;
        Ok(settings)
    }
    pub fn load(path: &Path) -> Result<Self> {
        let s: Self = serde_json::from_slice(&fs::read(path).map_err(err)?).map_err(err)?;
        s.validate_board()?;
        Ok(s)
    }
    pub fn save(&self, path: &Path) -> Result<()> {
        self.validate_board()?;
        fs::create_dir_all(path.parent().ok_or(s::fault_missing_profile_folder())?).map_err(err)?;
        use std::io::Write;
        let tmp = path.with_extension(format!("tmp-{}", std::process::id()));
        let mut opts = fs::OpenOptions::new();
        opts.write(true).create_new(true);
        #[cfg(unix)]
        {
            use std::os::unix::fs::OpenOptionsExt;
            opts.mode(0o600);
        }
        let mut f = opts.open(&tmp).map_err(err)?;
        f.write_all(&serde_json::to_vec(self).map_err(err)?)
            .map_err(err)?;
        drop(f);
        fs::rename(tmp, path).map_err(err)
    }
}
impl Settings {
    /// Recordings and scheduled commands are per-run options; the electrical
    /// channels stay chosen where the app's own recording holds them.
    pub fn repeat(&self) -> Self {
        Self {
            record: Default::default(),
            power: self.power && own_telemetry(),
            start_at: None,
            ..self.clone()
        }
    }
    /// Whether the run these settings ask for takes `file`: a library chosen
    /// for another kind of run stays in the settings.
    fn takes(&self, file: File) -> bool {
        let whole = !self.whole.as_os_str().is_empty();
        match file {
            File::RobotLibrary => !self.board() && !self.bench(),
            File::McuLibrary if self.board() => self.flash.as_os_str().is_empty(),
            File::NavigationLibrary if self.board() => self.linux_library,
            File::McuLibrary | File::NavigationLibrary => !self.bench() && !whole,
            File::McuImage | File::BootDirectory | File::Kernel | File::LinuxImage => true,
        }
    }
    pub fn check(&self) -> Result<()> {
        let robot = crate::catalog::robot(self.robot_value())?;
        if self.board() || self.bench() {
            if let Some(why) = robot.libraries_only {
                return Err(why);
            }
        }
        let absent = File::ALL
            .into_iter()
            .filter(|file| self.takes(*file))
            .map(|file| file.of_settings(self))
            .chain([&self.scene])
            .find(|path| !path.as_os_str().is_empty() && !path.exists());
        if let Some(path) = absent {
            return Err(s::error_missing_file(&path.display().to_string()));
        }
        if self.board() {
            self.validate_board()?;
        }
        if !self.scene.is_file() {
            return Err(s::error_no_scene());
        }
        if self.bench() && !self.flash.is_file() {
            return Err(s::error_no_flash());
        }
        let motion = robot.processors.iter().any(|p| p.role == "motion");
        let libraries = if self.whole.as_os_str().is_empty() {
            self.nav.is_file() && (!motion || self.mcu.is_file())
        } else {
            self.whole.is_file()
        };
        if !self.bench() && !self.board() && !libraries {
            return Err(s::error_no_libraries());
        }
        if self.power && (!self.board() || self.record.as_os_str().is_empty() && !own_telemetry()) {
            return Err(s::error_power_needs_record());
        }
        if self.bench() && !self.record.as_os_str().is_empty() {
            return Err(s::error_bench_no_record());
        }
        recording::check_free(&self.record)?;
        Ok(())
    }
}

// Standalone synthetic inputs. These tests never use the local board preset.
pub fn fixture(name: &str) -> Result<Settings> {
    use std::fs;
    if !matches!(name, "native" | "bench" | "echo") {
        return Err(s::fault_unknown_synthetic_probe());
    }
    let mut cfg = Settings::example();
    let temp = crate::check_output().join("desktop-checks").join(format!(
        "{name}-{}-{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    fs::create_dir_all(&temp).map_err(|e| e.to_string())?;
    if name == "native" {
        cfg.record = temp.join("native.tlm");
        return Ok(cfg);
    }
    cfg.flash = temp.join("flash.bin");
    let mut code = Vec::new();
    for x in [0x2000ff00u32, 0x08000009] {
        code.extend_from_slice(&x.to_le_bytes());
    }
    if name == "echo" {
        // Thumb: turn on USART1 (the console) and USART2 (the link to the Linux
        // processor, 115200 baud at the 8 MHz after a reset), then write a line
        // to the console.
        for x in [
            0x4806u16, 0x4907, 0x6181, 0x4907, 0x61c1, 0x4808, 0x2145, 0x6081, 0x4905, 0x60c1,
            0x4806, 0x60c1, 0xe00c, 0xbf00,
        ] {
            code.extend_from_slice(&x.to_le_bytes());
        }
        // RCC, its two clock bits, UE with TE and RE, USART2, USART1.
        for x in [
            0x40021000u32,
            0x4000,
            0x20000,
            0x200c,
            0x40004400,
            0x40013800,
        ] {
            code.extend_from_slice(&x.to_le_bytes());
        }
        for &v in b"The test firmware has started\n" {
            code.extend_from_slice(&[v, 0x21, 0x41, 0x60]);
        }
        cfg.kernel = temp.join("echo.bin");
        cfg.boot = temp.clone();
        let image: Vec<u8> = [
            0xE3081000u32,
            0xE34011C2,
            0xE5912014,
            0xE3120001,
            0x0AFFFFFC,
            0xE5910000,
            0xE350000D,
            0x03A0000A,
            0xE5810000,
            0xEAFFFFF7,
        ]
        .into_iter()
        .flat_map(u32::to_le_bytes)
        .collect();
        fs::write(&cfg.kernel, image).map_err(|e| e.to_string())?;
        fs::create_dir(temp.join("app")).map_err(|e| e.to_string())?;
        for (file, data) in [
            ("app/start", b"exit 0\n".to_vec()),
            ("params", vec![0; 52]),
            ("fex.bin", vec![0; 4]),
            (
                "flat.cpio",
                format!("070701{}0000000500000000init\0\0", "0".repeat(88)).into_bytes(),
            ),
        ] {
            fs::write(temp.join(file), data).map_err(|e| e.to_string())?;
        }
        cfg.record = temp.join("board.tlm");
        cfg.power = true;
    }
    code.extend_from_slice(&0xe7feu16.to_le_bytes());
    fs::write(&cfg.flash, code).map_err(|e| e.to_string())?;
    Ok(cfg)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The settings' house list and path field, each following the other as a
    /// toolkit tells it: a field being written is empty for a moment.
    struct Form {
        houses: Vec<(String, PathBuf)>,
        chosen: usize,
        path: String,
        writes: u32,
    }

    impl Form {
        fn choose(&mut self, entry: usize) {
            if entry == self.chosen {
                return;
            }
            self.chosen = entry;
            let path = house_path(&self.houses, entry, &self.path);
            if let Some(path) = path.map(|path| path.to_string_lossy().into_owned()) {
                self.write(&path);
            }
        }

        fn write(&mut self, path: &str) {
            self.writes += 1;
            assert!(self.writes < 8, "the list and the field write without end");
            for text in ["", path] {
                self.path = text.to_owned();
                self.choose(house_of(&self.houses, text));
            }
        }
    }

    #[test]
    fn the_house_list_and_the_scene_path_come_to_rest() {
        let houses = [("a", "one/house.json"), ("b", "one/room.json")]
            .map(|(name, path)| (name.to_owned(), PathBuf::from(path)))
            .to_vec();
        let mut form = Form {
            houses,
            chosen: 0,
            path: "one/house.json".into(),
            writes: 0,
        };
        // An entry of the list, a typed path of a house, one of no house.
        form.choose(1);
        assert_eq!((form.chosen, form.path.as_str()), (1, "one/room.json"));
        form.write("elsewhere.json");
        assert_eq!((form.chosen, form.path.as_str()), (2, "elsewhere.json"));
        form.write("one/house.json");
        assert_eq!((form.chosen, form.path.as_str()), (0, "one/house.json"));
        // "Other scene file" writes nothing.
        form.choose(2);
        assert_eq!(form.path, "one/house.json");
    }

    #[test]
    fn every_packaged_scene_is_offered_and_the_first_is_the_default() {
        let offered = scenes();
        assert_eq!(offered.len(), PACKAGED_SCENES.len());
        let checkout = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes");
        for (name, file) in &offered {
            let file = checkout.join(file.strip_prefix(root().join("scenes")).unwrap());
            let scene = crate::scene::Scene::read(&file).unwrap();
            assert_eq!(scene.name.as_ref(), Some(name));
            // Packaging copies folders, so only this notices a missing drawing.
            let drawn = crate::scene::mesh(&file, &scene).unwrap();
            assert_eq!(drawn.is_empty(), scene.mesh.is_none(), "{name}");
        }
        assert_eq!(Settings::default_scene().scene, offered[0].1);
    }

    #[test]
    fn a_robot_with_one_processor_needs_no_microcontroller_file() {
        let repository = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let scene = repository.join("crates/engine/tests/fixtures/room.json");
        let k10 = Settings {
            robot: repository
                .join("robots/k10-plus/robot.sdf")
                .to_string_lossy()
                .into_owned(),
            linux_image: scene.clone(),
            scene: scene.clone(),
            ..Settings::default()
        };
        assert_eq!(k10.validate_board(), Ok(()));
        // A board with a microcontroller of its own still asks for it.
        let s50 = Settings {
            robot: "roborock_s50".into(),
            ..k10
        };
        assert!(s50.validate_board().is_err());
    }

    #[test]
    fn a_chosen_file_that_is_not_there_is_named() {
        let absent = PathBuf::from("no-such-file");
        for cfg in [
            Settings {
                whole: absent.clone(),
                ..Settings::example()
            },
            Settings {
                scene: absent.clone(),
                ..Settings::example()
            },
            Settings {
                flash: absent.clone(),
                ..Settings::example()
            },
        ] {
            assert_eq!(cfg.check().unwrap_err(), "no-such-file does not exist.");
        }
    }

    #[test]
    fn a_file_the_run_does_not_take_may_be_gone() {
        let mut bench = fixture("bench").unwrap();
        bench.scene = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../crates/engine/tests/fixtures/room.json");
        bench.whole = "no-such-file".into();
        bench.check().unwrap();
    }
}
