// SPDX-License-Identifier: Apache-2.0
//! The robot last chosen in the settings and the files given to each robot's
//! processors. The settings form starts from them, and so does the run an app
//! starts by itself.
use crate::cpu_engine::CpuEngine;
use crate::next_session::Settings;
use crate::setup::Fill;
use crate::strings as s;
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet},
    path::{Path, PathBuf},
};

/// The files of a robot's processors, as the settings last gave them.
#[derive(Clone, Default, PartialEq, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Files {
    pub(crate) flash: PathBuf,
    pub(crate) boot: PathBuf,
    pub(crate) kernel: PathBuf,
    pub(crate) linux_library: bool,
    pub(crate) linux_image: PathBuf,
    pub(crate) whole: PathBuf,
    pub(crate) mcu: PathBuf,
    pub(crate) nav: PathBuf,
    /// One library for the whole robot or one for each processor, where the
    /// form was left with that choice made.
    pub(crate) one_library: Option<bool>,
    /// What filled each processor's slot, where the form was left rather than
    /// applied: a source may be chosen before its file is.
    pub(crate) fills: Option<[Fill; 2]>,
    /// How its processor was to be run.
    pub(crate) cpu: CpuEngine,
}

/// An example that came with the app: the next version may keep it elsewhere,
/// and the form fills it in by itself.
fn example(library: &Path) -> bool {
    library.parent() == Some(&crate::libraries())
}

/// `library`, unless it is an example.
fn own(library: &Path) -> PathBuf {
    if example(library) {
        PathBuf::new()
    } else {
        library.to_owned()
    }
}

impl Files {
    pub(crate) fn of(cfg: &Settings) -> Self {
        Self {
            flash: cfg.flash.clone(),
            boot: cfg.boot.clone(),
            kernel: cfg.kernel.clone(),
            linux_library: cfg.linux_library,
            linux_image: cfg.linux_image.clone(),
            whole: own(&cfg.whole),
            mcu: own(&cfg.mcu),
            nav: own(&cfg.nav),
            one_library: None,
            fills: None,
            cpu: cfg.cpu,
        }
    }

    /// One library for the whole robot or one for each: the choice made, else
    /// what the person's own libraries are for; `None` without either.
    pub(crate) fn takes_one_library(&self) -> Option<bool> {
        let one = !self.whole.as_os_str().is_empty();
        let each = !self.mcu.as_os_str().is_empty() || !self.nav.as_os_str().is_empty();
        self.one_library.or((one || each).then_some(one))
    }

    fn into_settings(self, cfg: &mut Settings) {
        (cfg.flash, cfg.boot, cfg.kernel) = (self.flash, self.boot, self.kernel);
        (cfg.linux_library, cfg.linux_image) = (self.linux_library, self.linux_image);
        (cfg.whole, cfg.mcu, cfg.nav) = (self.whole, self.mcu, self.nav);
        cfg.cpu = self.cpu;
    }

    fn paths(&self) -> [&PathBuf; 7] {
        [
            &self.flash,
            &self.boot,
            &self.kernel,
            &self.linux_image,
            &self.whole,
            &self.mcu,
            &self.nav,
        ]
    }
}

#[derive(Clone, Default, PartialEq, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Chosen {
    /// What `--robot` takes for the one last chosen; none until one was.
    robot: Option<String>,
    files: BTreeMap<String, Files>,
    /// Remembered files that were not there when this was read.
    #[serde(skip)]
    gone: BTreeSet<PathBuf>,
}

/// The settings name no file of the person's and no robot but the `chosen`
/// one: they are the ones an app starts with by itself.
fn untouched(cfg: &Settings, chosen: Option<&str>) -> bool {
    let files = [&cfg.flash, &cfg.boot, &cfg.kernel, &cfg.linux_image];
    (cfg.robot.is_empty() || Some(cfg.robot.as_str()) == chosen)
        && !cfg.linux_library
        && cfg.cpu == CpuEngine::default()
        && files.iter().all(|file| file.as_os_str().is_empty())
        && [&cfg.whole, &cfg.mcu, &cfg.nav]
            .iter()
            .all(|library| library.as_os_str().is_empty() || example(library))
}

impl Chosen {
    /// A robot has been chosen before.
    pub fn remembers(&self) -> bool {
        self.robot.is_some()
    }

    /// Keep what the person has applied in the settings.
    pub fn remember(&mut self, applied: &Settings) {
        let robot = applied.robot_value().to_owned();
        // What the form holds for the robots it has left.
        self.files.extend(applied.others.clone());
        let files = Files::of(applied);
        for path in files.paths() {
            self.gone.remove(path);
        }
        self.files.insert(robot.clone(), files);
        self.robot = Some(robot);
    }

    /// What the settings form shows: the run's settings `running`, and where
    /// those are the ones the app started with by itself, the robot and files
    /// last chosen. It reads nothing that was not read with the robots.
    pub fn form(&self, running: &Settings) -> Settings {
        let mut cfg = running.clone();
        for (robot, files) in &self.files {
            let others = cfg.others.entry(robot.clone());
            others.or_insert_with(|| files.clone());
        }
        cfg.gone.clone_from(&self.gone);
        // A description of the person's own that is gone cannot be shown: it is
        // named instead.
        let chosen = self.robot.as_deref();
        let last = self.robot.as_ref().filter(|_| untouched(running, chosen));
        cfg.gone_robot = last
            .filter(|robot| self.gone.contains(Path::new(robot.as_str())))
            .cloned();
        let robot = last.filter(|_| cfg.gone_robot.is_none());
        if let Some(robot) = robot {
            cfg.robot.clone_from(robot);
            let files = self.files.get(robot).cloned().unwrap_or_default();
            files.into_settings(&mut cfg);
            if [&cfg.whole, &cfg.mcu, &cfg.nav]
                .iter()
                .all(|library| library.as_os_str().is_empty())
            {
                cfg.offer = true;
                cfg.fill_offered();
            }
        }
        let shown = cfg.robot_value().to_owned();
        cfg.others.remove(&shown);
        cfg
    }

    /// What an app that starts a run by itself starts with, where `cfg` is
    /// its own: the robot and sources last applied. Where they cannot run,
    /// the robot stays with its demo firmware and [`Settings::instead_of`]
    /// says why. So it is with an image: a run changes it, which takes a
    /// person's click. It reads the disk: not for the window's thread.
    pub fn start(&self, cfg: Settings) -> Settings {
        self.start_where(cfg, |demo| demo.check().is_ok())
    }

    fn start_where(&self, cfg: Settings, runs: impl Fn(&Settings) -> bool) -> Settings {
        let chosen = self.robot.as_deref();
        let Some(robot) = chosen.filter(|_| untouched(&cfg, chosen)) else {
            return cfg;
        };
        let demo = Settings {
            robot: robot.to_owned(),
            offer: true,
            whole: PathBuf::new(),
            mcu: PathBuf::new(),
            nav: PathBuf::new(),
            ..cfg.clone()
        };
        // As Start session would take the form.
        let mut own = demo.clone();
        let applied = self.form(&cfg);
        let why = match crate::setup::Setup::new(&applied)
            .and_then(|setup| setup.apply(&mut own, |file| file.of_settings(&applied).clone()))
        {
            Ok(()) => {
                own.offer = false;
                let images = [&own.flash, &own.boot, &own.linux_image];
                let image = images.iter().any(|file| !file.as_os_str().is_empty());
                own.check()
                    .err()
                    .or_else(|| image.then(s::scene_image_waits))
            }
            Err(why) => Some(why),
        };
        let Some(why) = why else {
            return own;
        };
        // A description that is gone is what is missing, whatever follows.
        let why = match self.gone.contains(Path::new(robot)) {
            true => s::error_missing_file(robot),
            false => why,
        };
        let mut demo = demo;
        demo.fill_offered();
        let waits = why == s::scene_image_waits();
        let mut other = if runs(&demo) { demo } else { cfg };
        other.instead_of = Some(if waits {
            why
        } else {
            s::scene_demo_instead(&why)
        });
        other
    }

    /// Note which remembered files are gone, and read a remembered description
    /// of the person's own. It reads the disk: not for the window's thread.
    pub(crate) fn look(&mut self) {
        let remembered = self.files.values().flat_map(Files::paths);
        let described = self
            .robot
            .as_ref()
            .filter(|robot| sweepersim_robot_catalog::by_name(robot).is_none());
        self.gone = remembered
            .cloned()
            .chain(described.map(PathBuf::from))
            .filter(|path| !path.as_os_str().is_empty() && !path.exists())
            .collect();
        if let Some(robot) = described {
            // What cannot be read now is said when it is chosen.
            let _ = crate::catalog::read(robot);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_remembered_description_that_is_gone_is_named_in_the_form() {
        let lost = "no-such-folder/robot.sdf";
        let mut chosen = Chosen {
            robot: Some(lost.into()),
            ..Chosen::default()
        };
        chosen.look();
        let started = Settings::default_scene();
        let form = chosen.form(&started);
        assert_eq!(form.robot, "");
        let setup = crate::setup::Setup::new(&form).unwrap();
        assert_eq!(
            setup.gone_robot(),
            Some(crate::strings::error_missing_file(lost))
        );
        // A run started with a robot of its own says nothing of it.
        let other = Settings {
            robot: "switchbot_k10_plus".into(),
            ..started
        };
        assert_eq!(chosen.form(&other).gone_robot, None);
    }

    fn chose(robot: &str, linux_image: &str) -> Chosen {
        let mut applied = Settings::default_scene();
        applied.robot = robot.into();
        applied.linux_image = linux_image.into();
        let mut chosen = Chosen::default();
        chosen.remember(&applied);
        chosen.look();
        chosen
    }

    /// A start an app makes by itself, in a room of the sources.
    fn by_itself() -> Settings {
        let room = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../crates/engine/tests/fixtures/room.json");
        Settings {
            scene: room,
            ..Settings::default_scene()
        }
    }

    #[test]
    fn an_app_starts_by_itself_with_the_robot_and_sources_last_applied() {
        let image = by_itself().scene.to_string_lossy().into_owned();
        // A library of the person's own is one of the sources.
        let mut applied = Settings::default_scene();
        applied.whole = image.clone().into();
        let mut chosen = Chosen::default();
        chosen.remember(&applied);
        let start = chosen.start(by_itself());
        assert_eq!(
            (start.whole, start.instead_of),
            (PathBuf::from(image), None)
        );
    }

    #[test]
    fn an_image_is_not_run_without_a_click() {
        let image = by_itself().scene.to_string_lossy().into_owned();
        let chosen = chose("switchbot_k10_plus", &image);
        let start = chosen.start_where(by_itself(), |_| true);
        assert_eq!(start.robot, "switchbot_k10_plus");
        assert_eq!(start.linux_image, PathBuf::new());
        assert_eq!(start.instead_of, Some(s::scene_image_waits()));
        assert_eq!(chosen.form(&start).linux_image, PathBuf::from(image));
    }

    #[test]
    fn a_gone_image_leaves_the_robot_with_its_demo_and_is_said() {
        let gone = "no-such-folder/flash.bin";
        let chosen = chose("switchbot_k10_plus", gone);
        let start = chosen.start_where(by_itself(), |_| true);
        assert_eq!(start.robot, "switchbot_k10_plus");
        assert_eq!(start.linux_image, PathBuf::new());
        let why = s::scene_demo_instead(&s::error_missing_file(gone));
        assert_eq!(start.instead_of, Some(why));
        // Without its demo firmware the app's own start is left.
        let bare = chosen.start_where(by_itself(), |_| false);
        assert_eq!(bare.robot, "");
        assert_eq!(bare.instead_of, start.instead_of);
        // The form still shows what was chosen.
        let form = chosen.form(&start);
        assert_eq!(form.linux_image, PathBuf::from(gone));
        assert_eq!(form.robot, "switchbot_k10_plus");
    }

    #[test]
    fn a_start_with_a_robot_of_its_own_is_left_as_it_is() {
        let chosen = chose("switchbot_k10_plus", "no-such-folder/flash.bin");
        let named = Settings {
            robot: "roborock_s50".into(),
            ..by_itself()
        };
        let start = chosen.start(named);
        assert_eq!(
            (start.robot.as_str(), &start.instead_of),
            ("roborock_s50", &None)
        );
        // A description that is gone leaves the default robot and is named.
        let lost = "no-such-folder/robot.sdf";
        let mut chosen = Chosen {
            robot: Some(lost.into()),
            ..Chosen::default()
        };
        chosen.look();
        let start = chosen.start(by_itself());
        assert_eq!(start.robot, "");
        let why = s::scene_demo_instead(&s::error_missing_file(lost));
        assert_eq!(start.instead_of, Some(why));
    }

    #[test]
    fn all_the_files_of_a_robot_that_was_left_are_kept() {
        let left = Files {
            boot: "boot".into(),
            flash: "flash".into(),
            ..Files::default()
        };
        let mut applied = Settings::default_scene();
        applied
            .others
            .insert("switchbot_k10_plus".into(), left.clone());
        let mut chosen = Chosen::default();
        chosen.remember(&applied);
        let form = chosen.form(&Settings::default_scene());
        assert_eq!(form.others["switchbot_k10_plus"], left);
    }
}
