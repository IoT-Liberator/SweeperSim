// SPDX-License-Identifier: Apache-2.0
//! The robot last chosen in the settings and the files given to each robot's
//! processors. The settings form starts from them; no run does.
use crate::cpu_engine::CpuEngine;
use crate::next_session::Settings;
use crate::setup::Fill;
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

/// The settings name no robot and no file of the person's: they are the ones
/// an app starts with by itself.
fn untouched(cfg: &Settings) -> bool {
    let files = [&cfg.flash, &cfg.boot, &cfg.kernel, &cfg.linux_image];
    cfg.robot.is_empty()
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
        let last = self.robot.as_ref().filter(|_| untouched(running));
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
