// SPDX-License-Identifier: Apache-2.0
//! The engine's list of robots, read once and kept: a read parses every
//! description and loads the example libraries, so it belongs off the thread
//! that draws.
use crate::board::Board;
use crate::parts::Removable;
use crate::strings as s;
use crate::Result;
use std::{collections::BTreeMap, path::PathBuf, sync::Mutex};
use sweepersim_engine::{
    host::{offered_firmware, read_firmware, EngineHost, ExampleFirmware, HostSettings, ImageKind},
    session::{Geometry, RobotDescriptor, SessionHost},
};

/// The robots read so far, by their `--robot` value.
static KEPT: Mutex<BTreeMap<String, Robot>> = Mutex::new(BTreeMap::new());
/// Why the person's own descriptions could not be read, as last read.
static REFUSED: Mutex<BTreeMap<String, String>> = Mutex::new(BTreeMap::new());

#[cfg(test)]
thread_local!(static READS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) });

/// One form of an emulated processor's image.
#[derive(Clone)]
pub struct Form {
    /// `flash`, `boot_directory`, `kernel` or `flash_image`; the first is needed.
    pub files: Vec<String>,
    pub warning: Option<String>,
    pub map_saving: bool,
    pub robot_map: bool,
    pub console_input: bool,
}

#[derive(Clone, Default)]
pub struct Processor {
    pub slot: String,
    /// The description's word: `navigation`, `motion` or `both`.
    pub role: String,
    pub chip: Option<String>,
    pub core: Option<String>,
    pub linux: Option<bool>,
    pub images: Vec<Form>,
    /// For a processor that can be emulated or virtualised: whether this
    /// computer can virtualise it.
    pub virtualisable: Option<bool>,
}

#[derive(Clone)]
pub struct Robot {
    /// What `--robot` takes for a built-in one.
    pub name: String,
    /// The number a firmware library states it is for.
    pub profile: u32,
    pub geometry: Geometry,
    pub board: Board,
    pub processors: Vec<Processor>,
    /// Every set of processors a session may fill, by slot.
    pub choices: Vec<BTreeMap<String, ImageKind>>,
    pub libraries_only: Option<String>,
    /// A run of firmware libraries tells the robot's own map and path.
    pub library_robot_map: bool,
    /// The emulated Linux chip has an ID, which a run can be given.
    pub chip_id: bool,
    /// The panel keys, of `start`, `dock` and `spot`.
    pub buttons: Vec<String>,
    /// The description wires them.
    pub keys_on_robot: bool,
    /// The parts a hand can take off it, each with whether it is on when a run
    /// starts.
    pub removable: Vec<(Removable, bool)>,
    /// The example libraries the robot is offered first, by slot.
    pub offered: BTreeMap<String, PathBuf>,
}

impl Robot {
    fn new(r: RobotDescriptor, examples: &[ExampleFirmware]) -> Self {
        let offered = offered_firmware(&r.model.sdf.to_string_lossy(), examples);
        let processors = r.processors.iter().map(|p| Processor {
            slot: p.slot.0.clone(),
            role: p.role.into(),
            chip: p.chip.clone(),
            core: p.core.map(Into::into),
            linux: p.linux,
            images: p
                .images
                .iter()
                .map(|i| Form {
                    files: i.files.iter().map(|&file| file.into()).collect(),
                    warning: i.warning.as_ref().map(|w| w.text().to_string()),
                    map_saving: i.map_saving,
                    robot_map: i.robot_map,
                    console_input: i.console_input,
                })
                .collect(),
            virtualisable: p.cpu.as_ref().map(|c| c.virtualize_refused.is_none()),
        });
        Self {
            processors: processors.collect(),
            choices: r
                .choices
                .into_iter()
                .map(|set| set.into_iter().map(|(slot, kind)| (slot.0, kind)).collect())
                .collect(),
            libraries_only: r.libraries_only,
            library_robot_map: r.library_robot_map,
            chip_id: r.chip_id,
            buttons: r.buttons.iter().map(|&key| key.into()).collect(),
            keys_on_robot: r.keys_on_robot,
            removable: r.removable,
            offered,
            name: r.model.id,
            profile: r.profile,
            geometry: r.geometry,
            board: r.board_names.into_iter().collect(),
        }
    }
}

/// The robot that `--robot value` selects: the one kept, else read now. A
/// description that was refused is not read again: that is [`read`]'s to do.
pub fn robot(value: &str) -> Result<Robot> {
    let value = canonical(value);
    if let Some(robot) = kept(value) {
        return Ok(robot);
    }
    if let Some(why) = refused().get(value) {
        return Err(why.clone());
    }
    read(value)?;
    kept(value).ok_or_else(|| s::error_no_robot())
}

/// `value`, or the name of the built-in robot it spells another way, as the
/// engine reads `--robot`: in either case, `_` as `-`.
pub(crate) fn canonical(value: &str) -> &str {
    let key = |name: &str| name.to_lowercase().replace('_', "-");
    let built_in = sweepersim_robot_catalog::ROBOTS
        .iter()
        .find(|robot| key(robot.name) == key(value));
    built_in.map_or(value, |robot| robot.name)
}

/// The robots can be asked for without reading anything.
pub fn ready() -> bool {
    !lock().is_empty()
}

fn lock() -> std::sync::MutexGuard<'static, BTreeMap<String, Robot>> {
    KEPT.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

fn refused() -> std::sync::MutexGuard<'static, BTreeMap<String, String>> {
    REFUSED
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

fn kept(value: &str) -> Option<Robot> {
    lock().get(value).cloned()
}

/// Read every built-in robot, and `value`'s own description again if it is a
/// file, and keep them. The built-in ones are kept also where the file is
/// refused.
pub fn read(value: &str) -> Result<()> {
    #[cfg(test)]
    READS.with(|n| n.set(n.get() + 1));
    let value = canonical(value);
    let folder = crate::libraries();
    let examples: Vec<PathBuf> = crate::examples()
        .map(|name| crate::beside(&folder, name))
        .collect();
    let examples = read_firmware(&examples);
    let listed = |extra: &[PathBuf]| -> Result<Vec<Robot>> {
        let listed = EngineHost::new(HostSettings::default())
            .catalog(extra)
            .map_err(|e| e.to_string())?;
        let robots = listed.into_iter().map(|r| Robot::new(r, &examples));
        Ok(robots.collect())
    };
    let own = sweepersim_robot_catalog::by_name(value).is_none();
    let extra: Vec<PathBuf> = if own { vec![value.into()] } else { Vec::new() };
    let (mut robots, refusal) = match listed(&extra) {
        Ok(robots) => (robots, None),
        Err(why) if own => (listed(&[])?, Some(why)),
        Err(why) => return Err(why),
    };
    let mut kept = lock();
    if let Some(why) = refusal {
        kept.extend(robots.into_iter().map(|r| (r.name.clone(), r)));
        refused().insert(value.to_owned(), why.clone());
        return Err(why);
    }
    if own {
        // The file's robot comes after the built-in ones.
        let robot = robots.pop().ok_or_else(|| s::error_no_robot())?;
        kept.insert(value.to_owned(), robot);
        refused().remove(value);
    }
    kept.extend(robots.into_iter().map(|r| (r.name.clone(), r)));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_refused_description_is_not_read_again_and_keeps_the_built_in_robots() {
        let file = std::env::temp_dir().join(format!("refused-{}.sdf", std::process::id()));
        std::fs::write(&file, "<sdf/>").unwrap();
        let value = file.to_str().unwrap();
        let why = read(value).unwrap_err();
        assert!(kept(sweepersim_robot_catalog::default_robot().name).is_some());
        let reads = READS.with(std::cell::Cell::get);
        assert_eq!(robot(value).err(), Some(why));
        assert_eq!(READS.with(std::cell::Cell::get), reads);
        std::fs::remove_file(&file).unwrap();
    }

    #[test]
    fn the_robots_are_read_once() {
        let value = sweepersim_robot_catalog::default_robot().name;
        for robot in sweepersim_robot_catalog::ROBOTS {
            self::robot(robot.name).unwrap();
        }
        self::robot(value).unwrap();
        // As `--robot` may spell it.
        self::robot("roborock-s6-pure").unwrap();
        assert!(ready());
        assert!(READS.with(std::cell::Cell::get) <= 1);
    }
}
