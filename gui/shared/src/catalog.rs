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

/// The robot that `--robot value` selects: the one kept, else read now.
pub fn robot(value: &str) -> Result<Robot> {
    let value = canonical(value);
    if let Some(robot) = kept(value) {
        return Ok(robot);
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

fn kept(value: &str) -> Option<Robot> {
    lock().get(value).cloned()
}

/// Read every built-in robot, and `value`'s own description again if it is a
/// file, and keep them.
pub fn read(value: &str) -> Result<()> {
    #[cfg(test)]
    READS.with(|n| n.set(n.get() + 1));
    let value = canonical(value);
    let own = sweepersim_robot_catalog::by_name(value).is_none();
    let extra: Vec<PathBuf> = if own { vec![value.into()] } else { Vec::new() };
    let folder = crate::libraries();
    let examples: Vec<PathBuf> = crate::examples()
        .map(|name| crate::beside(&folder, name))
        .collect();
    let listed = EngineHost::new(HostSettings::default())
        .catalog(&extra)
        .map_err(|e| e.to_string())?;
    let examples = read_firmware(&examples);
    let mut robots: Vec<Robot> = listed
        .into_iter()
        .map(|r| Robot::new(r, &examples))
        .collect();
    let mut kept = lock();
    if own {
        // The file's robot comes after the built-in ones.
        let robot = robots.pop().ok_or_else(|| s::error_no_robot())?;
        kept.insert(value.to_owned(), robot);
    }
    kept.extend(robots.into_iter().map(|r| (r.name.clone(), r)));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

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
