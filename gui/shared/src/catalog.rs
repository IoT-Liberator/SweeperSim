// SPDX-License-Identifier: Apache-2.0
//! The engine's list of robots, version 1 (`sweepersim_catalog_v1`,
//! native-options.h), read once and kept: a read parses every description and
//! loads the example libraries, so it belongs off the thread that draws.
use crate::strings as s;
use crate::{collect, ffi, geometry::Geometry, Result};
use serde::Deserialize;
use std::{collections::BTreeMap, ffi::CString, sync::Mutex};

/// The robots read so far, by their `--robot` value.
static KEPT: Mutex<BTreeMap<String, Robot>> = Mutex::new(BTreeMap::new());

#[cfg(test)]
thread_local!(static READS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) });

/// What may fill a processor slot.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    Image,
    RegisterLibrary,
    FirmwareLibrary,
}

/// One form of an emulated processor's image.
#[derive(Clone, Deserialize)]
pub struct Form {
    /// `flash`, `boot_directory`, `kernel` or `flash_image`; the first is needed.
    pub files: Vec<String>,
    pub warning: Option<String>,
    pub map_saving: bool,
}

#[derive(Clone, Deserialize)]
pub struct Processor {
    pub slot: String,
    /// The description's word: `navigation`, `motion` or `both`.
    pub role: String,
    pub chip: Option<String>,
    pub core: Option<String>,
    pub linux: Option<bool>,
    pub images: Vec<Form>,
}

#[derive(Clone, Deserialize)]
pub struct Robot {
    /// What `--robot` takes for a built-in one.
    pub name: String,
    /// The number a firmware library states it is for.
    pub profile: u32,
    pub geometry: Geometry,
    pub processors: Vec<Processor>,
    /// Every set of processors a session may fill, by slot.
    pub choices: Vec<BTreeMap<String, Kind>>,
    pub libraries_only: Option<String>,
    pub mcu_bench: bool,
    /// The example libraries the robot is offered first, by slot.
    pub offered: BTreeMap<String, std::path::PathBuf>,
}

#[derive(Deserialize)]
struct Catalog {
    version: u32,
    robots: Vec<Robot>,
}

/// The robot that `--robot value` selects: the one kept, else read now.
pub fn robot(value: &str) -> Result<Robot> {
    if let Some(robot) = kept(value) {
        return Ok(robot);
    }
    read(value)?;
    kept(value).ok_or_else(|| s::error_no_robot())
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
    let own = sweepersim_robots::by_name(value).is_none();
    let extra: &[&str] = if own { &[value] } else { &[] };
    let extra = CString::new(serde_json::json!(extra).to_string()).map_err(|e| e.to_string())?;
    let folder = crate::output();
    let examples = crate::EXAMPLES.map(|name| crate::beside(&folder, name));
    let examples =
        CString::new(serde_json::json!(examples).to_string()).map_err(|e| e.to_string())?;
    let mut reply = Vec::<u8>::new();
    if unsafe {
        ffi::catalog(
            extra.as_ptr(),
            examples.as_ptr(),
            collect,
            (&mut reply as *mut Vec<u8>) as usize,
        )
    } != 0
    {
        return Err(String::from_utf8_lossy(&reply).into_owned());
    }
    let mut catalog: Catalog = serde_json::from_slice(&reply).map_err(|e| e.to_string())?;
    if catalog.version != 1 {
        return Err(s::error_catalog_format());
    }
    let mut kept = lock();
    if own {
        // The file's robot comes after the built-in ones.
        let robot = catalog.robots.pop().ok_or_else(|| s::error_no_robot())?;
        kept.insert(value.to_owned(), robot);
    }
    kept.extend(catalog.robots.into_iter().map(|r| (r.name.clone(), r)));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_robots_are_read_once() {
        let value = sweepersim_robots::default_robot().name;
        for robot in sweepersim_robots::ROBOTS {
            self::robot(robot.name).unwrap();
        }
        self::robot(value).unwrap();
        assert!(ready());
        assert!(READS.with(std::cell::Cell::get) <= 1);
    }
}
