// SPDX-License-Identifier: Apache-2.0
//! The engine's list of robots, version 1 (`sweepersim_catalog_v1`,
//! native-options.h).
use crate::strings as s;
use crate::{collect, ffi, geometry::Geometry, Result};
use serde::Deserialize;
use std::{collections::BTreeMap, ffi::CString};

/// What may fill a processor slot.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    Image,
    ProcessorLibrary,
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

/// The robot that `--robot value` selects.
pub fn robot(value: &str) -> Result<Robot> {
    let extra = CString::new(serde_json::json!([value]).to_string()).map_err(|e| e.to_string())?;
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
    catalog.robots.pop().ok_or_else(|| s::error_no_robot())
}
