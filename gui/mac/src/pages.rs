// SPDX-License-Identifier: Apache-2.0
//! The pages of the details window.
use crate::{column::live_row, taken::Taken};
use serde::Deserialize;
use std::collections::BTreeMap;
use sweepersim_gui_shared::{geometry::Part, inspector, strings as s};

/// The page asked for, and what the window alone knows for it.
#[derive(Deserialize, Default)]
#[serde(default, deny_unknown_fields)]
pub struct Page {
    /// "chassis", "motors", "imu", "sensors", "processors" or "power".
    pub name: String,
    /// The run the window shows, 0 for none.
    pub run: u64,
    pub lidar: bool,
    /// Where the history of the joints stands; the newest without one.
    pub tick: Option<u64>,
    /// The sensors of the robot's drawing: label and part.
    pub sensors: Vec<(String, String)>,
    /// What the run counts.
    pub counters: BTreeMap<String, String>,
}

pub fn page_of(ask: &Page, taken: &Taken) -> Result<String, String> {
    let row = live_row(taken.live.as_ref(), taken.mcu.as_ref());
    let physics = taken.physics.as_ref();
    let lidar = ask.lidar;
    Ok(match ask.name.as_str() {
        "chassis" => inspector::chassis_page(
            taken.samples,
            taken.lost,
            taken.events_lost,
            &physics.copied().unwrap_or_default(),
            lidar,
        ),
        "motors" => inspector::motion_page(row, lidar),
        "imu" => inspector::imu_page(row, physics, &taken.truth, lidar),
        "sensors" => {
            let part = |name: &str| Part::NAMED.iter().find(|n| n.0 == name).map(|n| n.1);
            let labels = ask.sensors.iter();
            let labels = labels.filter_map(|(label, name)| Some((label.clone(), part(name)?)));
            inspector::sensors_page(row, labels)
        }
        "processors" => inspector::counters_page(&ask.counters),
        // Without a recording of the electrical channels there is none to show.
        "power" => taken
            .electrical
            .map_or_else(s::inspector_new_recording, inspector::power_page),
        other => return Err(format!("no page {other}")),
    })
}
