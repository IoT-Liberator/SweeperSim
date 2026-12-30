// SPDX-License-Identifier: Apache-2.0
//! The robot column: the labels of the sensor drawing, the value beside each,
//! the telemetry tiles and the joints.
use crate::{
    abi::{answer, text, Write},
    taken::Taken,
};
use serde::Deserialize;
use serde_json::{json, Value};
use std::{
    ffi::{c_char, c_void},
    path::PathBuf,
};
use sweepersim_engine::host::{LiveRow, McuRow, PhysicsRow};
use sweepersim_gui_shared::{
    channels::Source,
    column::{self, Joint, State},
    geometry::{self, Drawn, Part},
    mcu_live, readouts, strings,
};

/// What the window knows of the robot the column draws.
#[derive(Deserialize, Default)]
#[serde(default, deny_unknown_fields)]
pub struct Column {
    /// The run the window shows, 0 for none.
    pub run: u64,
    /// The robot has a scanner.
    pub lidar: bool,
    /// Its board names the pin of the IMU's data-ready edges.
    pub data_ready: bool,
    /// The IMU's bus, where the board names it.
    pub imu_bus: Option<String>,
}

/// The run's row as the views draw it: an MCU alone tells where it stands.
pub fn live_row(live: Option<&LiveRow>, mcu: Option<&McuRow>) -> LiveRow {
    match mcu {
        Some(row) => mcu_live::live_row(row, live),
        None => live.copied().unwrap_or_default(),
    }
}

fn robots(extra: &[PathBuf]) -> Result<Value, String> {
    let robots = geometry::all(extra)?.into_iter().map(|(name, geometry)| {
        let labels = geometry.callouts().into_iter().map(|c| {
            json!({"name": c.name, "part": c.part.name(), "left": c.left,
                "at": [c.at.0, c.at.1], "detail": c.detail})
        });
        (name, Value::Array(labels.collect()))
    });
    Ok(Value::Object(robots.collect()))
}

/// What the column says of the run: its values only while it goes on.
pub fn column_of(ask: &Column, taken: &Taken) -> Value {
    // An MCU alone is drawn from its own row.
    let live = taken
        .live
        .as_ref()
        .filter(|_| taken.running && !taken.bench);
    let mcu = taken.mcu.as_ref().filter(|_| taken.running);
    let row = live_row(live, mcu);
    // A lost span of the transfers takes their count away.
    let whole = !taken.gaps;
    let drdy = taken.counts[Source::ImuDataReady as usize];
    let (lidar, bus) = (ask.lidar, ask.imu_bus.as_deref());
    let parts = Part::NAMED.iter().map(|&(name, part)| {
        let r = column::reading(row, part);
        let state = match r.state {
            State::Normal => "normal",
            State::Alert => "alert",
            State::NoSignal => "no_signal",
            State::NotModelled => "not_modelled",
        };
        let said = json!({"state": state, "text": r.text, "detail": r.detail, "rate": r.rate});
        (name.to_owned(), said)
    });
    let tiles = column::tiles(
        row,
        ask.data_ready,
        mcu.map(|m| m.imu_edges).filter(|_| whole),
        if whole { drdy } else { 0 },
        lidar,
    );
    let tiles = readouts::tile_titles(bus, lidar)
        .into_iter()
        .zip(tiles)
        .map(|(title, t)| {
            json!({"title": title, "value": t.value, "note": t.note, "help": t.help,
                "unavailable": t.unavailable})
        });
    json!({"parts": Value::Object(parts.collect()), "tiles": tiles.collect::<Vec<_>>()})
}

pub fn joints_of(p: &PhysicsRow, lidar: bool) -> Value {
    let (single, paired) = column::joints(p, lidar);
    let list = |joints: Vec<Joint>| {
        let rows = joints
            .into_iter()
            .map(|j| json!({"label": j.label, "value": j.value, "right": j.right}));
        rows.collect::<Vec<_>>()
    };
    json!({"single": list(single), "paired": list(paired)})
}

/// # Safety
/// The arguments are as words.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_words_robots_v1(
    extra_json: *const c_char,
    language: *const c_char,
    out: Option<Write>,
    user: *mut c_void,
) -> i32 {
    // SAFETY: each is NULL or a string that lasts the call (words.h).
    let (extra, language) = unsafe { (text(extra_json), text(language)) };
    // SAFETY: `out` and `user` are the caller's, as words.h says.
    unsafe {
        answer(out, user, || {
            strings::set_language(language);
            let extra: Vec<PathBuf> = if extra.is_empty() {
                Vec::new()
            } else {
                serde_json::from_str(extra).map_err(|e| e.to_string())?
            };
            robots(&extra)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_robot_has_labels() {
        let robots = robots(&[]).unwrap();
        let s50 = robots["roborock_s50"].as_array().unwrap();
        assert_eq!(s50.len(), 11);
        assert!(s50
            .iter()
            .any(|c| c["part"] == "lidar" && c["left"] == false));
    }
}
