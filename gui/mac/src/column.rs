// SPDX-License-Identifier: Apache-2.0
//! The robot column: the labels of the sensor drawing, the value beside each,
//! the telemetry tiles and the joints.
use crate::abi::{answer, text, Write};
use serde_json::{json, Value};
use std::{
    ffi::{c_char, c_void},
    path::PathBuf,
};
use sweepersim_engine::{
    host::{LiveRow, McuRow, PhysicsRow},
    view::PhysicsV1,
};
use sweepersim_gui_shared::{
    column::{self, Joint, State},
    geometry::{self, Drawn, Part},
    mcu_live, readouts, strings,
};

pub const LIDAR: u32 = 1;
pub const DATA_READY: u32 = 2;
pub const RECORD_WHOLE: u32 = 4;

/// The run's row as the views draw it: an MCU alone tells where it stands.
pub fn live_row(live: Option<&LiveRow>, mcu: Option<&McuRow>) -> LiveRow {
    match mcu {
        Some(row) => mcu_live::live_row(row, live),
        None => live.copied().unwrap_or_default(),
    }
}

/// A sample of the views' history as the row it came from.
pub fn physics_row(s: &PhysicsV1) -> PhysicsRow {
    PhysicsRow {
        // The views count the MCU's ticks, 72 to the microsecond.
        ns: (u128::from(s.ticks) * 1000 / 72) as u64,
        sequence: s.sequence,
        roll: s.roll,
        pitch: s.pitch,
        accel: s.accel,
        yaw_rate: s.yaw_rate,
        suspension: s.suspension,
        angle: s.angle,
        speed: s.speed,
        load: s.load,
        swivel: s.swivel,
        roller: s.roller,
        bumper: s.bumper,
        cap: s.cap,
        head: s.head,
        rpm: s.rpm,
        flags: s.flags,
        ..PhysicsRow::default()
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

/// What the column says of `row`. `edges` is the count an MCU alone tells.
fn column_of(row: LiveRow, flags: u32, edges: Option<u64>, drdy: u64, bus: Option<&str>) -> Value {
    let whole = flags & RECORD_WHOLE != 0;
    let lidar = flags & LIDAR != 0;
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
        flags & DATA_READY != 0,
        edges.filter(|_| whole),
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

fn joints_of(p: &PhysicsRow, lidar: bool) -> Value {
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

/// # Safety
/// The arguments are as words.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_words_column_v1(
    live: *const LiveRow,
    mcu: *const McuRow,
    flags: u32,
    drdy: u64,
    imu_bus: *const c_char,
    out: Option<Write>,
    user: *mut c_void,
) -> i32 {
    // SAFETY: each is NULL or a row of session.h (words.h).
    let (live, mcu) = unsafe { (live.as_ref(), mcu.as_ref()) };
    // SAFETY: NULL or a string that lasts the call (words.h).
    let bus = unsafe { text(imu_bus) };
    // SAFETY: `out` and `user` are the caller's, as words.h says.
    unsafe {
        answer(out, user, || {
            let row = live_row(live, mcu);
            let edges = mcu.map(|m| m.imu_edges);
            let bus = (!bus.is_empty()).then_some(bus);
            Ok(column_of(row, flags, edges, drdy, bus))
        })
    }
}

/// # Safety
/// The arguments are as words.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_words_joints_v1(
    physics: *const PhysicsV1,
    flags: u32,
    out: Option<Write>,
    user: *mut c_void,
) -> i32 {
    // SAFETY: NULL or one physics sample (words.h).
    let physics = unsafe { physics.as_ref() };
    // SAFETY: `out` and `user` are the caller's, as words.h says.
    unsafe {
        answer(out, user, || {
            let row = physics_row(physics.ok_or("no sample")?);
            Ok(joints_of(&row, flags & LIDAR != 0))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_robot_has_labels_and_a_column_without_a_row_has_no_signal() {
        let robots = robots(&[]).unwrap();
        let s50 = robots["roborock_s50"].as_array().unwrap();
        assert!(s50
            .iter()
            .any(|c| c["part"] == "lidar" && c["left"] == false));
        let column = column_of(live_row(None, None), LIDAR, None, 0, Some("SPI2"));
        assert_eq!(column["parts"]["imu"]["state"], "no_signal");
        assert_eq!(column["tiles"].as_array().unwrap().len(), 6);
        assert!(column["tiles"][4]["title"]
            .as_str()
            .unwrap()
            .ends_with("SPI2"));
    }

    #[test]
    fn a_sample_of_the_views_is_the_step_it_came_from() {
        let sample = PhysicsV1 {
            ticks: 72_000_000,
            yaw_rate: 1.5,
            ..Default::default()
        };
        let row = physics_row(&sample);
        assert_eq!((row.ns, row.yaw_rate), (1_000_000_000, 1.5));
        assert_eq!(
            joints_of(&row, false)["paired"].as_array().unwrap().len(),
            4
        );
    }
}
