// SPDX-License-Identifier: Apache-2.0
//! The sync chip, the status bar, the robot's map and the counters of a run.
use crate::abi::{answer, text, Write};
use serde::Deserialize;
use serde_json::{json, Value};
use std::{
    collections::BTreeMap,
    ffi::{c_char, c_void},
};
use sweepersim_gui_shared::{
    map::Said,
    speed, strings as s,
    sync::{self, Mark, SyncState},
    units,
};

/// The run as the app tells it.
#[derive(Deserialize, Default)]
#[serde(default)]
struct Run {
    bench: bool,
    board: bool,
    motor: bool,
    running: bool,
    /// The speed asked for, 0 for as fast as it goes, and the one reached.
    asked: f64,
    reached: Option<f64>,
    gap_ms: Option<f64>,
    lagging: bool,
    seconds: Option<f64>,
    tick: Option<u64>,
    clock: Option<String>,
    led: Option<f64>,
    counters: BTreeMap<String, u64>,
}

fn run_of(run: Run) -> Value {
    let gap = run.gap_ms.map(|ms| (ms, run.lagging));
    let chip = SyncState {
        bench: run.bench,
        motor: run.motor,
        running: run.running,
        reached: run.reached.map(|reached| speed::shown(run.asked, reached)),
        gap,
    }
    .chip();
    let marks: Vec<Value> = chip
        .marks
        .into_iter()
        .map(|(name, mark)| {
            let mark = mark.map(|mark| match mark {
                Mark::InStep => "ok",
                Mark::Lagging => "lagging",
                Mark::Idle => "idle",
            });
            json!({"name": name, "mark": mark})
        })
        .collect();
    let mode = if run.bench {
        s::bench_title()
    } else if run.board {
        s::status_mode_board()
    } else {
        s::settings_native_library()
    };
    let mut counted = BTreeMap::new();
    if run.board {
        let counters = run.counters.into_iter();
        counted.extend(counters.map(|(name, value)| (name, value.to_string())));
    }
    sync::counted(&mut counted, gap, run.led);
    json!({
        "chip": {"marks": marks, "note": chip.note, "speed": chip.speed,
            "offset": chip.offset, "spoken": chip.spoken},
        "time": run.seconds.map(units::clock),
        "tick": run.tick.map(|tick| tick.to_string()),
        "mode": mode,
        "modelled": run.clock.filter(|_| run.motor).map(|c| s::status_modelled_time(&c)),
        "counted": counted,
    })
}

/// The robot's map as the app has read it.
#[derive(Deserialize, Default)]
#[serde(default)]
struct Map {
    bench: bool,
    told: bool,
    running: bool,
    status: Option<u32>,
    why: String,
    width: u32,
    height: u32,
    cell: f64,
    walls: u64,
    rooms: Option<u64>,
    path: u64,
    time: Option<f64>,
    pairs: u32,
    fit: Option<[f64; 3]>,
    pose: Option<[f64; 2]>,
}

fn map_of(m: Map) -> Value {
    let said = Said {
        bench: m.bench,
        told: m.told,
        running: m.running,
        status: m.status,
        why: m.why,
        width: m.width,
        height: m.height,
        cell: m.cell,
        walls: m.walls,
        rooms: m.rooms,
        path: m.path,
        time: m.time,
        pairs: m.pairs,
        fit: m.fit,
        pose: m.pose,
    };
    json!({"state": said.state(), "line": said.line(), "summary": said.summary(),
        "alignment": said.alignment(), "orientation": said.orientation(),
        "description": said.description()})
}

/// # Safety
/// The arguments are as words.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_words_run_v1(
    run_json: *const c_char,
    out: Option<Write>,
    user: *mut c_void,
) -> i32 {
    // SAFETY: NULL or a string that lasts the call (words.h).
    let run = unsafe { text(run_json) };
    // SAFETY: `out` and `user` are the caller's, as words.h says.
    unsafe {
        answer(out, user, || {
            Ok(run_of(
                serde_json::from_str(run).map_err(|e| e.to_string())?,
            ))
        })
    }
}

/// # Safety
/// The arguments are as words.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_words_map_v1(
    map_json: *const c_char,
    out: Option<Write>,
    user: *mut c_void,
) -> i32 {
    // SAFETY: NULL or a string that lasts the call (words.h).
    let map = unsafe { text(map_json) };
    // SAFETY: `out` and `user` are the caller's, as words.h says.
    unsafe {
        answer(out, user, || {
            Ok(map_of(
                serde_json::from_str(map).map_err(|e| e.to_string())?,
            ))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_run_marks_its_processors_and_tells_its_time() {
        let said = run_of(Run {
            board: true,
            motor: true,
            running: true,
            asked: 4.,
            reached: Some(3.9),
            gap_ms: Some(0.5),
            seconds: Some(61.5),
            clock: Some("72".into()),
            ..Run::default()
        });
        assert_eq!(said["chip"]["marks"][0]["mark"], "ok");
        assert_eq!(said["chip"]["speed"], "4.00×");
        assert_eq!(said["time"], "01:01.500");
        assert!(said["tick"].is_null());
        assert_eq!(
            said["counted"]["clock_gap"]
                .as_str()
                .unwrap()
                .split(' ')
                .next(),
            Some("0.500")
        );
    }

    #[test]
    fn a_map_waits_for_its_poses() {
        let said = map_of(Map {
            told: true,
            status: Some(0),
            width: 2,
            height: 2,
            cell: 0.05,
            pairs: 2,
            time: Some(1.),
            ..Map::default()
        });
        assert_eq!(said["alignment"], s::map_poses_wanted(2, 5));
        assert!(
            said["line"].as_str().unwrap().ends_with("T+ 00:01.000"),
            "{said}"
        );
        assert!(said["state"].is_null());
    }
}
