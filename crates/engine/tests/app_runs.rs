// SPDX-License-Identifier: Apache-2.0
//! Runs an app starts and commands through the C functions of
//! `src/abi/session.h`, and the text it reads of them.
extern crate sweepersim_engine;
#[allow(dead_code)]
#[path = "common/c_session.rs"]
mod c_session;
#[path = "common/files.rs"]
mod files;
#[path = "common/images.rs"]
mod images;
#[path = "common/talker.rs"]
mod talker_image;

use c_session::Session;
use files::{built, build_dir, Scratch};
use serde_json::{json, Value};
use std::{fs, path::Path, sync::mpsc, thread, time::Duration};

fn scene() -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/room.json")
}

/// The S50 with one library in both processors' places.
fn libraries(pace: &str) -> Value {
    json!({"robot": "roborock_s50", "scene": scene(), "pace": pace,
        "slots": {"all": {"firmware_library": built(&build_dir(), "minimal_universal")}}})
}

/// The S50's MCU alone, running the talker.
fn alone(temp: &Scratch) -> Value {
    let image = temp.0.join("mcu.bin");
    fs::write(&image, talker_image::talker()).unwrap();
    json!({"robot": "roborock_s50", "scene": scene(), "pace": "maximum", "signal_interval_ms": 20,
        "slots": {"mcu": {"image": image}}})
}

/// The next line of the run's text that `wanted` takes.
fn line(session: &mut Session, text: &mut String, wanted: impl Fn(&str) -> bool) -> String {
    loop {
        while let Some(end) = text.find('\n') {
            let line: String = text.drain(..=end).collect();
            if wanted(line.trim_end()) {
                return line.trim_end().into();
            }
        }
        *text += &session.text().expect("the text ended first");
    }
}

#[test]
fn a_library_run_says_its_pauses_and_ends_its_text() {
    let mut session = Session::open(&libraries("real_time")).unwrap();
    assert_eq!(session.command(&json!("start")).unwrap()["state"], "paused");
    assert_eq!(session.command(&json!("resume")).unwrap()["state"], "running");
    let mut text = String::new();
    line(&mut session, &mut text, |l| l.starts_with("POSE "));
    assert_eq!(session.command(&json!("pause")).unwrap()["state"], "paused");
    line(&mut session, &mut text, |l| l == "CONTROL_PAUSE on");
    session.command(&json!({"input": {"button": {"id": "start"}}})).unwrap();
    session.command(&json!("resume")).unwrap();
    line(&mut session, &mut text, |l| l == "CONTROL_PAUSE off");
    line(&mut session, &mut text, |l| l == "ACK key 250ms");
    let ended = session.command(&json!("stop")).unwrap();
    assert_eq!((&ended["state"], &ended["error"]), (&json!("stopped"), &Value::Null));
    while session.text().is_some() {}
    // A run that has ended answers every command alike.
    assert_eq!(session.command(&json!("pause")).unwrap(), ended);
}

#[test]
fn a_run_stopped_before_it_starts_has_no_text() {
    let mut session = Session::open(&libraries("maximum")).unwrap();
    assert_eq!(session.command(&json!("stop")).unwrap()["state"], "stopped");
    assert_eq!(session.text(), None);
}

#[test]
fn a_waiting_read_ends_when_the_run_is_stopped_from_another_thread() {
    let mut session = Session::open(&libraries("real_time")).unwrap();
    session.command(&json!("start")).unwrap();
    let (done, ended) = mpsc::channel();
    let pointer = &mut session as *mut Session as usize;
    let reader = thread::spawn(move || {
        // SAFETY: read and command may run at once, and the thread is joined
        // before the session goes.
        let session = unsafe { &mut *(pointer as *mut Session) };
        while session.text().is_some() {}
        done.send(()).unwrap();
    });
    thread::sleep(Duration::from_millis(50));
    session.command(&json!("stop")).unwrap();
    ended.recv_timeout(Duration::from_secs(10)).expect("the read did not end");
    reader.join().unwrap();
}

#[test]
fn the_mcu_alone_tells_its_state_after_every_command() {
    let temp = Scratch::new();
    let mut session = Session::open(&alone(&temp)).unwrap();
    session.command(&json!("start")).unwrap();
    let lines = session.lines();
    let state = || -> Value {
        serde_json::from_str(&lines.recv_timeout(Duration::from_secs(60)).expect("no more states")).unwrap()
    };
    let first = state();
    assert_eq!((&first["ticks"], &first["error"]), (&json!(0), &Value::Null));
    assert_eq!(first["regs"].as_array().unwrap().len(), 23);
    // To the tick: one, then what makes a millisecond.
    session.command(&json!({"step": 13})).unwrap();
    let one = state()["ticks"].as_u64().unwrap();
    assert!((1..20).contains(&one), "{one}");
    session.command(&json!({"step": 1_000_000})).unwrap();
    let millisecond = state()["ticks"].as_u64().unwrap();
    assert!((72_000..72_100).contains(&millisecond), "{millisecond}");
    // Nothing but states, also around a pause.
    session.command(&json!("resume")).unwrap();
    session.command(&json!("pause")).unwrap();
    session.command(&json!({"input": {"place": [1.0, 1.0, 0.0]}})).unwrap();
    // The run answered the place, so its last state shows it, to a rounding
    // that differs between platforms.
    let ended = session.command(&json!("stop")).unwrap();
    let last: Value = serde_json::from_str(&lines.iter().last().unwrap()).unwrap();
    let pose: [f64; 3] = serde_json::from_value(last["lidar"]["pose"].clone()).unwrap();
    assert!(pose.iter().zip([1.0, 1.0, 0.0]).all(|(is, set)| (is - set).abs() < 1e-9), "{pose:?}");
    assert_eq!(ended["error"], Value::Null);
}

#[test]
fn the_states_of_an_mcu_alone_hold_every_ray_of_its_scanner() {
    let temp = Scratch::new();
    let mut session = Session::open(&alone(&temp)).unwrap();
    session.command(&json!("start")).unwrap();
    session.command(&json!({"step": 200_000_000})).unwrap();
    session.command(&json!("stop")).unwrap();
    let mut text = String::new();
    while let Some(more) = session.text() {
        text += &more;
    }
    let lidar: Vec<Value> =
        text.lines().map(|l| serde_json::from_str::<Value>(l).unwrap()["lidar"].take()).collect();
    let told: u64 = lidar.iter().map(|l| l["rays"].as_array().unwrap().len() as u64).sum();
    let total = lidar.last().unwrap()["total"].as_u64().unwrap();
    assert!(lidar.len() > 8 && total > 0);
    assert_eq!(told, total);
}

#[test]
fn an_mcu_alone_runs_until_its_imu_is_read_or_it_is_paused() {
    let temp = Scratch::new();
    let mut session = Session::open(&alone(&temp)).unwrap();
    session.command(&json!("start")).unwrap();
    let _lines = session.lines();
    assert_eq!(session.command(&json!("resume")).unwrap()["state"], "running");
    assert_eq!(session.command(&json!({"pace": 1.0})).unwrap()["state"], "running");
    // The talker never reads an IMU: this waits until it is paused.
    session.command(&json!({"run_until": "imu_read"})).unwrap();
    assert_eq!(session.command(&json!("pause")).unwrap()["state"], "paused");
}

#[test]
fn a_place_off_the_floor_is_refused_with_a_sentence() {
    let temp = Scratch::new();
    let mut config = alone(&temp);
    config["scene"] = json!(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/default/house.json"));
    let mut session = Session::open(&config).unwrap();
    session.command(&json!("start")).unwrap();
    let why = session.command(&json!({"input": {"place": [0.0, 0.0, 0.0]}})).unwrap_err();
    assert!(why.contains("no floor"), "{why}");
}

#[test]
fn what_cannot_be_done_is_a_sentence() {
    let mut config = libraries("real_time");
    config["scene"] = json!("/nowhere/house.json");
    let why = Session::open(&config).err().unwrap();
    assert!(why.contains("/nowhere/house.json"), "{why}");
    let why = Session::open(&json!({"robot": "nobody", "scene": scene(), "slots": {}})).err().unwrap();
    assert!(why.contains("nobody"), "{why}");
    let mut session = Session::open(&libraries("real_time")).unwrap();
    let why = session.command(&json!("dance")).unwrap_err();
    assert_eq!(why, "no such command: dance");
    let why = session.command(&json!("resume")).unwrap_err();
    assert!(!why.is_empty());
}

#[test]
fn a_library_run_that_is_traced_lists_its_keys() {
    let mut config = libraries("maximum");
    config["end_ns"] = json!(2_000_000_000u64);
    let mut session = Session::open(&config).unwrap();
    session.command(&json!("start")).unwrap();
    session.command(&json!({"trace": true})).unwrap();
    session.command(&json!({"input": {"button": {"id": "start"}}})).unwrap();
    session.command(&json!("resume")).unwrap();
    let mut text = String::new();
    // The key's row, on press and on release.
    line(&mut session, &mut text, |l| l.starts_with("MCU_EVENTS [[") && l.ends_with(",8,1,0]]"));
    line(&mut session, &mut text, |l| l.starts_with("MCU_EVENTS [[") && l.ends_with(",8,0,0]]"));
}

/// The S50's MCU alone, running `image`.
fn alone_with(temp: &Scratch, pace: &str, image: Vec<u8>) -> Value {
    let mut config = alone(temp);
    fs::write(temp.0.join("mcu.bin"), image).unwrap();
    config["pace"] = json!(pace);
    config
}

fn state_line(session: &mut Session, text: &mut String) -> Value {
    serde_json::from_str(&line(session, text, |_| true)).unwrap()
}

#[test]
fn a_bench_whose_mcu_halts_stays_open_and_says_why() {
    let temp = Scratch::new();
    let mut session = Session::open(&alone_with(&temp, "maximum", images::halting())).unwrap();
    session.command(&json!("start")).unwrap();
    let lines = session.lines();
    let state = |wait| lines.recv_timeout(Duration::from_millis(wait)).ok().map(|l| serde_json::from_str::<Value>(&l).unwrap());
    let reply = session.command(&json!({"step": 1_000_000})).unwrap();
    assert_eq!(reply["state"], "paused", "{reply}");
    let halted = loop {
        let state = state(60_000).expect("no more states");
        if !state["error"].is_null() {
            break state;
        }
    };
    assert_eq!(halted["regs"].as_array().unwrap().len(), 23);
    // It answers what is asked of it, and does not run on.
    for command in [json!({"step": 1_000_000}), json!({"input": {"drive": [0.1, 0.0]}}), json!("info")] {
        session.command(&command).unwrap_or_else(|why| panic!("{command}: {why}"));
    }
    while state(200).is_some() {}
    // An app that shows it running again hears that it is not.
    session.command(&json!("resume")).unwrap();
    assert_eq!(state(60_000).expect("nothing says that it is halted")["error"], halted["error"]);
    while session.command(&json!("info")).unwrap()["state"] != "paused" {
        thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(session.command(&json!("stop")).unwrap()["state"], "stopped");
}

#[test]
fn driving_ends_a_wait_for_a_reply() {
    let temp = Scratch::new();
    let mut session = Session::open(&alone_with(&temp, "real_time", images::answering_late())).unwrap();
    session.command(&json!("start")).unwrap();
    session.command(&json!({"run_until": "mcu_reply"})).unwrap();
    session.command(&json!({"input": {"drive": [0.0, 0.0]}})).unwrap();
    // Past the reply, the run goes on.
    let mut text = String::new();
    while state_line(&mut session, &mut text)["replies"] == 0 {}
    thread::sleep(Duration::from_millis(200));
    assert_eq!(session.command(&json!("info")).unwrap()["state"], "running");
    session.command(&json!("stop")).unwrap();
}

/// A recording that cannot be written is told when the run is stopped.
#[cfg(unix)]
#[test]
fn stopping_tells_that_the_recording_did_not_close() {
    let temp = Scratch::new();
    let path = temp.0.join("run.tlm");
    fs::write(&path, b"").unwrap();
    let read_only = fs::File::open(&path).unwrap();
    let mut config = libraries("real_time");
    config["record_descriptor"] = json!(std::os::fd::AsRawFd::as_raw_fd(&read_only));
    let mut session = Session::open(&config).unwrap();
    session.command(&json!("start")).unwrap();
    let ended = session.command(&json!("stop")).unwrap();
    assert!(ended["error"].as_str().is_some_and(|why| why.contains("telemetry")), "{ended}");
    assert_eq!(session.command(&json!("info")).unwrap(), ended);
}

#[test]
fn a_board_traced_before_its_start_lists_what_linux_did() {
    let library = |name| json!({"register_library": built(&build_dir(), name)});
    let mut session = Session::open(&json!({"robot": "roborock_s50", "scene": scene(), "pace": "maximum",
        "end_ns": 2_000_000_000u64,
        "slots": {"ap": library("s50_ap_registers"), "mcu": library("s50_mcu_registers")}}))
    .unwrap();
    session.command(&json!({"trace": true})).unwrap();
    session.command(&json!("start")).unwrap();
    session.command(&json!("resume")).unwrap();
    line(&mut session, &mut String::new(), |l| l.starts_with("LINUX_EVENTS "));
}

#[test]
fn an_mcu_alone_is_read_as_rows() {
    use sweepersim_engine::host::{McuRow, NameRow, PinRow, RayRow, ValueRow, MCU_HALTED};
    use sweepersim_engine::host::{LiveRow, TruthRow};
    let temp = Scratch::new();
    let mut session = Session::open(&alone(&temp)).unwrap();
    session.command(&json!("start")).unwrap();
    session.command(&json!({"step": 500_000_000})).unwrap();
    fn latest<T: Copy>(session: &Session, kind: u32, rows: &mut [T]) -> usize {
        session.take(kind, 0, rows).unwrap_or_else(|| panic!("kind {kind} is refused")).0
    }
    let mut mcu = [McuRow::default()];
    assert_eq!(latest(&session, 18, &mut mcu), 1);
    assert_eq!((mcu[0].tick, mcu[0].flags & MCU_HALTED, mcu[0].why[0]), (36_000_000, 0, 0));
    let mut registers = vec![ValueRow::default(); 256];
    let count = latest(&session, 19, &mut registers);
    for name in [&b"pc\0"[..], b"vtor\0", b"usart1.sr\0", b"spi2.cr1\0"] {
        assert!(registers[..count].iter().any(|row| row.name.starts_with(name)), "{name:?}");
    }
    let mut truth = [TruthRow::default()];
    let mut live = [LiveRow::default()];
    assert_eq!((latest(&session, 9, &mut truth), latest(&session, 10, &mut live)), (1, 1));
    assert!(live[0].ns <= 500_000_000 && truth[0].ns <= 500_000_000 && truth[0].ns > 400_000_000);
    assert!(latest(&session, 13, &mut vec![RayRow::default(); 4096]) > 0);
    // The talker's bytes, on a channel that has a name.
    let pins: Vec<PinRow> = session.history(6, PinRow::default());
    let names: Vec<NameRow> = session.history(8, NameRow::default());
    let console = names.iter().find(|row| row.name.starts_with(b"mcu.usart1.tx\0")).expect("the console has a name");
    assert!(pins.iter().all(|row| row.tick_hz == 72_000_000 && mcu[0].tick_hz == row.tick_hz));
    let sent: Vec<u8> = pins.iter().filter(|row| row.channel == console.id).map(|row| row.value as u8).collect();
    assert_eq!(sent, b"boot ok\n");
    session.command(&json!("stop")).unwrap();
}

/// The McuRow of `session` as it stands.
fn mcu(session: &Session) -> sweepersim_engine::host::McuRow {
    let mut row = [sweepersim_engine::host::McuRow::default()];
    assert_eq!(session.take(18, 0, &mut row).map(|taken| taken.0), Some(1));
    row[0]
}

fn why(session: &Session) -> String {
    let why = mcu(session).why;
    String::from_utf8_lossy(&why[..why.iter().position(|&b| b == 0).unwrap()]).into_owned()
}

#[test]
fn an_mcu_alone_counts_the_resets_its_firmware_asks_for() {
    let temp = Scratch::new();
    let mut session = Session::open(&alone_with(&temp, "maximum", images::resetting())).unwrap();
    session.command(&json!("start")).unwrap();
    session.command(&json!({"step": 10_000_000})).unwrap();
    assert!(why(&session).contains("SYSRESETREQ"), "{}", why(&session));
    assert_eq!(mcu(&session).resets, 1);
    session.command(&json!("stop")).unwrap();
}

#[test]
fn why_holds_what_the_last_command_was_refused_for() {
    let temp = Scratch::new();
    let mut config = alone(&temp);
    config["scene"] = json!(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/default/house.json"));
    let mut session = Session::open(&config).unwrap();
    session.command(&json!("start")).unwrap();
    session.command(&json!({"input": {"place": [0.0, 0.0, 0.0]}})).unwrap_err();
    assert!(why(&session).contains("no floor"), "{}", why(&session));
    // A line of state says nothing of it and leaves it.
    session.command(&json!({"step": 100_000_000})).unwrap();
    assert!(why(&session).contains("no floor"), "{}", why(&session));
    session.command(&json!({"input": {"drive": [0.0, 0.0]}})).unwrap();
    assert_eq!(why(&session), "");
    session.command(&json!("stop")).unwrap();
}

/// An MCU alone tells where it stands and what moves, and shows a turn of its
/// scanner while the turntable stands; after a placing its trail is anew.
#[test]
fn an_mcu_alone_tells_what_moves_and_previews_its_scan() {
    use sweepersim_engine::host::{RayRow, MCU_MOVES};
    let temp = Scratch::new();
    let config = alone_with(&temp, "maximum", vec![0, 0x50, 0, 0x20, 9, 0, 0, 8, 0xfe, 0xe7]);
    let mut session = Session::open(&config).unwrap();
    session.command(&json!("start")).unwrap();
    let mut rays = vec![RayRow::default(); 4096];
    let count = session.take(13, 0, &mut rays).unwrap().0;
    assert!(count > 0 && rays[..count].iter().all(|ray| ray.preview == 1), "{count}");
    let row = mcu(&session);
    assert!(row.flags & MCU_MOVES != 0 && row.scanner_rpm > 0.0 && row.reported == [-1; 4], "{row:?}");
    let start = row.pose;
    session.command(&json!({"step": 100_000_000})).unwrap();
    assert!(session.take(3, 0, &mut vec![[0.0f64; 2]; 16384]).unwrap().0 >= 1);
    session.command(&json!({"input": {"place": [start[0], start[1], 1.0]}})).unwrap();
    assert_eq!(session.take(3, 0, &mut vec![[0.0f64; 2]; 16384]).unwrap().0, 0);
    assert!((mcu(&session).pose[2] - 1.0).abs() < 1e-9);
    let count = session.take(13, 0, &mut rays).unwrap().0;
    assert!(count > 0 && rays[..count].iter().all(|ray| ray.preview == 1), "{count}");
}
