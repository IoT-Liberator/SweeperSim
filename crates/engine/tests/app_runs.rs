// SPDX-License-Identifier: Apache-2.0
//! Runs an app starts and commands through the C functions of
//! `src/abi/session.h`, and the rows it reads of them.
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
use files::{build_dir, built, Scratch};
use serde_json::{json, Value};
use std::{
    fs,
    path::Path,
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};
use sweepersim_engine::host::{
    MarkRow, McuRow, NameRow, PinRow, ValueRow, CHANNEL_NAMES, MCU_HALTED,
};

fn scene() -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json")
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

/// Look until `seen` finds something.
fn until<T>(session: &Session, seen: impl Fn(&Session) -> Option<T>) -> T {
    let begun = Instant::now();
    loop {
        if let Some(found) = seen(session) {
            return found;
        }
        assert!(begun.elapsed() < Duration::from_secs(60), "it did not come");
        thread::sleep(Duration::from_millis(1));
    }
}

/// The MCU alone as its latest state has it, once that is as `wanted`.
fn mcu_when(session: &Session, wanted: impl Fn(&McuRow) -> bool) -> McuRow {
    until(session, |session| {
        let mut row = [McuRow::default()];
        session.take(18, 0, &mut row)?;
        wanted(&row[0]).then_some(row[0])
    })
}

/// Wait for news until there is none left to come.
fn wait_out(session: &Session) {
    let mut news = 0;
    while let Some(now) = session.wait(news) {
        news = now;
    }
}

/// Return once the run has ended and nothing of it is new.
fn over(session: &mut Session) {
    let at = std::ptr::from_mut(session) as usize;
    let (done, ended) = mpsc::channel();
    let waiter = thread::spawn(move || {
        // SAFETY: wait may be called beside a command, and the thread is joined
        // before the session goes.
        wait_out(unsafe { &*(at as *const Session) });
        let _ = done.send(());
    });
    let in_time = ended.recv_timeout(Duration::from_secs(60)).is_ok();
    if !in_time {
        let _ = session.command(&json!("stop"));
    }
    waiter.join().unwrap();
    assert!(in_time, "the run did not end");
}

fn marks(session: &Session) -> Vec<MarkRow> {
    session.history(5, MarkRow::default())
}

#[test]
fn a_library_run_marks_its_pauses_and_keys_and_ends() {
    let mut session = Session::open(&libraries("real_time")).unwrap();
    assert_eq!(session.command(&json!("start")).unwrap()["state"], "paused");
    assert_eq!(
        session.command(&json!("resume")).unwrap()["state"],
        "running"
    );
    assert_eq!(session.command(&json!("pause")).unwrap()["state"], "paused");
    session
        .command(&json!({"input": {"button": {"id": "start"}}}))
        .unwrap();
    session.command(&json!("resume")).unwrap();
    // The press (6), after the pause that was asked for (2).
    let seen = until(&session, |s| {
        Some(marks(s)).filter(|marks| marks.iter().any(|mark| mark.kind == 6))
    });
    assert!(seen.iter().filter(|mark| mark.kind == 2).count() >= 2);
    let ended = session.command(&json!("stop")).unwrap();
    assert_eq!(
        (&ended["state"], &ended["error"]),
        (&json!("stopped"), &Value::Null)
    );
    over(&mut session);
    // A run that has ended answers every command alike.
    assert_eq!(session.command(&json!("pause")).unwrap(), ended);
}

#[test]
fn a_run_stopped_before_it_starts_has_nothing_to_wait_for() {
    let mut session = Session::open(&libraries("maximum")).unwrap();
    assert_eq!(session.command(&json!("stop")).unwrap()["state"], "stopped");
    over(&mut session);
}

#[test]
fn a_wait_ends_when_the_run_is_stopped_from_another_thread() {
    let mut session = Session::open(&libraries("real_time")).unwrap();
    session.command(&json!("start")).unwrap();
    let (done, ended) = mpsc::channel();
    let pointer = &mut session as *mut Session as usize;
    let reader = thread::spawn(move || {
        // SAFETY: wait and command may run at once, and the thread is joined
        // before the session goes.
        wait_out(unsafe { &*(pointer as *const Session) });
        done.send(()).unwrap();
    });
    thread::sleep(Duration::from_millis(50));
    session.command(&json!("stop")).unwrap();
    ended
        .recv_timeout(Duration::from_secs(10))
        .expect("the wait did not end");
    reader.join().unwrap();
}

#[test]
fn the_mcu_alone_shows_its_state_after_every_command() {
    let temp = Scratch::new();
    let mut session = Session::open(&alone(&temp)).unwrap();
    session.command(&json!("start")).unwrap();
    assert_eq!(mcu_when(&session, |_| true).tick, 0);
    let registers: Vec<ValueRow> = {
        let mut rows = vec![ValueRow::default(); 64];
        let (count, _) = session.take(19, 0, &mut rows).unwrap();
        rows.truncate(count);
        rows
    };
    assert!(registers.len() > 23, "{}", registers.len());
    // To the tick: one, then what makes a millisecond.
    session.command(&json!({"step": 13})).unwrap();
    let one = mcu_when(&session, |row| row.tick > 0).tick;
    assert!(one < 20, "{one}");
    session.command(&json!({"step": 1_000_000})).unwrap();
    let millisecond = mcu_when(&session, |row| row.tick > one).tick;
    assert!((72_000..72_100).contains(&millisecond), "{millisecond}");
    session.command(&json!("resume")).unwrap();
    session.command(&json!("pause")).unwrap();
    session
        .command(&json!({"input": {"place": [1.0, 1.0, 0.0]}}))
        .unwrap();
    // A rounding that differs between platforms.
    mcu_when(&session, |row| {
        row.pose
            .iter()
            .zip([1.0, 1.0, 0.0])
            .all(|(is, set)| (is - set).abs() < 1e-9)
    });
    assert_eq!(
        session.command(&json!("stop")).unwrap()["error"],
        Value::Null
    );
}

#[test]
fn an_mcu_alone_runs_until_its_imu_is_read_or_it_is_paused() {
    let temp = Scratch::new();
    let mut session = Session::open(&alone(&temp)).unwrap();
    session.command(&json!("start")).unwrap();
    assert_eq!(
        session.command(&json!("resume")).unwrap()["state"],
        "running"
    );
    assert_eq!(
        session.command(&json!({"pace": 1.0})).unwrap()["state"],
        "running"
    );
    // The talker never reads an IMU: this waits until it is paused.
    session.command(&json!({"run_until": "imu_read"})).unwrap();
    assert_eq!(session.command(&json!("pause")).unwrap()["state"], "paused");
}

#[test]
fn a_place_off_the_floor_is_refused_with_a_sentence() {
    let temp = Scratch::new();
    let mut config = alone(&temp);
    config["scene"] =
        json!(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/default/house.json"));
    let mut session = Session::open(&config).unwrap();
    session.command(&json!("start")).unwrap();
    let why = session
        .command(&json!({"input": {"place": [0.0, 0.0, 0.0]}}))
        .unwrap_err();
    assert!(why.contains("no floor"), "{why}");
}

#[test]
fn what_cannot_be_done_is_a_sentence() {
    let mut config = libraries("real_time");
    config["scene"] = json!("/nowhere/house.json");
    let why = Session::open(&config).err().unwrap();
    assert!(why.contains("/nowhere/house.json"), "{why}");
    let why = Session::open(&json!({"robot": "nobody", "scene": scene(), "slots": {}}))
        .err()
        .unwrap();
    assert!(why.contains("nobody"), "{why}");
    let mut session = Session::open(&libraries("real_time")).unwrap();
    let why = session.command(&json!("dance")).unwrap_err();
    assert_eq!(why, "no such command: dance");
    let why = session.command(&json!("resume")).unwrap_err();
    assert!(!why.is_empty());
}

/// The S50's MCU alone, running `image`.
fn alone_with(temp: &Scratch, pace: &str, image: Vec<u8>) -> Value {
    let mut config = alone(temp);
    fs::write(temp.0.join("mcu.bin"), image).unwrap();
    config["pace"] = json!(pace);
    config
}

#[test]
fn a_bench_whose_mcu_halts_stays_open_and_says_why() {
    let temp = Scratch::new();
    let mut session = Session::open(&alone_with(&temp, "maximum", images::halting())).unwrap();
    session.command(&json!("start")).unwrap();
    let reply = session.command(&json!({"step": 1_000_000})).unwrap();
    assert_eq!(reply["state"], "paused", "{reply}");
    let halted = mcu_when(&session, |row| row.flags & MCU_HALTED != 0);
    assert_ne!(halted.why[0], 0);
    // It answers what is asked of it, and does not run on.
    for command in [
        json!({"step": 1_000_000}),
        json!({"input": {"drive": [0.1, 0.0]}}),
        json!("resume"),
        json!("info"),
    ] {
        session
            .command(&command)
            .unwrap_or_else(|why| panic!("{command}: {why}"));
    }
    while session.command(&json!("info")).unwrap()["state"] != "paused" {
        thread::sleep(Duration::from_millis(5));
    }
    let after = mcu_when(&session, |_| true);
    assert_eq!((after.tick, after.why), (halted.tick, halted.why));
    assert_eq!(session.command(&json!("stop")).unwrap()["state"], "stopped");
}

/// A run says which commands it takes and which channel its MCU console is;
/// a command it does not take is refused.
#[test]
fn a_run_tells_its_commands_and_its_mcu_console() {
    let temp = Scratch::new();
    let mcu = Session::open(&alone(&temp))
        .unwrap()
        .command(&json!("info"))
        .unwrap();
    assert_eq!(
        (&mcu["commands"], &mcu["mcu_console"]),
        (&json!([]), &json!("mcu.usart1.tx"))
    );
    let mut session = Session::open(&libraries("real_time")).unwrap();
    let info = session.command(&json!("info")).unwrap();
    assert_eq!(
        (&info["commands"], &info["mcu_console"]),
        (&json!([]), &json!(null))
    );
    let command = |values| json!({"input": {"command": {"id": "clean", "values": values}}});
    let why = session.command(&command(json!({"room": 2}))).unwrap_err();
    assert_eq!(why, "the command clean takes no values");
    let why = session.command(&command(json!({}))).unwrap_err();
    assert!(why.contains("Command is not an input"), "{why}");
}

#[test]
fn driving_ends_a_wait_for_a_reply() {
    let temp = Scratch::new();
    let mut session =
        Session::open(&alone_with(&temp, "real_time", images::answering_late())).unwrap();
    session.command(&json!("start")).unwrap();
    session.command(&json!({"run_until": "mcu_reply"})).unwrap();
    session
        .command(&json!({"input": {"drive": [0.0, 0.0]}}))
        .unwrap();
    // Past the reply, the run goes on.
    mcu_when(&session, |row| row.replies > 0);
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
    assert!(
        ended["error"]
            .as_str()
            .is_some_and(|why| why.contains("telemetry")),
        "{ended}"
    );
    assert_eq!(session.command(&json!("info")).unwrap(), ended);
}

#[test]
fn a_board_traced_before_its_start_lists_what_linux_did() {
    let library = |name| json!({"register_library": built(&build_dir(), name)});
    let mut session = Session::open(
        &json!({"robot": "roborock_s50", "scene": scene(), "pace": "maximum",
        "end_ns": 2_000_000_000u64,
        "slots": {"ap": library("s50_ap_registers"), "mcu": library("s50_mcu_registers")}}),
    )
    .unwrap();
    session.command(&json!({"trace": true})).unwrap();
    session.command(&json!("start")).unwrap();
    session.command(&json!("resume")).unwrap();
    until(&session, |session| {
        let pins: Vec<PinRow> = session.history(6, PinRow::default());
        let names: Vec<NameRow> = session.history(8, NameRow::default());
        let linux = |id| {
            names.iter().any(|row| {
                row.list == CHANNEL_NAMES && row.id == id && row.name.starts_with(b"ap.")
            })
        };
        pins.iter().any(|row| linux(row.channel)).then_some(())
    });
}

#[test]
fn an_mcu_alone_is_read_as_rows() {
    use sweepersim_engine::host::RayRow;
    use sweepersim_engine::host::{LiveRow, TruthRow};
    let temp = Scratch::new();
    let mut session = Session::open(&alone(&temp)).unwrap();
    session.command(&json!("start")).unwrap();
    session.command(&json!({"step": 500_000_000})).unwrap();
    fn latest<T: Copy>(session: &Session, kind: u32, rows: &mut [T]) -> usize {
        session
            .take(kind, 0, rows)
            .unwrap_or_else(|| panic!("kind {kind} is refused"))
            .0
    }
    let mut mcu = [McuRow::default()];
    assert_eq!(latest(&session, 18, &mut mcu), 1);
    assert_eq!(
        (mcu[0].tick, mcu[0].flags & MCU_HALTED, mcu[0].why[0]),
        (36_000_000, 0, 0)
    );
    let mut registers = vec![ValueRow::default(); 256];
    let count = latest(&session, 19, &mut registers);
    for name in [&b"pc\0"[..], b"vtor\0", b"usart1.sr\0", b"spi2.cr1\0"] {
        assert!(
            registers[..count]
                .iter()
                .any(|row| row.name.starts_with(name)),
            "{name:?}"
        );
    }
    let mut truth = [TruthRow::default()];
    let mut live = [LiveRow::default()];
    assert_eq!(
        (
            latest(&session, 9, &mut truth),
            latest(&session, 10, &mut live)
        ),
        (1, 1)
    );
    assert!(live[0].ns <= 500_000_000 && truth[0].ns <= 500_000_000 && truth[0].ns > 400_000_000);
    assert!(latest(&session, 13, &mut vec![RayRow::default(); 4096]) > 0);
    // The talker's bytes, on a channel that has a name.
    let pins: Vec<PinRow> = session.history(6, PinRow::default());
    let names: Vec<NameRow> = session.history(8, NameRow::default());
    let console = names
        .iter()
        .find(|row| row.name.starts_with(b"mcu.usart1.tx\0"))
        .expect("the console has a name");
    assert!(pins
        .iter()
        .all(|row| row.tick_hz == 72_000_000 && mcu[0].tick_hz == row.tick_hz));
    let sent: Vec<u8> = pins
        .iter()
        .filter(|row| row.channel == console.id)
        .map(|row| row.value as u8)
        .collect();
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
    config["scene"] =
        json!(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/default/house.json"));
    let mut session = Session::open(&config).unwrap();
    session.command(&json!("start")).unwrap();
    session
        .command(&json!({"input": {"place": [0.0, 0.0, 0.0]}}))
        .unwrap_err();
    assert!(why(&session).contains("no floor"), "{}", why(&session));
    // A step says nothing of it and leaves it.
    session.command(&json!({"step": 100_000_000})).unwrap();
    assert!(why(&session).contains("no floor"), "{}", why(&session));
    session
        .command(&json!({"input": {"drive": [0.0, 0.0]}}))
        .unwrap();
    assert_eq!(why(&session), "");
    session.command(&json!("stop")).unwrap();
}

/// An MCU alone tells where it stands and what moves, and shows a turn of its
/// scanner while the turntable stands; after a placing its trail is anew.
#[test]
fn an_mcu_alone_tells_what_moves_and_previews_its_scan() {
    use sweepersim_engine::host::{RayRow, MCU_MOVES};
    let temp = Scratch::new();
    let config = alone_with(
        &temp,
        "maximum",
        vec![0, 0x50, 0, 0x20, 9, 0, 0, 8, 0xfe, 0xe7],
    );
    let mut session = Session::open(&config).unwrap();
    session.command(&json!("start")).unwrap();
    let mut rays = vec![RayRow::default(); 4096];
    let count = session.take(13, 0, &mut rays).unwrap().0;
    assert!(
        count > 0 && rays[..count].iter().all(|ray| ray.preview == 1),
        "{count}"
    );
    let row = mcu(&session);
    assert!(
        row.flags & MCU_MOVES != 0 && row.scanner_rpm > 0.0 && row.reported == [-1; 4],
        "{row:?}"
    );
    let start = row.pose;
    session.command(&json!({"step": 100_000_000})).unwrap();
    assert!(session.take(3, 0, &mut vec![[0.0f64; 2]; 16384]).unwrap().0 >= 1);
    session
        .command(&json!({"input": {"place": [start[0], start[1], 1.0]}}))
        .unwrap();
    assert_eq!(
        session.take(3, 0, &mut vec![[0.0f64; 2]; 16384]).unwrap().0,
        0
    );
    assert!((mcu(&session).pose[2] - 1.0).abs() < 1e-9);
    let count = session.take(13, 0, &mut rays).unwrap().0;
    assert!(
        count > 0 && rays[..count].iter().all(|ray| ray.preview == 1),
        "{count}"
    );
}

/// What the engine does not know, cannot use or cannot hold is refused by its
/// name: nothing is left out of a run in silence.
#[test]
fn a_session_and_its_commands_refuse_what_they_would_not_read() {
    let refused = |key: &str, value: Value| {
        let mut config = libraries("maximum");
        config[key] = value;
        Session::open(&config).map(|_| ()).expect_err(key)
    };
    for (key, value, named) in [
        ("paice", json!(1), "paice"),
        ("end_ns", json!("2"), "end_ns"),
        ("end_ns", json!(0), "end_ns"),
        ("end_ns", json!(-1), "end_ns"),
        ("signal_interval_ms", json!(u64::MAX), "signal_interval_ms"),
        ("signal_interval_ms", json!(1.5), "signal_interval_ms"),
        ("pace", json!(1e300), "pace"),
        ("map_saving", json!("yes"), "map_saving"),
        ("record_power", json!(1), "record_power"),
        ("record_descriptor", json!("3"), "record_descriptor"),
        ("host", json!({"shim": "x"}), "host.shim"),
        ("host", json!({"shim_dir": 1}), "host.shim_dir"),
        (
            "slots",
            json!({"all": {"firmware_library": "x", "extra": 1}}),
            "slots.all.extra",
        ),
        (
            "slots",
            json!({"all": {"firmware_library": "x", "image": "y"}}),
            "slots.all",
        ),
        ("slots", json!({"all": {"kernel": "y"}}), "slots.all"),
    ] {
        let why = refused(key, value.clone());
        assert!(why.contains(named), "{key}={value}: {why}");
    }
    let mut session = Session::open(&libraries("maximum")).unwrap();
    session.command(&json!("start")).unwrap();
    for (command, named) in [
        (json!({"stop": 1}), "stop"),
        (json!({"halt": 1}), "halt"),
        (json!({"trace": 1}), "trace"),
        (json!({"step": "1"}), "step"),
        (json!({"robot_map": "1"}), "robot_map"),
        (json!({"robot_map": -1}), "robot_map"),
        (
            json!({"input": {"button": {"id": "start", "hold_ms": u64::MAX}}}),
            "input.button.hold_ms",
        ),
        (
            json!({"input": {"button": {"id": "start", "hold": 3}}}),
            "input.button.hold",
        ),
        (
            json!({"input": {"command": {"id": "clean", "value": 3}}}),
            "input.command.value",
        ),
        (json!({"input": {"drive": [1]}}), "input.drive"),
        (json!({"input": {"place": [1, 2, "3"]}}), "input.place"),
        (json!({"input": {"drive": [0, 0], "trace": true}}), "input"),
        (
            json!({"input": {"part": {"id": "bin", "fitted": 1}}}),
            "input.part.fitted",
        ),
        (json!({"input": {"wave": 1}}), "input.wave"),
    ] {
        let why = session.command(&command).expect_err(named);
        assert!(why.contains(named), "{command}: {why}");
    }
    assert_eq!(session.command(&json!("info")).unwrap()["state"], "paused");
}
