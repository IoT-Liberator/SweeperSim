// SPDX-License-Identifier: Apache-2.0
//! What an app does with a robot, through the C functions of
//! `src/abi/session.h`.
extern crate sweepersim_engine;
#[path = "common/c_session.rs"]
mod c_session;
#[path = "common/files.rs"]
mod files;

use c_session::{catalog, Session};
use files::Scratch;
use serde_json::{json, Map, Value};
use std::{fs, path::Path};

/// Files that exist: opening validates them and reads none.
fn file(temp: &Scratch, name: &str) -> String {
    let path = temp.0.join(name);
    fs::write(&path, b"x").unwrap();
    path.to_string_lossy().into_owned()
}

/// The ways the app fills a slot of `kind`: an image of a processor that boots
/// Linux comes in each of its forms, another as the maker's or the user's own.
fn fillings(temp: &Scratch, processor: Option<&Value>, kind: &str) -> Vec<Value> {
    if kind != "image" {
        return vec![json!({kind: file(temp, kind)})];
    }
    let forms: Vec<&str> = processor
        .filter(|p| p["linux"] == json!(true))
        .map(|p| p["images"].as_array().unwrap().iter().map(|form| form["files"][0].as_str().unwrap()).collect())
        .unwrap_or_default();
    if forms.is_empty() {
        return vec![json!({"vendor_image": file(temp, "image")}), json!({"image": file(temp, "image")})];
    }
    forms
        .iter()
        .map(|&form| match form {
            "boot_directory" => {
                fs::create_dir_all(temp.0.join("boot")).unwrap();
                json!({"boot_directory": temp.0.join("boot")})
            }
            form => json!({form: file(temp, form)}),
        })
        .collect()
}

/// Every configuration the app writes for `choice` of `robot`, but for the
/// descriptor it records into.
fn configurations(temp: &Scratch, robot: &Value, choice: &Value) -> Vec<Value> {
    let processors = robot["processors"].as_array().unwrap();
    let chosen = choice.as_object().unwrap();
    let mut sets = vec![Map::new()];
    for (slot, kind) in chosen {
        let processor = processors.iter().find(|p| p["slot"] == *slot);
        let ways = fillings(temp, processor, kind.as_str().unwrap());
        sets = sets
            .iter()
            .flat_map(|set| {
                ways.iter().map(move |way| {
                    let mut set = set.clone();
                    set.insert(slot.clone(), way.clone());
                    set
                })
            })
            .collect();
    }
    let firmware = chosen.values().all(|kind| kind == "firmware_library");
    // The navigating processor left out: the MCU alone.
    let bench = !chosen.contains_key("all")
        && processors.iter().any(|p| p["role"] != "motion" && !chosen.contains_key(p["slot"].as_str().unwrap()));
    let host = match firmware || bench {
        true => json!({}),
        false => json!({"unicorn_library": file(temp, "unicorn"), "shim_dir": temp.0}),
    };
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
    sets.into_iter()
        .map(|slots| {
            let mut config = json!({"robot": robot["name"], "scene": scene, "slots": slots,
                "pace": 1, "map_saving": false, "host": host});
            if bench {
                config["signal_interval_ms"] = json!(20);
            }
            config
        })
        .collect()
}

#[test]
fn every_choice_opens_with_its_own_robot() {
    let robots = catalog();
    let names: Vec<&str> = robots.iter().map(|r| r["name"].as_str().unwrap()).collect();
    // Only the K10+ has a radio link, and takes the phone app's commands.
    for robot in &robots {
        let commands = match robot["name"].as_str() {
            Some("switchbot_k10_plus") => json!([{"id": "clean", "title": "command.clean"}, {"id": "dock", "title": "command.dock"}]),
            _ => json!([]),
        };
        assert_eq!(robot["commands"], commands, "{}", robot["name"]);
    }
    let temp = Scratch::new();
    // The only test of this program, so nothing else reads the variables. The
    // app names no worker: the engine finds the one it was installed with.
    std::env::set_var("SWEEPERSIM_UNICORN_WORKER", file(&temp, "worker"));
    let mut opened = 0;
    for (i, robot) in robots.iter().enumerate() {
        std::env::set_var("SWEEPERSIM_ROBOT", names[(i + 1) % names.len()]);
        for choice in robot["choices"].as_array().unwrap() {
            let temp = Scratch::new();
            for mut config in configurations(&temp, robot, choice) {
                // A run that is not on the bench is recorded.
                #[cfg(unix)]
                let recording = fs::File::create(temp.0.join("run.tlm")).unwrap();
                #[cfg(unix)]
                if config["signal_interval_ms"].is_null() {
                    config["record_descriptor"] = json!(std::os::fd::AsRawFd::as_raw_fd(&recording));
                }
                let mut session = Session::open(&config).unwrap_or_else(|why| panic!("{config}: {why}"));
                let info = session.command(&json!("info")).unwrap();
                assert_eq!(info["robot"], names[i], "{config}");
                assert_eq!(info["state"], "created", "{config}");
                session.command(&json!({"pace": 1.0})).unwrap_or_else(|why| panic!("{config}: {why}"));
                opened += 1;
            }
        }
    }
    assert!(opened > robots.len(), "{opened} sets opened");
}

/// Nobody reads anything, and every command returns.
#[test]
fn a_run_nobody_reads_is_commanded_all_the_same() {
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
    let library = files::built(&files::build_dir(), "minimal_universal");
    let config = json!({"robot": "roborock_s50", "scene": scene, "pace": "maximum",
        "slots": {"all": {"firmware_library": library}}});
    let (done, ended) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let mut session = Session::open(&config).unwrap();
        session.command(&json!("start")).unwrap();
        session.command(&json!("resume")).unwrap();
        while session.command(&json!("info")).unwrap()["ns"].as_u64().unwrap() < 5_000_000_000 {
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        for command in [json!("pause"), json!({"step": 1_000_000}), json!("resume"), json!("stop")] {
            session.command(&command).unwrap();
        }
        done.send(()).unwrap();
    });
    ended.recv_timeout(std::time::Duration::from_secs(120)).expect("a command waits for a reader");
}

/// One thread that waits and reads gets every pose and is told of the end.
#[test]
fn a_reader_that_waits_needs_no_polling() {
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
    let library = files::built(&files::build_dir(), "minimal_universal");
    let config = json!({"robot": "roborock_s50", "scene": scene, "pace": "maximum", "end_ns": 2_000_000_000u64,
        "slots": {"all": {"firmware_library": library}}});
    let (done, ended) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let mut session = Session::open(&config).unwrap();
        session.command(&json!("start")).unwrap();
        session.command(&json!("resume")).unwrap();
        let mut rows = [Pose::default(); 8];
        let (mut news, mut cursor, mut last) = (0, 0, 0);
        while let Some(now) = session.wait(news) {
            news = now;
            loop {
                let (count, next) = session.take(2, cursor, &mut rows).unwrap();
                cursor = next;
                if count == 0 {
                    break;
                }
                last = rows[count - 1].ns;
            }
        }
        done.send((cursor, last)).unwrap();
    });
    let (rows, last) = ended.recv_timeout(std::time::Duration::from_secs(120)).expect("the run did not end");
    assert_eq!((rows, last), (10, 2_000_000_000));
}

/// The rows of kind 2 (`session.h`): virtual time in nanoseconds, x, y, yaw.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Pose {
    ns: u64,
    x: f64,
    y: f64,
    yaw: f64,
}

#[test]
fn a_pose_keeps_its_precision() {
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
    let library = files::built(&files::build_dir(), "minimal_universal");
    let config = json!({"robot": "roborock_s50", "scene": scene, "pace": "maximum",
        "slots": {"all": {"firmware_library": library}}});
    let mut session = Session::open(&config).unwrap();
    session.command(&json!("start")).unwrap();
    let placed = [1.234567891, 1.000003219, 0.500004567];
    session.command(&json!({"input": {"place": placed}})).unwrap();
    session.command(&json!({"step": 1_000_000_000u64})).unwrap();
    let mut rows = [Pose::default(); 64];
    let count = session.read_rows(2, 0, &mut rows).expect("poses are read as rows");
    let last = rows[..count].last().expect("a second of a run has poses");
    assert!((last.x - placed[0]).abs() < 1e-3 && last.ns > 0, "{} {}", last.x, last.ns);
    let rounded = |v: f64| (v * 1e4).round() / 1e4;
    assert!((last.x - rounded(last.x)).abs() > 1e-7, "x {} has four decimals", last.x);
}

/// Keys, traced transfers, signals and the names of their ids, as `session.h`
/// lays them out.
#[test]
fn a_traced_run_is_read_as_histories() {
    use sweepersim_engine::host::{MarkRow, NameRow, PinRow, SignalRow, CHANNEL_NAMES, SIGNAL_NAMES};
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
    let library = files::built(&files::build_dir(), "minimal_universal");
    let config = json!({"robot": "roborock_s50", "scene": scene, "pace": "maximum", "end_ns": 2_000_000_000u64,
        "slots": {"all": {"firmware_library": library}}});
    let mut session = Session::open(&config).unwrap();
    session.command(&json!("start")).unwrap();
    session.command(&json!({"trace": true})).unwrap();
    session.command(&json!({"input": {"button": {"id": "start"}}})).unwrap();
    session.command(&json!("resume")).unwrap();
    let mut news = 0;
    while let Some(now) = session.wait(news) {
        news = now;
    }
    let marks: Vec<MarkRow> = session.history(5, MarkRow::default());
    let signals: Vec<SignalRow> = session.history(4, SignalRow::default());
    let pins: Vec<PinRow> = session.history(6, PinRow::default());
    let names: Vec<NameRow> = session.history(8, NameRow::default());
    let name = |list: u32, id: u32| {
        let row = names.iter().find(|row| row.list == list && row.id == id).expect("every id has a name");
        std::ffi::CStr::from_bytes_until_nul(&row.name).unwrap().to_str().unwrap()
    };
    let kinds: Vec<u32> = marks.iter().map(|mark| mark.kind).collect();
    // Paused once loaded, stopped at the configured end.
    assert_eq!((kinds.first(), kinds.last()), (Some(&2), Some(&3)), "{kinds:?}");
    assert!([1, 5, 6, 8].iter().all(|kind| kinds.contains(kind)), "{kinds:?}");
    let keys: Vec<(&str, f64)> = marks.iter().filter(|m| m.kind == 6).map(|m| (name(CHANNEL_NAMES, m.id), m.value)).collect();
    assert_eq!(keys, [("panel.key.start", 1.0), ("panel.key.start", 0.0)]);
    assert!(signals.iter().any(|s| name(SIGNAL_NAMES, s.signal) == "wheel.left.duty"));
    let keys: Vec<u32> = pins.iter().filter(|p| name(CHANNEL_NAMES, p.channel) == "panel.keys").map(|p| p.value).collect();
    assert_eq!(keys, [1, 0]);
}

/// What `session` holds of a latest state of `kind`, which has something.
fn latest<T: Copy>(session: &Session, kind: u32, empty: T, capacity: usize) -> Vec<T> {
    let mut rows = vec![empty; capacity];
    let (count, revision) = session.take(kind, 0, &mut rows).unwrap_or_else(|| panic!("kind {kind} is refused"));
    assert!(count > 0 && revision > 0, "kind {kind} has nothing");
    // The same revision again: nothing is written.
    assert_eq!(session.take(kind, revision, &mut rows), Some((0, revision)), "kind {kind}");
    rows.truncate(count);
    rows
}

#[test]
fn a_library_run_is_read_as_latest_states() {
    use sweepersim_engine::host::{CloudRow, DerivedRow, ProgressRow, RayRow, ValueRow};
    use sweepersim_engine::host::{LiveRow, PhysicsRow, TruthRow};
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
    let library = files::built(&files::build_dir(), "minimal_universal");
    let config = json!({"robot": "roborock_s50", "scene": scene, "pace": "maximum", "end_ns": 3_000_000_000u64,
        "slots": {"all": {"firmware_library": library}}});
    let mut session = Session::open(&config).unwrap();
    session.command(&json!("start")).unwrap();
    session.command(&json!("resume")).unwrap();
    let mut news = 0;
    while let Some(now) = session.wait(news) {
        news = now;
    }
    let truth = latest(&session, 9, TruthRow::default(), 1)[0];
    let live = latest(&session, 10, LiveRow::default(), 1)[0];
    let steps: Vec<PhysicsRow> = session.history(11, PhysicsRow::default());
    let scan = latest(&session, 13, RayRow::default(), 4096);
    let progress = latest(&session, 16, ProgressRow::default(), 1)[0];
    let counters = latest(&session, 17, ValueRow::default(), 256);
    let derived = latest(&session, 21, DerivedRow::default(), 1)[0];
    // The cloud is a history that stays after the run has ended.
    let cloud: Vec<CloudRow> = session.history(22, CloudRow::default());
    assert!(cloud.len() > 100 && cloud.iter().all(|point| point.kind == 0 && (point.z - truth.scanner_z as f32).abs() < 0.01), "{}", cloud.len());
    assert!(truth.sequence > 0 && live.sequence > 0);
    // One time base: nanoseconds of virtual time, in every row.
    let last = steps.last().unwrap();
    assert_eq!((truth.ns, last.ns), (truth.sequence * 2_500_000 - 2_500_000, last.sequence * 2_500_000 - 2_500_000));
    assert!(live.ns <= 3_000_000_000 && live.ns > 2_900_000_000, "{}", live.ns);
    assert_eq!(steps.len() as u64, steps.last().unwrap().sequence, "no step is missing");
    assert!(scan.windows(2).all(|pair| pair[0].bin < pair[1].bin) && scan.len() > 100, "{}", scan.len());
    assert_eq!(progress.ns, 3_000_000_000);
    assert!(counters.iter().any(|row| row.name.starts_with(b"ticks\0") && row.value == 3000));
    assert!(derived.reachable_m2 > 1.0 && derived.covered_m2 > 0.0 && derived.ns == 3_000_000_000);
}

/// A paused run tells nothing: a reader that waits is woken by "info".
#[test]
fn info_wakes_a_reader_that_waits() {
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
    let library = files::built(&files::build_dir(), "minimal_universal");
    let config = json!({"robot": "roborock_s50", "scene": scene, "slots": {"all": {"firmware_library": library}}});
    let mut session = Session::open(&config).unwrap();
    session.command(&json!("start")).unwrap();
    let seen = session.wait(0).unwrap();
    session.command(&json!("info")).unwrap();
    assert!(session.wait(seen).unwrap() > seen);
}

/// `session.h` compiles on its own, and its layouts are the engine's.
#[test]
fn the_header_declares_the_layouts_of_the_engine() {
    let temp = Scratch::new();
    let compiler = if cfg!(windows) { "clang" } else { "cc" };
    let status = std::process::Command::new(compiler)
        .args(["-std=c11", "-Wall", "-Wextra", "-Werror", "-c"])
        .arg(Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/session_layouts.c"))
        .arg("-o")
        .arg(temp.0.join("layouts.o"))
        .status()
        .expect("a C compiler");
    assert!(status.success());
}
