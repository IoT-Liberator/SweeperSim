// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::{
    host::{AppSession, HostSettings, Recording},
    library_runner::loaded::Loaded,
    robot_classes::roborock_s50::mcu::thread::McuThread,
    session::{Pace, SlotId, SlotImage},
};
use std::{fs, path::PathBuf, sync::Mutex};

/// A file that the loader refuses: the order of a load shows all the same.
fn not_a_library(name: &str) -> PathBuf {
    let file = std::env::temp_dir().join(format!("sweepersim-{name}-{}", std::process::id()));
    fs::write(&file, b"not a library").unwrap();
    file
}

/// What `work` and the threads it starts do, up to the first load.
fn until_the_load(work: impl FnOnce()) -> Vec<String> {
    let log = order::Log::new(Mutex::default());
    order::follow(Some(log.clone()));
    work();
    order::follow(None);
    let mut lines = log.lock().unwrap().clone();
    let load = lines
        .iter()
        .position(|line| line == "load")
        .expect("nothing was loaded");
    lines.truncate(load);
    lines
}

fn this_thread() -> String {
    format!("ready {}", thread::current().name().unwrap())
}

/// Each of `names` is ready before the load, and whoever started it went on
/// only after that.
fn assert_ready(lines: &[String], names: &[&str]) {
    let at = |line: String| lines.iter().position(|other| *other == line);
    for name in names {
        let ready = at(format!("ready {name}"));
        let started = at(format!("started {name}")).unwrap_or(usize::MAX);
        assert!(
            ready.is_some_and(|ready| ready < started),
            "{name} may be late: {lines:?}"
        );
    }
}

#[test]
fn a_load_of_a_session_begins_when_the_threads_beside_it_are_ready() {
    let library = not_a_library("session");
    let telemetry = library.with_extension("tlm");
    let lines = until_the_load(|| {
        let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
        let slot = SlotImage::FirmwareLibrary {
            path: library.clone(),
        };
        let mut config =
            AppSession::config("roborock_s50", scene, [(SlotId("all".into()), slot)].into())
                .unwrap();
        config.pace = Pace::Maximum;
        let record = Recording {
            file: fs::File::create(&telemetry).unwrap(),
            power: false,
        };
        let session = AppSession::open(config, HostSettings::default(), Some(record)).unwrap();
        session.record_events(Box::new(Vec::new())).unwrap();
        session.start().unwrap_err();
    });
    fs::remove_file(library).unwrap();
    fs::remove_file(telemetry).unwrap();
    assert!(
        lines.contains(&this_thread()),
        "the caller of start may be late: {lines:?}"
    );
    assert_ready(
        &lines,
        &[
            "sweepersim-telemetry",
            "sweepersim-events",
            "sweepersim-robot",
        ],
    );
}

#[test]
fn a_thread_that_loads_is_ready_before_its_loader_begins() {
    let library = not_a_library("caller");
    let lines = until_the_load(|| assert!(Loaded::open(&library).is_err()));
    fs::remove_file(library).unwrap();
    assert!(lines.contains(&this_thread()), "{lines:?}");
}

#[test]
fn the_emulated_mcus_library_loads_when_its_thread_is_ready() {
    let library = not_a_library("mcu");
    let wall = "#".repeat(80);
    let grid = wall.clone() + &format!("#{}#", ".".repeat(78)).repeat(58) + &wall;
    let scene = format!("lidar 80 60 0.05 2 1.5 0 {grid}");
    let lines = until_the_load(|| {
        let robot = crate::description::s50().clone();
        assert!(McuThread::open(
            &library,
            Some(&library),
            robot,
            &scene,
            None,
            Default::default()
        )
        .is_err());
    });
    fs::remove_file(library).unwrap();
    assert_ready(&lines, &["sweepersim-stm32"]);
}
