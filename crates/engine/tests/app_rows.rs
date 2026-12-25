// SPDX-License-Identifier: Apache-2.0
//! What the rows of an app's run say, read through `AppSession`.
#[path = "common/files.rs"]
mod files;

use files::{built, build_dir, Scratch};
use std::path::{Path, PathBuf};
use sweepersim_engine::host::{AppSession, DerivedRow, HostSettings};
use sweepersim_engine::session::*;

fn library_run(library: PathBuf, trace_bytes: u64) -> AppSession {
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/room.json");
    let slots = [(SlotId("all".into()), SlotImage::FirmwareLibrary { path: library })].into();
    let mut config = AppSession::config("roborock_s50", scene, slots).unwrap();
    config.pace = Pace::Maximum;
    config.recording.max_trace_bytes = std::num::NonZeroU64::new(trace_bytes).unwrap();
    let session = AppSession::open(config, HostSettings::default(), None).unwrap();
    session.start().unwrap();
    session
}

fn step(session: &AppSession, ms: u64) {
    session.step(VirtualDuration(ms * 1_000_000)).unwrap();
}

fn derived(session: &AppSession) -> DerivedRow {
    let mut row = [DerivedRow::default()];
    assert_eq!(session.derived(0, &mut row).unwrap().count, 1);
    row[0]
}

fn press_start(session: &AppSession) {
    session.input(Input::Button { id: "start".into(), hold: VirtualDuration(250_000_000) }).unwrap();
}

/// Forty seconds of driving: the oldest physics steps and events are gone long
/// before the end, and somebody who reads the sums only then has them all.
#[test]
fn a_reader_of_derived_values_that_comes_late_loses_nothing() {
    let library = built(&build_dir(), "minimal_universal");
    let late = library_run(library.clone(), 1 << 14);
    let all_along = library_run(library, 1 << 24);
    press_start(&late);
    press_start(&all_along);
    // A strong push drags the wheels: a slip early in the run.
    let push = || {
        Input::Fault(FaultSpec {
            kind: "push".into(),
            target: FaultTarget::ModelPart("robot".into()),
            parameters: vec![("force_x".into(), FaultValue::Number(40.0)), ("force_y".into(), FaultValue::Number(40.0))],
            duration: Some(VirtualDuration(1_000_000_000)),
        })
    };
    late.input(push()).unwrap();
    all_along.input(push()).unwrap();
    let (mut cursor, mut slipping) = (0, 0u64);
    let mut steps = vec![Default::default(); 8192];
    for _ in 0..8 {
        step(&late, 5_000);
        step(&all_along, 5_000);
        let taken = all_along.physics(cursor, &mut steps).unwrap();
        assert_eq!(taken.next, cursor + taken.count as u64, "a step was lost");
        cursor = taken.next;
        slipping += steps[..taken.count].iter().filter(|row| row.flags & 0b1100 != 0).count() as u64;
        derived(&all_along);
    }
    let (late, all_along) = (derived(&late), derived(&all_along));
    assert!(slipping > 0 && all_along.distance_m > 3.0, "{slipping} {all_along:?}");
    assert!((late.slip_s - slipping as f64 / 400.0).abs() < 1e-9, "{} of {slipping} steps", late.slip_s);
    assert!((late.distance_m - all_along.distance_m).abs() < 1e-9, "{late:?} {all_along:?}");
    assert!((late.covered_m2 - all_along.covered_m2).abs() < 1e-9 && late.covered_m2 > 0.5, "{late:?} {all_along:?}");
}

#[test]
fn placing_the_robot_is_no_travel() {
    let session = library_run(built(&build_dir(), "minimal_universal"), 1 << 24);
    step(&session, 1_000);
    session.input(Input::place(2.0, 1.5, 0.0)).unwrap();
    step(&session, 1_000);
    let row = derived(&session);
    assert!(row.distance_m < 0.01 && row.top_speed_m_s < 0.05, "{row:?}");
}

/// A firmware that turns the scanner for a second and then lets it stand.
#[test]
fn a_scanner_that_stands_has_no_scan() {
    let temp = Scratch::new();
    let source = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/firmware/scan_stops.c");
    let library = temp.0.join(format!("scan_stops{}", std::env::consts::DLL_SUFFIX));
    files::compile_c_library(&source, &library);
    let session = library_run(library, 1 << 24);
    let mut rays = vec![Default::default(); 4096];
    step(&session, 900);
    let turning = session.scan(0, &mut rays).unwrap();
    assert!(turning.count > 100, "{}", turning.count);
    step(&session, 6_000);
    let standing = session.scan(turning.next, &mut rays).unwrap();
    assert_eq!(standing.count, 0);
    assert_ne!(standing.next, turning.next, "the reader is not told");
    assert_eq!(session.scan(standing.next, &mut rays), Some(standing));
}
