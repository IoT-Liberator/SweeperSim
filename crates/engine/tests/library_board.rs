// SPDX-License-Identifier: Apache-2.0
//! A firmware library drives the robot's parts, with no emulated chip between
//! them. Alone in its test binary: the count of chips is the process's.

#[path = "common/files.rs"]
mod files;

use std::{
    num::{NonZeroU64, NonZeroUsize},
    path::Path,
    time::{Duration, Instant},
};
use sweepersim_engine::host::{robot_model, EngineHost, HostSettings};
use sweepersim_engine::session::*;

#[test]
fn a_library_run_builds_no_chip() {
    let programs = Path::new(env!("CARGO_BIN_EXE_sweepersim"))
        .parent()
        .unwrap();
    let library = files::built(programs, "minimal_universal");
    let slots = [(
        SlotId("all".into()),
        SlotImage::FirmwareLibrary { path: library },
    )];
    let end = VirtualTime(500_000_000);
    let config = SessionConfig {
        robot: robot_model(None).unwrap(),
        scene: SceneConfig {
            asset: Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json"),
            start: StartPose::Dock,
        },
        slots: slots.into_iter().collect(),
        seed: 0,
        pace: Pace::Maximum,
        coupling: Coupling::Parallel,
        recording: RecordingConfig {
            max_trace_bytes: NonZeroU64::new(1 << 30).unwrap(),
            signal_interval: None,
        },
        battery_soc: None,
        board: Default::default(),
        libraries: Default::default(),
        end: Some(end),
    };
    let before = cortexsim_core::mcus_built();
    let host = EngineHost::new(HostSettings::default());
    let session = host.create(SessionRole::Independent, config).unwrap();
    let key = session.info().unwrap().key;
    session.start(key).unwrap();
    let ticket = session
        .run_until(
            key,
            RunUntil {
                deadline: Some(end),
                ..RunUntil::default()
            },
        )
        .unwrap();
    let begun = Instant::now();
    loop {
        if let RunProgress::Complete(report) = session.poll_run(ticket).unwrap() {
            assert_eq!(report.reason, StopReason::End);
            break;
        }
        assert!(
            begun.elapsed() < Duration::from_secs(60),
            "run did not finish"
        );
        std::thread::sleep(Duration::from_millis(2));
    }
    // The board of a library run is published.
    let query = EventQuery {
        since: None,
        from: None,
        before: None,
        filter: EventFilter::default(),
        limit: NonZeroUsize::new(10_000).unwrap(),
        max_bytes: NonZeroUsize::new(1 << 30).unwrap(),
    };
    let events = session.events(key, query).unwrap().items;
    assert!(events
        .iter()
        .any(|e| format!("{:?}", e.event).contains("battery.voltage")));
    assert_eq!(cortexsim_core::mcus_built(), before);
}
