// SPDX-License-Identifier: Apache-2.0
//! Firmware libraries with the board I/O extension drive the robot's parts,
//! with no emulated chip between them. Alone in its test binary: the count of
//! chips is the process's.
#![cfg(any(target_os = "macos", target_os = "linux", windows))]

#[path = "common/files.rs"]
#[allow(dead_code)] // the scratch directory is for other tests
mod files;

use std::{num::{NonZeroU64, NonZeroUsize}, path::Path, time::{Duration, Instant}};
use sweepersim_engine::host::{robot_model, EngineHost, HostSettings};
use sweepersim_engine::session::*;

#[test]
fn a_library_run_builds_no_chip() {
    let library = files::built_library("dock_firmware_example");
    let slots = ["ap", "mcu"]
        .map(|slot| (SlotId(slot.into()), SlotImage::NativeLibrary { path: library.clone(), abi_version: 1 }));
    let end = VirtualTime(500_000_000);
    let config = SessionConfig {
        robot: robot_model(None).unwrap(),
        scene: SceneConfig {
            asset: Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/native-firmware/scenes/room.json"),
            start: StartPose::Dock,
        },
        slots: slots.into_iter().collect(),
        seed: 0,
        pace: Pace::Maximum,
        coupling: Coupling::Parallel,
        recording: RecordingConfig { max_trace_bytes: NonZeroU64::new(1 << 30).unwrap(), signal_interval: None },
        end: Some(end),
    };
    let before = s50_stm32::mcus_built();
    let host = EngineHost::new(HostSettings::default());
    let session = host.create(SessionRole::Independent, CreateSession::Config(config)).unwrap();
    let key = session.info().unwrap().key;
    session.start(key).unwrap();
    let ticket = session.run_until(key, RunUntil { deadline: Some(end), ..RunUntil::default() }).unwrap();
    let begun = Instant::now();
    loop {
        if let RunProgress::Complete(report) = session.poll_run(ticket).unwrap() {
            assert_eq!(report.reason, StopReason::End);
            break;
        }
        assert!(begun.elapsed() < Duration::from_secs(60), "run did not finish");
        std::thread::sleep(Duration::from_millis(2));
    }
    // The library uses the extension: its board is published.
    let query = EventQuery {
        since: None, from: None, before: None, around: None, filter: EventFilter::default(),
        limit: NonZeroUsize::new(10_000).unwrap(), max_bytes: NonZeroUsize::new(1 << 30).unwrap(),
    };
    let events = session.events(key, query).unwrap().items;
    assert!(events.iter().any(|e| format!("{:?}", e.event).contains("charge.enabled")));
    assert_eq!(s50_stm32::mcus_built(), before);
}
