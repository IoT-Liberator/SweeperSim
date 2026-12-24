// SPDX-License-Identifier: Apache-2.0
//! Firmware libraries with the board I/O extension drive the robot's parts,
//! with no emulated chip between them. Alone in its test binary: the count of
//! chips is the process's.

#[path = "common/files.rs"]
mod files;

use std::{num::{NonZeroU64, NonZeroUsize}, path::{Path, PathBuf}, process::Command, time::{Duration, Instant}};
use sweepersim_engine::host::{robot_model, EngineHost, HostSettings};
use sweepersim_engine::session::*;

/// The least a library with the extension is: it takes the board and asks for
/// nothing.
const LIBRARY: &str = r#"
use std::ffi::c_void;
#[no_mangle]
pub extern "C" fn s50_sil_v1_create(_abi: u32, role: u32) -> *mut c_void {
    role as usize as *mut c_void
}
#[no_mangle]
pub extern "C" fn s50_sil_v1_step(_: *mut c_void, _: *const u8, _: *const u8, _: *mut u8) -> i32 {
    0
}
#[no_mangle]
pub extern "C" fn s50_sil_io_v1_step(
    _: *mut c_void, _: *const u8, _: *const u8, _: *const u8, _: *const u8, _: *mut u8, _: *mut u8,
) -> i32 {
    0
}
#[no_mangle]
pub extern "C" fn s50_sil_v1_destroy(_: *mut c_void) {}
"#;

fn compile(dir: &Path) -> PathBuf {
    let source = dir.join("board.rs");
    std::fs::write(&source, LIBRARY).unwrap();
    let library = files::library(dir, "board");
    let status = Command::new(std::env::var_os("RUSTC").unwrap_or_else(|| "rustc".into()))
        .args(["--edition", "2021", "--crate-type", "cdylib", "-o"])
        .arg(&library)
        .arg(&source)
        .status()
        .unwrap();
    assert!(status.success());
    library
}

#[test]
fn a_library_run_builds_no_chip() {
    let scratch = files::Scratch::new();
    let library = compile(&scratch.0);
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
