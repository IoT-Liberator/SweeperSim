// SPDX-License-Identifier: Apache-2.0
//! Stop while a run is still starting: a library that does not return from its
//! start, and a worker that never answers. Stop comes from another thread than
//! the start, and ends both.
#[cfg(unix)]
#[path = "common/answering.rs"]
mod answering_image;
#[path = "common/files.rs"]
mod files;

use files::{compile_c_library, Scratch};
use std::{
    path::Path,
    sync::Arc,
    thread,
    time::{Duration, Instant},
};
use sweepersim_engine::host::*;
use sweepersim_engine::session::*;

fn config(slots: Vec<(&str, SlotImage)>) -> SessionConfig {
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
    let slots = slots
        .into_iter()
        .map(|(slot, image)| (SlotId(slot.into()), image))
        .collect();
    let mut config = AppSession::config("roborock_s50", scene, slots).unwrap();
    config.pace = Pace::Maximum;
    config
}

fn console(session: &AppSession) -> String {
    let mut rows = vec![ConsoleRow::default(); 4096];
    let taken = session.console(0, &mut rows).unwrap();
    let rows = rows[..taken.count].iter();
    let bytes: Vec<u8> = rows
        .flat_map(|row| row.bytes[..row.length as usize].to_vec())
        .collect();
    String::from_utf8_lossy(&bytes).into_owned()
}

/// Start `session` on its own thread and stop it from this one, at once or
/// after the engine has said that what it waits for does not answer. The start
/// says why it failed, and the stop does not wait for what hangs.
fn stops_a_start(session: AppSession, what: &str, wait_until_told: bool) {
    let session = Arc::new(session);
    let starting = session.clone();
    let start = thread::spawn(move || starting.start());
    let begun = Instant::now();
    while wait_until_told && !console(&session).contains("has not answered") {
        assert!(
            begun.elapsed() < Duration::from_secs(30),
            "not said: {}",
            console(&session)
        );
        thread::sleep(Duration::from_millis(20));
    }
    thread::sleep(Duration::from_millis(50));
    assert!(!start.is_finished());
    let asked = Instant::now();
    let ended = session.stop().unwrap();
    assert!(
        asked.elapsed() < Duration::from_secs(20),
        "{:?}",
        asked.elapsed()
    );
    assert_eq!(ended.state, SessionState::Failed);
    let why = ended.error.unwrap();
    assert!(why.contains(what) && why.contains("without it"), "{why}");
    let failed = start.join().unwrap().unwrap_err();
    assert!(failed.to_string().contains(what), "{failed}");
    // What an app still says to a stopped run is no fault of its.
    session.resume().unwrap();
    session.set_trace(true).unwrap();
    session.set_pace(Pace::RealTime).unwrap();
    assert_eq!(session.stop().unwrap().state, SessionState::Failed);
}

#[test]
fn stop_ends_the_start_of_a_library_that_does_not_return() {
    sweepersim_engine::set_wait_limit(Duration::from_millis(500));
    let temp = Scratch::new();
    let source = temp.0.join("hangs.c");
    let stalls = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/firmware/stalls.c");
    std::fs::write(
        &source,
        format!("#define STALL_START\n#include \"{}\"\n", stalls.display()),
    )
    .unwrap();
    let library = files::library(&temp.0, "hangs");
    compile_c_library(&source, &library);
    for wait_until_told in [true, false] {
        let slot = SlotImage::FirmwareLibrary {
            path: library.clone(),
        };
        let session =
            AppSession::open(config(vec![("all", slot)]), HostSettings::default(), None).unwrap();
        stops_a_start(session, "hangs", wait_until_told);
    }
}

#[cfg(unix)]
#[test]
fn stop_ends_the_start_of_a_worker_that_never_answers() {
    use std::os::unix::fs::PermissionsExt;
    sweepersim_engine::set_wait_limit(Duration::from_millis(500));
    let temp = Scratch::new();
    let worker = temp.0.join("sweepersim-unicorn-worker");
    std::fs::write(&worker, "#!/bin/sh\nexec sleep 600\n").unwrap();
    std::fs::set_permissions(&worker, std::fs::Permissions::from_mode(0o755)).unwrap();
    let firmware = temp.0.join("mcu.bin");
    std::fs::write(&firmware, answering_image::answering()).unwrap();
    // A boot directory with just what is read before the worker starts: an
    // initramfs of one empty `init`.
    let root = temp.0.join("root");
    std::fs::create_dir_all(root.join("app")).unwrap();
    let mut header = String::from("070701");
    for field in [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 5, 0] {
        header.push_str(&format!("{field:08x}"));
    }
    let cpio = [header.as_bytes(), b"init\0\0"].concat();
    let files: [(&str, &[u8]); 5] = [
        ("Image", &[0; 64]),
        ("params", &[0; 64]),
        ("fex.bin", b""),
        ("app/start", b"true"),
        ("flat.cpio", &cpio),
    ];
    for (name, bytes) in files {
        std::fs::write(root.join(name), bytes).unwrap();
    }
    let kernel = Some(root.join("Image"));
    let slots = vec![
        (
            "ap",
            SlotImage::Custom {
                artifacts: ImageArtifacts::BootDirectory { root, kernel },
            },
        ),
        (
            "mcu",
            SlotImage::Custom {
                artifacts: ImageArtifacts::Raw(firmware),
            },
        ),
    ];
    let host = HostSettings {
        unicorn_library: Some(temp.0.join("libunicorn")),
        shim_dir: Some(temp.0.clone()),
        unicorn_worker: Some(worker),
    };
    let session = AppSession::open(config(slots), host, None).unwrap();
    stops_a_start(session, "sweepersim-unicorn-worker", true);
}
