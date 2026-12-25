// SPDX-License-Identifier: Apache-2.0
//! A firmware library that never returns from its constructor. It holds the
//! system's loader for as long as this program lives, so it is the only test
//! here.
#![cfg(unix)]
#[path = "common/answering.rs"]
mod answering_image;
#[path = "common/files.rs"]
mod files;

use answering_image::answering;
use files::{compile_c_library, built, build_dir, Scratch};
use std::{path::Path, sync::mpsc, thread, time::Duration};
use sweepersim_engine::host::{AppSession, HostSettings};
use sweepersim_engine::session::*;

fn session(slot: &str, image: SlotImage) -> AppSession {
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/room.json");
    let slots = [(SlotId(slot.into()), image)].into();
    let mut config = AppSession::config("roborock_s50", scene, slots).unwrap();
    config.pace = Pace::Maximum;
    AppSession::open(config, HostSettings::default(), None).unwrap()
}

/// What `work` gives, which must not be what hangs.
fn soon<T: Send + 'static>(what: &str, work: impl FnOnce() -> T + Send + 'static) -> T {
    let (done, wait) = mpsc::channel();
    thread::spawn(move || done.send(work()));
    wait.recv_timeout(Duration::from_secs(60)).unwrap_or_else(|_| panic!("{what} did not return"))
}

#[test]
fn a_library_that_hangs_while_it_loads_is_named_and_left_alone() {
    let temp = Scratch::new();
    let source = temp.0.join("hangs.c");
    std::fs::write(&source, "#include <unistd.h>\n__attribute__((constructor)) static void hang(void) { for (;;) pause(); }\n").unwrap();
    let hangs = temp.0.join(if cfg!(target_os = "macos") { "hangs.dylib" } else { "hangs.so" });
    compile_c_library(&source, &hangs);
    let good = built(&build_dir(), "minimal_universal");
    let image = temp.0.join("mcu.bin");
    std::fs::write(&image, answering()).unwrap();

    let hung = session("all", SlotImage::FirmwareLibrary { path: hangs.clone() });
    let (why, ended) = soon("start", move || {
        let why = hung.start().unwrap_err();
        (why, hung.stop().map(|state| state.state))
    });
    assert!(why.contains(&*hangs.to_string_lossy()) && why.contains("still loading"), "{why}");
    assert_eq!(ended, Ok(SessionState::Failed), "{why}");

    // A run that loads no library goes on as ever.
    let raw = SlotImage::Custom { artifacts: ImageArtifacts::Raw(image) };
    soon("a run of the MCU alone", move || {
        let next = session("mcu", raw);
        next.start().unwrap();
        next.step(VirtualDuration(100_000_000)).unwrap();
        assert_eq!(next.stop().unwrap().error, None);
    });
    // Another library waits behind the one that hangs, and says so too.
    let why = soon("a second library", move || {
        session("all", SlotImage::FirmwareLibrary { path: good }).start().err()
    });
    if cfg!(target_os = "macos") {
        assert!(why.as_deref().is_some_and(|why| why.contains("still loading")), "{why:?}");
    }
}
