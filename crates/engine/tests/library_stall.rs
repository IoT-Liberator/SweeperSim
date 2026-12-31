// SPDX-License-Identifier: Apache-2.0
//! A library that stops answering in the middle of a run: the run says so, and
//! says when it goes on; Stop ends it without waiting for the library.
#[path = "common/files.rs"]
mod files;

use files::{compile_c_library, Scratch};
use std::{
    path::{Path, PathBuf},
    thread,
    time::{Duration, Instant},
};
use sweepersim_engine::host::*;
use sweepersim_engine::session::*;

/// The library of `tests/firmware/stalls.c`, for good or `once`.
fn stalls(temp: &Scratch, once: bool) -> PathBuf {
    let tests = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests");
    let mut source = tests.join("firmware/stalls.c");
    if once {
        let once = temp.0.join("once.c");
        std::fs::write(
            &once,
            format!("#define STALL_ONCE\n#include \"{}\"\n", source.display()),
        )
        .unwrap();
        source = once;
    }
    let out = files::library(&temp.0, "stalls");
    compile_c_library(&source, &out);
    out
}

fn run(library: PathBuf) -> AppSession {
    sweepersim_engine::set_wait_limit(Duration::from_millis(500));
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
    let slots = [(
        SlotId("all".into()),
        SlotImage::FirmwareLibrary { path: library },
    )]
    .into();
    let mut config = AppSession::config("roborock_s50", scene, slots).unwrap();
    config.pace = Pace::Maximum;
    let session = AppSession::open(config, HostSettings::default(), None).unwrap();
    session.start().unwrap();
    session.resume().unwrap();
    session
}

/// Everything the consoles of the run have said.
fn console(session: &AppSession) -> String {
    let mut rows = vec![ConsoleRow::default(); 4096];
    let taken = session.console(0, &mut rows).unwrap();
    let rows = rows[..taken.count].iter();
    let bytes: Vec<u8> = rows
        .flat_map(|row| row.bytes[..row.length as usize].to_vec())
        .collect();
    String::from_utf8_lossy(&bytes).into_owned()
}

fn until_said(session: &AppSession, words: &str) {
    let begun = Instant::now();
    while !console(session).contains(words) {
        assert!(
            begun.elapsed() < Duration::from_secs(30),
            "{words:?} was not said: {}",
            console(session)
        );
        thread::sleep(Duration::from_millis(20));
    }
}

#[test]
fn a_library_that_stops_answering_is_named_once_and_stop_ends_the_run_without_it() {
    let temp = Scratch::new();
    let session = run(stalls(&temp, false));
    until_said(&session, "has not answered");
    thread::sleep(Duration::from_secs(1));
    assert_eq!(console(&session).matches("has not answered").count(), 1);
    // A pause cannot be had, and says why instead of waiting.
    let why = session.pause().unwrap_err();
    assert!(
        why.to_string().contains("stalls") && why.to_string().contains("Stop ends the run"),
        "{why}"
    );
    let begun = Instant::now();
    let ended = session.stop().unwrap();
    assert!(
        begun.elapsed() < Duration::from_secs(10),
        "{:?}",
        begun.elapsed()
    );
    assert_eq!(ended.state, SessionState::Failed);
    let why = ended.error.unwrap();
    assert!(
        why.contains("stalls") && why.contains("without it"),
        "{why}"
    );
    drop(session);
}

#[test]
fn a_slow_library_is_waited_for_and_told_when_it_goes_on() {
    let temp = Scratch::new();
    let session = run(stalls(&temp, true));
    until_said(&session, "has not answered");
    until_said(&session, "has answered again");
    session.pause().unwrap();
    assert_eq!(session.stop().unwrap().state, SessionState::Stopped);
}
