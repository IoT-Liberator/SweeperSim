// SPDX-License-Identifier: Apache-2.0
//! An app's recording of a run is the command line's.
#[path = "common/files.rs"]
mod files;

use files::{built, build_dir, Scratch};
use serde_json::Value;
use std::{fs, fs::File, path::Path, process::Command};
use sweepersim_engine::host::{AppSession, HostSettings};
use sweepersim_engine::session::*;

/// The last line without what follows the computer's clock.
fn summary(line: &str) -> Value {
    let mut summary: Value = serde_json::from_str(line).unwrap();
    let run = summary["run"].take();
    let object = summary.as_object_mut().unwrap();
    for key in ["wall_s", "real_time_ratio", "run", "last_interval"] {
        object.remove(key);
    }
    object.insert("event_count".into(), run["event_count"].clone());
    summary
}

#[test]
fn an_app_and_the_command_line_write_the_same_recording() {
    let temp = Scratch::new();
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/room.json");
    let library = built(&build_dir(), "minimal_universal");
    let [command_line, app] = ["command-line.jsonl", "app.jsonl"].map(|name| temp.0.join(name));
    let status = Command::new(env!("CARGO_BIN_EXE_sweepersim"))
        .args(["run", "--robot", "roborock_s50", "--for", "2s", "--scene"])
        .arg(&scene)
        .arg("--processor")
        .arg(format!("all=library:{}", library.display()))
        .arg("--output")
        .arg(&command_line)
        .status()
        .unwrap();
    assert!(status.success(), "{status}");

    let slots = [(SlotId("all".into()), SlotImage::FirmwareLibrary { path: library })].into();
    let mut config = AppSession::config("roborock_s50", scene, slots).unwrap();
    config.pace = Pace::Maximum;
    config.end = Some(VirtualTime(2_000_000_000));
    let session = AppSession::open(config, HostSettings::default(), None).unwrap();
    session.record_events(Box::new(File::create(&app).unwrap())).unwrap();
    session.start().unwrap();
    session.resume().unwrap();
    let mut news = 0;
    while let Some(now) = session.wait(news) {
        news = now;
    }
    assert_eq!(session.stop().unwrap().error, None);

    let [command_line, app] = [command_line, app].map(|path| fs::read_to_string(path).unwrap());
    let [command_line, app] = [&command_line, &app].map(|text| text.lines().collect::<Vec<_>>());
    assert!(command_line.len() > 10);
    assert_eq!(command_line.len(), app.len());
    for (line, (a, b)) in command_line.iter().zip(&app).enumerate().take(app.len() - 1) {
        assert_eq!(a, b, "line {line}");
    }
    assert_eq!(summary(command_line.last().unwrap()), summary(app.last().unwrap()));
}
