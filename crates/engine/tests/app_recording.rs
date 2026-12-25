// SPDX-License-Identifier: Apache-2.0
//! An app's recording of a run is the command line's.
#[path = "common/files.rs"]
mod files;

use files::{built, build_dir, Scratch};
use serde_json::Value;
use std::{
    fs,
    fs::File,
    path::Path,
    process::Command,
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc, Arc,
    },
    time::Duration,
};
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

/// A library run that ends at `end`, recorded into `out`.
fn recorded(end: Option<u64>, trace_bytes: u64, out: Box<dyn std::io::Write + Send>) -> AppSession {
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/room.json");
    let library = built(&build_dir(), "minimal_universal");
    let slots = [(SlotId("all".into()), SlotImage::FirmwareLibrary { path: library })].into();
    let mut config = AppSession::config("roborock_s50", scene, slots).unwrap();
    config.pace = Pace::Maximum;
    config.end = end.map(VirtualTime);
    config.recording.max_trace_bytes = std::num::NonZeroU64::new(trace_bytes).unwrap();
    let session = AppSession::open(config, HostSettings::default(), None).unwrap();
    session.record_events(out).unwrap();
    session.start().unwrap();
    session
}

/// Takes the header; from then on it waits for `go` once, or fails.
struct Slow {
    armed: Arc<AtomicBool>,
    go: Option<mpsc::Receiver<()>>,
    fails: bool,
}

impl std::io::Write for Slow {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        if self.armed.load(Ordering::SeqCst) {
            if self.fails {
                return Err(std::io::Error::other("the disk is full"));
            }
            if let Some(go) = self.go.take() {
                go.recv_timeout(Duration::from_secs(60)).map_err(std::io::Error::other)?;
            }
        }
        Ok(bytes.len())
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// Why `stop` says the recording of two seconds into `writer` is not whole.
fn not_whole(fails: bool) -> String {
    let armed = Arc::new(AtomicBool::new(false));
    let (release, go) = mpsc::channel();
    let writer = Slow { armed: armed.clone(), go: Some(go), fails };
    let session = recorded(Some(2_000_000_000), 4096, Box::new(writer));
    armed.store(true, Ordering::SeqCst);
    session.resume().unwrap();
    let mut news = 0;
    while let Some(now) = session.wait(news) {
        news = now;
    }
    let _ = release.send(());
    session.stop().unwrap().error.expect("stop says nothing")
}

#[test]
fn stopping_tells_that_events_were_lost_to_a_slow_writer() {
    let why = not_whole(false);
    assert!(why.contains("lost"), "{why}");
}

#[test]
fn stopping_tells_that_the_events_file_cannot_be_written() {
    let why = not_whole(true);
    assert!(why.contains("the disk is full"), "{why}");
}

#[test]
fn a_stop_of_a_run_without_an_end_is_a_success() {
    let temp = Scratch::new();
    let path = temp.0.join("app.jsonl");
    let session = recorded(None, 1 << 24, Box::new(File::create(&path).unwrap()));
    session.step(VirtualDuration(500_000_000)).unwrap();
    assert_eq!(session.stop().unwrap().error, None);
    let text = fs::read_to_string(path).unwrap();
    let summary: Value = serde_json::from_str(text.lines().last().unwrap()).unwrap();
    assert_eq!((&summary["exit_code"], &summary["exit"]), (&0.into(), &"success".into()), "{summary}");
}
