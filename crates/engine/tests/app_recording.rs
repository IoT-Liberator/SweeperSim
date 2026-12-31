// SPDX-License-Identifier: Apache-2.0
//! An app's recording of a run is the command line's, traced or not.
#[path = "common/answering.rs"]
mod answering_image;
#[path = "common/files.rs"]
mod files;

use answering_image::answering;
use files::{build_dir, built, Scratch};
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
use sweepersim_engine::host::{AppSession, HostSettings, PinRow};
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
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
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

    let slots = [(
        SlotId("all".into()),
        SlotImage::FirmwareLibrary { path: library },
    )]
    .into();
    let mut config = AppSession::config("roborock_s50", scene, slots).unwrap();
    config.pace = Pace::Maximum;
    config.end = Some(VirtualTime(2_000_000_000));
    let session = AppSession::open(config, HostSettings::default(), None).unwrap();
    session
        .record_events(Box::new(File::create(&app).unwrap()))
        .unwrap();
    // As the apps run it, for their analyzers.
    session.set_trace(true).unwrap();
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
    for (line, (a, b)) in command_line
        .iter()
        .zip(&app)
        .enumerate()
        .take(app.len() - 1)
    {
        assert_eq!(a, b, "line {line}");
    }
    assert_eq!(
        summary(command_line.last().unwrap()),
        summary(app.last().unwrap())
    );
}

/// The S50 with `slots` filled, as an app runs it.
fn app_config(slots: &[(&str, SlotImage)]) -> SessionConfig {
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
    let slots = slots
        .iter()
        .map(|(name, image)| (SlotId((*name).into()), image.clone()))
        .collect();
    let mut config = AppSession::config("roborock_s50", scene, slots).unwrap();
    config.pace = Pace::Maximum;
    config
}

fn library(name: &str) -> SlotImage {
    SlotImage::FirmwareLibrary {
        path: built(&build_dir(), name),
    }
}

/// The S50's MCU alone, sending over the link all the time.
fn talking_mcu(temp: &Scratch) -> SessionConfig {
    let image = temp.0.join("mcu.bin");
    fs::write(&image, answering()).unwrap();
    app_config(&[(
        "mcu",
        SlotImage::Custom {
            artifacts: ImageArtifacts::Raw(image),
        },
    )])
}

/// The recording of the run of `config` that `run` drives: its events, its last
/// line, and how many transfers the app's rows gave.
fn run_recorded(
    path: &Path,
    config: SessionConfig,
    run: impl FnOnce(&AppSession),
) -> (Vec<String>, Value, usize) {
    let session = AppSession::open(config, HostSettings::default(), None).unwrap();
    session
        .record_events(Box::new(File::create(path).unwrap()))
        .unwrap();
    run(&session);
    let mut pins = vec![PinRow::default(); 1 << 18];
    let pins = session.pins(0, &mut pins).unwrap().count;
    assert_eq!(session.stop().unwrap().error, None);
    let text = fs::read_to_string(path).unwrap();
    let mut lines: Vec<String> = text.lines().map(Into::into).collect();
    let last = summary(&lines.pop().unwrap());
    (lines, last, pins)
}

/// One second in three parts, each traced as `traced` says, with a key pressed
/// if `key`.
fn in_parts(
    temp: &Scratch,
    config: SessionConfig,
    traced: [bool; 3],
    key: bool,
) -> (Vec<String>, Value, usize) {
    run_recorded(
        &temp.0.join(format!("{traced:?}.jsonl")),
        config,
        |session| {
            session.start().unwrap();
            for (part, on) in traced.into_iter().enumerate() {
                session.set_trace(on).unwrap();
                // In the middle part, which each traced run traces.
                if key && part == 1 {
                    let hold = VirtualDuration(100_000_000);
                    session
                        .input(Input::Button {
                            id: "start".into(),
                            hold,
                        })
                        .unwrap();
                }
                session.step(VirtualDuration(333_333_334)).unwrap();
            }
        },
    )
}

fn assert_same(
    quiet: &(Vec<String>, Value, usize),
    traced: &(Vec<String>, Value, usize),
    what: &str,
) {
    assert!(quiet.0.len() > 10);
    assert!(traced.2 > 0, "nothing was traced: {what}");
    for (number, (a, b)) in quiet.0.iter().zip(&traced.0).enumerate() {
        assert_eq!(a, b, "line {number} of {what}");
    }
    assert_eq!(
        (quiet.0.len(), &quiet.1),
        (traced.0.len(), &traced.1),
        "{what}"
    );
}

fn assert_tracing_leaves_the_recording(temp: &Scratch, config: SessionConfig, key: bool) {
    let quiet = in_parts(temp, config.clone(), [false; 3], key);
    for traced in [[true; 3], [false, true, false]] {
        assert_same(
            &quiet,
            &in_parts(temp, config.clone(), traced, key),
            &format!("{traced:?}"),
        );
    }
}

#[test]
fn tracing_a_library_run_leaves_its_recording() {
    let temp = Scratch::new();
    assert_tracing_leaves_the_recording(
        &temp,
        app_config(&[("all", library("minimal_universal"))]),
        true,
    );
}

#[test]
fn tracing_an_mcu_alone_leaves_the_recording() {
    let temp = Scratch::new();
    assert_tracing_leaves_the_recording(&temp, talking_mcu(&temp), false);
}

/// Two processors linked: their run has no end but the one it loads with.
#[test]
fn tracing_two_processors_leaves_the_recording() {
    let temp = Scratch::new();
    let register = |name| SlotImage::RegisterLibrary {
        path: built(&build_dir(), name),
    };
    let slots = [
        ("ap", register("s50_ap_registers")),
        ("mcu", register("s50_mcu_registers")),
    ];
    let mut config = app_config(&slots);
    config.end = Some(VirtualTime(1_000_000_000));
    let run = |on: bool| {
        run_recorded(
            &temp.0.join(format!("{on}.jsonl")),
            config.clone(),
            |session| {
                session.set_trace(on).unwrap();
                session.start().unwrap();
                session.resume().unwrap();
                let mut news = 0;
                while let Some(now) = session.wait(news) {
                    news = now;
                }
            },
        )
    };
    assert_same(&run(false), &run(true), "traced");
}

#[test]
fn an_mcu_that_talks_is_recorded_in_few_bytes() {
    let temp = Scratch::new();
    let (lines, _, pins) = in_parts(&temp, talking_mcu(&temp), [true; 3], false);
    assert!(pins > 10_000, "the MCU says little: {pins} transfers");
    // The run is one virtual second long.
    let bytes: usize = lines.iter().map(|line| line.len() + 1).sum();
    println!("{bytes} B a virtual second");
    assert!(bytes < 100_000, "{bytes} B");
}

/// A library run that ends at `end`, recorded into `out`.
fn recorded(end: Option<u64>, trace_bytes: u64, out: Box<dyn std::io::Write + Send>) -> AppSession {
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
    let library = built(&build_dir(), "minimal_universal");
    let slots = [(
        SlotId("all".into()),
        SlotImage::FirmwareLibrary { path: library },
    )]
    .into();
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
                go.recv_timeout(Duration::from_secs(60))
                    .map_err(std::io::Error::other)?;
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
    let writer = Slow {
        armed: armed.clone(),
        go: Some(go),
        fails,
    };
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
    assert_eq!(
        (&summary["exit_code"], &summary["exit"]),
        (&0.into(), &"success".into()),
        "{summary}"
    );
}
