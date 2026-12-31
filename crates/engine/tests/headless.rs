// SPDX-License-Identifier: Apache-2.0
//! Headless sessions end to end: the sweepersim binary and the Session API
//! over the native example firmware, which needs no private material.
//!
//! The tests marked `#[ignore]` need the private OEM images and the
//! `sweepersim-unicorn-worker` binary. Run them with
//!
//! ```text
//! cargo build --release -p sweepersim-unicorn-worker
//! SWEEPERSIM_FIRMWARE=.../mcu/full.bin SWEEPERSIM_SCENE=.../scene.json \
//! SWEEPERSIM_UNICORN_DIR=.../.work/unicorn/macos SWEEPERSIM_REF_60_LOG=.../.work/ref/main-60.log \
//! cargo test --release -p sweepersim-engine --test headless -- --ignored --test-threads 1
//! ```
//!
//! where the boot directory is two levels above `SWEEPERSIM_FIRMWARE`, the Unicorn
//! directory holds `libunicorn.2.dylib` and its shims, and the reference log
//! is the events of a 60 s `sweepersim run` of the same images and the same scene
//! (parallel, unpaced): a scene with a mesh gives other runs than its grid.
//! The worker is taken from `SWEEPERSIM_UNICORN_WORKER`, else from beside `sweepersim`
//! in the same target directory.

#[path = "common/files.rs"]
mod files;

use std::{
    collections::BTreeMap,
    num::{NonZeroU32, NonZeroU64, NonZeroUsize},
    path::{Path, PathBuf},
    process::Command,
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};
use sweepersim_engine::host::{robot_model, EngineHost, EventFile, HostSettings};
use sweepersim_engine::session::*;

const MS: u64 = 1_000_000;
const S: u64 = 1_000_000_000;

fn example_library() -> PathBuf {
    let programs = Path::new(env!("CARGO_BIN_EXE_sweepersim"))
        .parent()
        .unwrap();
    files::built(programs, "minimal_universal")
}

fn room() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json")
}

fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("sweepersim-headless-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    dir.join(name)
}

fn sweepersim(args: &[&str]) -> (i32, String) {
    let output = Command::new(env!("CARGO_BIN_EXE_sweepersim"))
        .args(args)
        .output()
        .unwrap();
    (
        output.status.code().unwrap_or(-1),
        String::from_utf8_lossy(&output.stderr).into_owned(),
    )
}

/// `library` as the whole robot.
fn whole(library: &str) -> String {
    format!("all=library:{library}")
}

fn native_args<'a>(library: &'a str, scene: &'a str) -> Vec<&'a str> {
    vec!["run", "--scene", scene, "--processor", library]
}

/// A number field of a flat JSON record, found textually.
fn number_after(record: &str, key: &str) -> f64 {
    let at = record
        .find(&format!("\"{key}\":"))
        .unwrap_or_else(|| panic!("no {key} in {record}"));
    let rest = &record[at + key.len() + 3..];
    let end = rest
        .find(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | '-' | 'e' | '+')))
        .unwrap();
    rest[..end].parse().unwrap()
}

#[test]
fn sweepersim_runs_the_native_example_for_minutes_deterministically() {
    let library = example_library();
    let scene = room();
    let (library, scene) = (whole(library.to_str().unwrap()), scene.to_str().unwrap());
    let library = library.as_str();
    let mut outputs = Vec::new();
    for run in 0..2 {
        let events = scratch(&format!("native-{run}.ndjson"));
        let mut args = native_args(library, scene);
        args.extend(["--for", "180s", "--pace", "max", "--press-start-at", "1s"]);
        args.extend(["--output", events.to_str().unwrap()]);
        let (code, stderr) = sweepersim(&args);
        assert_eq!(code, 0, "{stderr}");
        outputs.push(std::fs::read_to_string(&events).unwrap());
    }
    let records = |text: &str| -> Vec<String> {
        text.lines()
            .filter(|l| !l.starts_with("{\"record\":\"summary\""))
            .map(String::from)
            .collect()
    };
    let (first, second) = (&outputs[0], &outputs[1]);
    assert_eq!(
        records(first),
        records(second),
        "recordings differ between runs"
    );

    let summary = first.lines().last().unwrap();
    assert!(summary.contains("\"reason\":\"end\""), "{summary}");
    assert!(summary.contains("\"exit_code\":0"), "{summary}");
    assert!(summary.contains("\"events_skipped\":0"), "{summary}");
    assert_eq!(number_after(summary, "committed_ns"), (180 * S) as f64);
    assert_eq!(number_after(summary, "ticks"), 180_000.0);
    // One physics request per control tick, one more at each 2.5 ms boundary
    // that falls inside a tick, and the first span at time zero.
    assert_eq!(number_after(summary, "physics_steps"), 72_001.0);
    assert_eq!(number_after(summary, "physics_requests"), 216_001.0);
    assert!(number_after(summary, "real_time_ratio") > 1.0, "{summary}");
    // The press landed at exactly 1 s and the robot then moved around.
    let lines: Vec<&str> = first.lines().collect();
    assert!(lines.iter().any(|l| l.contains("\"t_ns\":1000000000,")
        && l.contains("\"panel.key.start\"")
        && l.contains("\"level\":true")));
    assert!(lines.iter().any(|l| l.contains("\"t_ns\":1250000000,")
        && l.contains("\"panel.key.start\"")
        && l.contains("\"level\":false")));
    let truth: Vec<(f64, f64)> = lines
        .iter()
        .filter(|l| l.contains("\"type\":\"truth\""))
        .map(|l| (number_after(l, "x"), number_after(l, "y")))
        .collect();
    assert_eq!(truth.len(), 900, "one ground-truth sample every 200 ms");
    let travelled: f64 = truth
        .windows(2)
        .map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1))
        .sum();
    assert!(travelled > 5.0, "the example only travelled {travelled} m");
    let bumps = lines
        .iter()
        .filter(|l| l.contains("\"sensor\":\"bumper.") && l.contains("\"active\":true"))
        .count();
    assert!(bumps > 0, "no bumper contact in three minutes");
}

#[test]
fn sweepersim_exit_codes_tell_configuration_from_run_failures() {
    let library = example_library();
    let scene = room();
    let (library, scene) = (whole(library.to_str().unwrap()), scene.to_str().unwrap());
    let library = library.as_str();
    let quiet = scratch("codes.ndjson");
    let quiet = quiet.to_str().unwrap();
    // Configuration: missing scene, unknown option, emulated press off schedule.
    assert_eq!(
        sweepersim(&["run", "--processor", library, "--for", "1s"]).0,
        2
    );
    assert_eq!(sweepersim(&["run", "--warp", "9"]).0, 2);
    let mut args = native_args(library, scene);
    args.extend(["--for", "1s", "--press-start-at", "2s", "--output", quiet]);
    assert_eq!(
        sweepersim(&args).0,
        2,
        "a press after the end is a configuration error"
    );
    // Run failure: the library does not load.
    let not_a_library = whole(scene);
    let mut args = vec!["run", "--scene", scene, "--processor", &not_a_library];
    args.extend(["--for", "1s", "--output", quiet]);
    let (code, stderr) = sweepersim(&args);
    assert_eq!(code, 3, "{stderr}");
    // Deadline not reached: real time with a short wall limit.
    let mut args = native_args(library, scene);
    args.extend([
        "--for",
        "600s",
        "--pace",
        "realtime",
        "--wall-limit",
        "300ms",
        "--output",
        quiet,
    ]);
    let (code, stderr) = sweepersim(&args);
    assert_eq!(code, 1, "{stderr}");
    assert!(std::fs::read_to_string(quiet)
        .unwrap()
        .contains("\"reason\":\"paused:walllimit\""));
    assert_eq!(sweepersim(&["test", "scenarios"]).0, 2);
    assert_eq!(sweepersim(&["mcp"]).0, 2);
    assert_eq!(sweepersim(&["capabilities"]).0, 0);
}

/// The example room with a `mesh` of its own, in a directory whose name
/// has a space: a floor and the four border walls, without the box and the
/// wall stub that the grid has. `floor` false leaves no floor under the
/// start.
fn room_with_mesh(tag: &str, floor: bool) -> PathBuf {
    let dir = scratch(&format!("mesh scene {tag}"));
    std::fs::create_dir_all(&dir).unwrap();
    let json = std::fs::read_to_string(room()).unwrap();
    let grid = json
        .split("\"grid\": \"")
        .nth(1)
        .and_then(|r| r.split('"').next())
        .unwrap()
        .to_string();
    let tri = |p: [[f64; 3]; 3]| {
        p.iter()
            .flatten()
            .map(|v| v.to_string())
            .collect::<Vec<_>>()
            .join(" ")
    };
    let quad =
        |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| [tri([a, b, c]), tri([a, c, d])];
    let (x0, x1) = if floor { (0.0, 4.0) } else { (2.0, 4.0) };
    let floor = quad(
        [x0, 0.0, 0.0],
        [x1, 0.0, 0.0],
        [x1, 3.0, 0.0],
        [x0, 3.0, 0.0],
    );
    let h = 0.3;
    let mut walls = Vec::new();
    // Each face wound to face into the room.
    walls.extend(quad(
        [0.05, 0.0, 0.0],
        [0.05, 3.0, 0.0],
        [0.05, 3.0, h],
        [0.05, 0.0, h],
    ));
    walls.extend(quad(
        [3.95, 0.0, 0.0],
        [3.95, 0.0, h],
        [3.95, 3.0, h],
        [3.95, 3.0, 0.0],
    ));
    walls.extend(quad(
        [0.0, 0.05, 0.0],
        [0.0, 0.05, h],
        [4.0, 0.05, h],
        [4.0, 0.05, 0.0],
    ));
    walls.extend(quad(
        [0.0, 2.95, 0.0],
        [4.0, 2.95, 0.0],
        [4.0, 2.95, h],
        [0.0, 2.95, h],
    ));
    let mesh = format!(
        "mesh1 80 60 0.05 {grid}\n2\n{}\n{}\n{}\n0\n",
        floor.join("\n"),
        walls.len(),
        walls.join("\n")
    );
    std::fs::write(dir.join("room.mesh"), mesh).unwrap();
    let scene =
        json.trim_end().strip_suffix('}').unwrap().to_string() + ",\n \"mesh\": \"room.mesh\"\n}\n";
    let path = dir.join("room.json");
    std::fs::write(&path, scene).unwrap();
    path
}

#[test]
fn sweepersim_takes_the_mesh_a_scene_file_names() {
    let library = whole(example_library().to_str().unwrap());
    let library = library.as_str();
    let run = |scene: &Path, tag: &str| {
        let events = scratch(&format!("mesh-{tag}.ndjson"));
        let mut args = native_args(library, scene.to_str().unwrap());
        args.extend([
            "--for",
            "45s",
            "--pace",
            "max",
            "--press-start-at",
            "1s",
            "--output",
            events.to_str().unwrap(),
        ]);
        let (code, stderr) = sweepersim(&args);
        (
            code,
            stderr,
            std::fs::read_to_string(&events).unwrap_or_default(),
        )
    };
    let truth = |text: &str| -> Vec<String> {
        text.lines()
            .filter(|l| l.contains("\"type\":\"truth\""))
            .map(String::from)
            .collect()
    };
    let (code, stderr, grid) = run(&room(), "grid");
    assert_eq!(code, 0, "{stderr}");
    let mesh_scene = room_with_mesh("ok", true);
    let (code, stderr, mesh) = run(&mesh_scene, "mesh");
    assert_eq!(code, 0, "{stderr}");
    assert!(mesh.lines().last().unwrap().contains("\"reason\":\"end\""));
    // The same start, another world: the mesh has no box and no stub.
    let first = truth(&mesh)[0].clone();
    // It has been driving for the 200 ms of the first sample.
    assert!(
        first.contains("\"x\":0.79999") || first.contains("\"x\":0.80000"),
        "{first}"
    );
    assert_ne!(truth(&grid), truth(&mesh));
    // It drives through where the grid has its box, and turns within the
    // mesh's walls.
    let poses: Vec<(f64, f64)> = truth(&mesh)
        .iter()
        .map(|l| (number_after(l, "x"), number_after(l, "y")))
        .collect();
    assert!(
        poses
            .iter()
            .any(|&(x, y)| (2.5..2.9).contains(&x) && (1.0..1.3).contains(&y)),
        "{poses:?}"
    );
    assert!(
        poses
            .iter()
            .all(|&(x, y)| (0.2..3.8).contains(&x) && (0.2..2.8).contains(&y)),
        "{poses:?}"
    );
    assert!(poses.iter().any(|&(x, _)| x > 3.4), "{poses:?}");
    // The same scene twice gives the same run.
    let (_, _, again) = run(&mesh_scene, "again");
    assert_eq!(truth(&mesh), truth(&again));
    // The backend reads the geometry as it loads the scene, as it checks
    // the start: a mesh without floor under the start is a run failure.
    let (code, stderr, _) = run(&room_with_mesh("no floor", false), "nofloor");
    assert_eq!(code, 3, "{stderr}");
    assert!(stderr.contains("no floor under the robot"), "{stderr}");
}

#[test]
fn sweepersim_trace_adds_lidar_frames_with_sample_times() {
    let library = whole(example_library().to_str().unwrap());
    let scene = room();
    let out = scratch("trace.ndjson");
    let mut args = native_args(&library, scene.to_str().unwrap());
    args.extend([
        "--for",
        "4s",
        "--pace",
        "max",
        "--trace",
        "--output",
        out.to_str().unwrap(),
    ]);
    assert_eq!(sweepersim(&args).0, 0);
    let text = std::fs::read_to_string(&out).unwrap();
    let frames: Vec<&str> = text
        .lines()
        .filter(|l| l.contains("\"kind\":\"lidar\""))
        .collect();
    assert_eq!(frames.len(), 100, "one frame every 40 ms");
    // The turret has come up to the speed the example gives it.
    let samples = frames[99].matches("],[").count() + 1;
    assert!((50..=90).contains(&samples), "{samples}");
}

fn native_config(end_s: u64) -> SessionConfig {
    let library = example_library();
    let slots = [(
        SlotId("all".into()),
        SlotImage::FirmwareLibrary { path: library },
    )]
    .into();
    SessionConfig {
        robot: robot_model(None).unwrap(),
        scene: SceneConfig {
            asset: room(),
            start: StartPose::Dock,
        },
        slots,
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
        end: Some(VirtualTime(end_s * S)),
    }
}

fn press(at: u64) -> Injection {
    Injection {
        when: Landing::At(VirtualTime(at)),
        input: Input::Button {
            id: "start".into(),
            hold: VirtualDuration(250 * MS),
        },
    }
}

fn wait(session: &dyn Session, ticket: RunTicket) -> StopReport {
    let begun = Instant::now();
    loop {
        if let RunProgress::Complete(report) = session.poll_run(ticket).unwrap() {
            return report;
        }
        assert!(
            begun.elapsed() < Duration::from_secs(300),
            "run did not finish"
        );
        std::thread::sleep(Duration::from_millis(2));
    }
}

/// Every retained event of the current generation, as (time, event),
/// without lifecycle state changes.
fn events(session: &dyn Session) -> Vec<(VirtualTime, Event)> {
    let key = session.info().unwrap().key;
    let mut cursor = None;
    let mut all = Vec::new();
    loop {
        let query = EventQuery {
            since: cursor,
            from: None,
            before: None,
            filter: EventFilter::default(),
            limit: NonZeroUsize::new(10_000).unwrap(),
            max_bytes: NonZeroUsize::new(1 << 30).unwrap(),
        };
        let page = session.events(key, query).unwrap();
        assert_eq!(page.skipped, 0);
        all.extend(
            page.items
                .into_iter()
                .filter(|e| !matches!(e.event, Event::State(_)))
                .map(|e| (e.stamp.time, e.event)),
        );
        cursor = Some(page.next);
        if !page.more {
            return all;
        }
    }
}

/// Create, press Start at `press_at`, run to the end; return the events.
fn native_run(host: &EngineHost, end_s: u64, press_at: u64) -> Vec<(VirtualTime, Event)> {
    let session = host
        .create(SessionRole::Independent, native_config(end_s))
        .unwrap();
    finish(host, session, end_s, press_at)
}

/// Runs a created session to its end with one press, and closes it.
fn finish(
    host: &EngineHost,
    session: Arc<dyn Session>,
    end_s: u64,
    press_at: u64,
) -> Vec<(VirtualTime, Event)> {
    let key = session.info().unwrap().key;
    session.inject(key, press(press_at)).unwrap();
    session.start(key).unwrap();
    let ticket = session
        .run_until(
            key,
            RunUntil {
                deadline: Some(VirtualTime(end_s * S)),
                ..RunUntil::default()
            },
        )
        .unwrap();
    let report = wait(session.as_ref(), ticket);
    assert_eq!(report.reason, StopReason::End);
    let all = events(session.as_ref());
    host.destroy(key).unwrap();
    all
}

#[test]
fn native_deadlines_steps_and_inputs_land_exactly() {
    let host = EngineHost::new(HostSettings::default());
    let session = host
        .create(SessionRole::Independent, native_config(30))
        .unwrap();
    let key = session.info().unwrap().key;
    let ticket = session.inject(key, press(2 * S)).unwrap();
    assert_eq!(session.start(key).unwrap().clock.committed, VirtualTime(0));
    let until = |t| RunUntil {
        deadline: Some(VirtualTime(t)),
        ..RunUntil::default()
    };
    let report = wait(
        session.as_ref(),
        session.run_until(key, until(1500 * MS)).unwrap(),
    );
    assert_eq!(
        (report.reason, report.clock.committed),
        (StopReason::Deadline, VirtualTime(1500 * MS))
    );
    assert_eq!(
        session.poll_injection(ticket).unwrap(),
        InjectionStatus::Pending
    );
    let step = session
        .step(key, StepUnit::NativeTick, NonZeroU32::new(10).unwrap())
        .unwrap();
    assert_eq!(
        (step.completed_steps, step.clock.committed),
        (10, VirtualTime(1510 * MS))
    );
    // A deadline between ticks lands on the next one.
    let report = wait(
        session.as_ref(),
        session.run_until(key, until(2_000_500_000)).unwrap(),
    );
    assert_eq!(report.clock.committed, VirtualTime(2001 * MS));
    match session.poll_injection(ticket).unwrap() {
        InjectionStatus::Applied { at, effects } => {
            assert_eq!(at.time, VirtualTime(2 * S));
            assert_eq!(effects[0].time, VirtualTime(2250 * MS));
        }
        other => panic!("press not applied: {other:?}"),
    }
    let observation = session.observation(key).unwrap();
    assert_eq!(observation.clock.committed, VirtualTime(2001 * MS));
    assert!(matches!(
        observation.estimate,
        EstimateState::Unavailable { .. }
    ));
    assert!(observation.sensors.iter().any(|s| s.sensor.0 == "imu"));
    session
        .set_pace(key, Pace::Factor(NonZeroU64::new(50_000).unwrap()))
        .unwrap();
    let ticket = session.resume(key).unwrap();
    std::thread::sleep(Duration::from_millis(200));
    let paused = session.pause(key, PauseCause::Requested).unwrap();
    assert!(paused.clock.committed > VirtualTime(2001 * MS));
    assert_eq!(wait(session.as_ref(), ticket), paused);
    let metrics = session.metrics(key, MetricsQuery::Run).unwrap();
    assert!(
        metrics.real_time_ratio.is_some_and(|r| r > 1.0 && r < 80.0),
        "{metrics:?}"
    );
    assert!(metrics
        .counters
        .iter()
        .any(|(name, value)| name == "ticks" && *value > 2001));
    let reset = session.reset(key).unwrap();
    assert_eq!(
        (reset.key.generation, reset.clock.committed),
        (Generation(1), VirtualTime(0))
    );
    let report = wait(
        session.as_ref(),
        session.run_until(reset.key, until(30 * S)).unwrap(),
    );
    assert_eq!(
        (report.reason, session.info().unwrap().state),
        (StopReason::End, SessionState::Stopped)
    );
}

#[test]
fn a_long_native_step_can_be_paused() {
    let host = EngineHost::new(HostSettings::default());
    let session: Arc<dyn Session> = host
        .create(SessionRole::Independent, native_config(3600))
        .unwrap();
    let key = session.info().unwrap().key;
    session.start(key).unwrap();
    let stepper = {
        let session = session.clone();
        std::thread::spawn(move || {
            session
                .step(
                    key,
                    StepUnit::NativeTick,
                    NonZeroU32::new(3_000_000).unwrap(),
                )
                .unwrap()
        })
    };
    while session.info().unwrap().clock.committed < VirtualTime(S) && !stepper.is_finished() {
        std::thread::sleep(Duration::from_millis(5));
    }
    let paused = session.pause(key, PauseCause::Requested).unwrap();
    let step = stepper.join().unwrap();
    assert_eq!(step, paused);
    assert_eq!(step.reason, StopReason::Paused(PauseCause::Requested));
    assert!(step.completed_steps > 0 && step.completed_steps < 3_000_000);
    assert_eq!(
        step.clock.committed,
        VirtualTime(u64::from(step.completed_steps) * MS)
    );
    host.destroy(key).unwrap();
}

#[test]
fn pausing_a_native_session_changes_nothing_it_publishes() {
    let host = EngineHost::new(HostSettings::default());
    let straight = native_run(&host, 60, S);
    let session = host
        .create(SessionRole::Independent, native_config(60))
        .unwrap();
    let key = session.info().unwrap().key;
    session.inject(key, press(S)).unwrap();
    session.start(key).unwrap();
    let end = RunUntil {
        deadline: Some(VirtualTime(60 * S)),
        ..RunUntil::default()
    };
    let ticket = session.run_until(key, end.clone()).unwrap();
    while session.info().unwrap().clock.committed < VirtualTime(20 * S) {
        std::thread::sleep(Duration::from_micros(200));
    }
    let paused = session.pause(key, PauseCause::Requested).unwrap();
    assert!(matches!(paused.reason, StopReason::Paused(_)), "{paused:?}");
    assert_eq!(wait(session.as_ref(), ticket), paused);
    std::thread::sleep(Duration::from_millis(300));
    let report = wait(session.as_ref(), session.run_until(key, end).unwrap());
    assert_eq!(report.reason, StopReason::End);
    assert_eq!(events(session.as_ref()), straight);
}

/// A session's true state is a side channel: a thread reading it as fast as it
/// can, for the whole run, leaves every event the session publishes as it
/// was, and what it reads is a coherent, advancing stream.
#[test]
fn a_reader_polling_the_true_state_changes_nothing_a_session_publishes() {
    use std::sync::atomic::{AtomicBool, Ordering};
    let host = EngineHost::new(HostSettings::default());
    let alone = native_run(&host, 20, S);
    let session = host
        .create(SessionRole::Independent, native_config(20))
        .unwrap();
    let readouts = session.readouts(session.info().unwrap().key).unwrap();
    let stop = Arc::new(AtomicBool::new(false));
    let reader = {
        let stop = stop.clone();
        std::thread::spawn(move || {
            let (mut last, mut first, mut moved, mut reads) = ((0, 0), None, false, 0u64);
            while !stop.load(Ordering::Relaxed) {
                if let Some(t) = readouts.truth() {
                    assert_eq!((t.abi, t.size), (1, 144));
                    let key = (t.sequence, t.ticks);
                    assert!(t.pose.iter().all(|v| v.is_finite()));
                    assert_eq!(
                        t.ticks % 180_000,
                        0,
                        "a snapshot is taken at the start of a 2.5 ms step"
                    );
                    assert!(key >= last, "{key:?} after {last:?}");
                    let start = *first.get_or_insert(t.pose);
                    moved |= (start[0] - t.pose[0]).hypot(start[1] - t.pose[1]) > 0.05;
                    last = key;
                    reads += 1;
                }
            }
            (reads, last.0, moved)
        })
    };
    let watched = finish(&host, session, 20, S);
    stop.store(true, Ordering::Relaxed);
    let (reads, sequence, moved) = reader.join().unwrap();
    assert_eq!(
        alone, watched,
        "a reader of the true state changed what the session published"
    );
    assert!(
        reads > 1000 && sequence > 7000 && moved,
        "reads {reads}, sequence {sequence}, moved {moved}"
    );
}

#[test]
fn two_native_sessions_at_once_match_their_solo_runs() {
    let host = Arc::new(EngineHost::new(HostSettings::default()));
    let solo: Vec<_> = [S, 3 * S]
        .iter()
        .map(|&at| native_run(&host, 90, at))
        .collect();
    let results = Arc::new(Mutex::new(BTreeMap::new()));
    let threads: Vec<_> = [S, 3 * S]
        .into_iter()
        .enumerate()
        .map(|(i, at)| {
            let (host, results) = (host.clone(), results.clone());
            std::thread::spawn(move || {
                let events = native_run(&host, 90, at);
                results.lock().unwrap().insert(i, events);
            })
        })
        .collect();
    for thread in threads {
        thread.join().unwrap();
    }
    let together = results.lock().unwrap();
    assert_ne!(
        solo[0], solo[1],
        "different presses must give different runs"
    );
    assert_eq!(together[&0], solo[0]);
    assert_eq!(together[&1], solo[1]);
}

struct Private {
    root: PathBuf,
    firmware: PathBuf,
    scene: PathBuf,
    unicorn: PathBuf,
    worker: PathBuf,
}

fn sibling_worker() -> PathBuf {
    Path::new(env!("CARGO_BIN_EXE_sweepersim")).with_file_name(format!(
        "sweepersim-unicorn-worker{}",
        std::env::consts::EXE_SUFFIX
    ))
}

#[test]
fn sibling_worker_name_matches_the_platform() {
    let expected = if cfg!(windows) {
        "sweepersim-unicorn-worker.exe"
    } else {
        "sweepersim-unicorn-worker"
    };
    assert_eq!(sibling_worker().file_name().unwrap(), expected);
}

fn private() -> Private {
    let var = |name: &str| {
        PathBuf::from(
            std::env::var_os(name)
                .unwrap_or_else(|| panic!("set {name}; see the module documentation")),
        )
    };
    let firmware = var("SWEEPERSIM_FIRMWARE");
    Private {
        root: firmware.parent().unwrap().parent().unwrap().to_path_buf(),
        firmware,
        scene: var("SWEEPERSIM_SCENE"),
        unicorn: var("SWEEPERSIM_UNICORN_DIR"),
        worker: std::env::var_os("SWEEPERSIM_UNICORN_WORKER")
            .map(PathBuf::from)
            .unwrap_or_else(sibling_worker),
    }
}

/// Events a run of the same inputs must reproduce: those that carry host time
/// removed, and of the emulator's banner its last field (how the AP is hosted).
fn guest_lines(recording: &str) -> Vec<String> {
    let host = ["CORE ", "CPU ", "SYNC ", "IPC "];
    recording
        .lines()
        .filter(|line| line.starts_with(r#"{"record":"event""#))
        .filter(|line| {
            !host
                .iter()
                .any(|head| line.contains(&format!(r#""text":"{head}"#)))
        })
        .map(|line| {
            // The number of an event counts those left out too.
            let line = line.split_once(r#""t_ns":"#).map_or(line, |(_, rest)| rest);
            match line.contains(r#""text":"UNICORN "#) {
                true => line
                    .rsplit_once(" · ")
                    .map_or(line, |(head, _)| head)
                    .to_string(),
                false => line.to_string(),
            }
        })
        .collect()
}

/// The recording of what `session` has published.
fn recorded(session: &dyn Session) -> String {
    let info = session.info().unwrap();
    let mut bytes = Vec::new();
    let mut file = EventFile::begin(&mut bytes, &info).unwrap();
    file.take(session, info.key, |_| {}).unwrap();
    drop(file);
    String::from_utf8(bytes).unwrap()
}

#[test]
#[ignore = "needs the private OEM images; see the module documentation"]
fn vendor_images_through_sweepersim_match_the_reference_run() {
    let p = private();
    let reference = std::fs::read_to_string(
        std::env::var_os("SWEEPERSIM_REF_60_LOG").expect("set SWEEPERSIM_REF_60_LOG"),
    )
    .unwrap();
    let events = scratch("vendor.ndjson");
    let unicorn = p.unicorn.join(if cfg!(windows) {
        "unicorn.dll"
    } else {
        "libunicorn.2.dylib"
    });
    let args = [
        "run",
        "--root",
        p.root.to_str().unwrap(),
        "--firmware",
        p.firmware.to_str().unwrap(),
        "--scene",
        p.scene.to_str().unwrap(),
        "--unicorn-library",
        unicorn.to_str().unwrap(),
        "--shim-dir",
        p.unicorn.to_str().unwrap(),
        "--unicorn-worker",
        p.worker.to_str().unwrap(),
        "--for",
        "60s",
        "--pause-at",
        "30s",
        "--pause-hold",
        "2s",
        "--output",
        events.to_str().unwrap(),
    ];
    let (code, stderr) = sweepersim(&args);
    assert_eq!(code, 0, "{stderr}");
    assert_eq!(
        guest_lines(&std::fs::read_to_string(events).unwrap()),
        guest_lines(&reference)
    );
}

#[test]
#[ignore = "needs the private OEM images; see the module documentation"]
fn a_native_session_beside_an_emulated_one_matches_its_solo_run() {
    let p = private();
    let reference = std::fs::read_to_string(
        std::env::var_os("SWEEPERSIM_REF_60_LOG").expect("set SWEEPERSIM_REF_60_LOG"),
    )
    .unwrap();
    let host = Arc::new(EngineHost::new(HostSettings {
        unicorn_library: Some(p.unicorn.join(if cfg!(windows) {
            "unicorn.dll"
        } else {
            "libunicorn.2.dylib"
        })),
        shim_dir: Some(p.unicorn.clone()),
        unicorn_worker: Some(p.worker.clone()),
    }));
    let solo = native_run(&host, 600, S);
    let mut config = native_config(60);
    config.scene.asset = p.scene.clone();
    config.slots = [
        (
            SlotId("ap".into()),
            SlotImage::Vendor {
                artifacts: ImageArtifacts::BootDirectory {
                    root: p.root.clone(),
                    kernel: None,
                },
            },
        ),
        (
            SlotId("mcu".into()),
            SlotImage::Vendor {
                artifacts: ImageArtifacts::Raw(p.firmware.clone()),
            },
        ),
    ]
    .into_iter()
    .collect();
    let emulated = host.create(SessionRole::Independent, config).unwrap();
    let key = emulated.info().unwrap().key;
    emulated.start(key).unwrap();
    let ticket = emulated
        .run_until(
            key,
            RunUntil {
                deadline: Some(VirtualTime(60 * S)),
                ..RunUntil::default()
            },
        )
        .unwrap();
    // The native session runs its 600 s while the board runs its 60 s.
    let beside = native_run(&host, 600, S);
    assert_eq!(wait(emulated.as_ref(), ticket).reason, StopReason::End);
    let events = recorded(emulated.as_ref());
    host.destroy(key).unwrap();
    assert_eq!(beside, solo);
    assert_eq!(guest_lines(&events), guest_lines(&reference));
}

/// Two boards in one process at the same time: each emulated session starts
/// its own sweepersim-unicorn-worker process with its own guest RAM, and each must
/// publish exactly what a solo run publishes.
#[test]
#[ignore = "needs the private OEM images; see the module documentation"]
fn two_emulated_sessions_at_once_each_match_their_solo_run() {
    // Both boards would write the same map file names into one directory.
    assert!(
        std::env::var_os("SWEEPERSIM_MAP_DUMP").is_none(),
        "unset SWEEPERSIM_MAP_DUMP for this test"
    );
    let p = private();
    let reference = std::fs::read_to_string(
        std::env::var_os("SWEEPERSIM_REF_60_LOG").expect("set SWEEPERSIM_REF_60_LOG"),
    )
    .unwrap();
    let host = Arc::new(EngineHost::new(HostSettings {
        unicorn_library: Some(p.unicorn.join(if cfg!(windows) {
            "unicorn.dll"
        } else {
            "libunicorn.2.dylib"
        })),
        shim_dir: Some(p.unicorn.clone()),
        unicorn_worker: Some(p.worker.clone()),
    }));
    let config = || {
        let mut config = native_config(60);
        config.scene.asset = p.scene.clone();
        config.slots = [
            (
                SlotId("ap".into()),
                SlotImage::Vendor {
                    artifacts: ImageArtifacts::BootDirectory {
                        root: p.root.clone(),
                        kernel: None,
                    },
                },
            ),
            (
                SlotId("mcu".into()),
                SlotImage::Vendor {
                    artifacts: ImageArtifacts::Raw(p.firmware.clone()),
                },
            ),
        ]
        .into_iter()
        .collect();
        config
    };
    let runs: Vec<_> = (0..2)
        .map(|_| {
            let session = host.create(SessionRole::Independent, config()).unwrap();
            let key = session.info().unwrap().key;
            (session, key)
        })
        .collect();
    // Both run at once: each started before either is waited for.
    let tickets: Vec<_> = runs
        .iter()
        .map(|(session, key)| {
            session.start(*key).unwrap();
            session
                .run_until(
                    *key,
                    RunUntil {
                        deadline: Some(VirtualTime(60 * S)),
                        ..RunUntil::default()
                    },
                )
                .unwrap()
        })
        .collect();
    let mut workers = Vec::new();
    for ((session, key), ticket) in runs.iter().zip(tickets) {
        assert_eq!(wait(session.as_ref(), ticket).reason, StopReason::End);
        let events = recorded(session.as_ref());
        host.destroy(*key).unwrap();
        let pid = events
            .lines()
            .find_map(|line| {
                Some(
                    line.split_once("\"text\":\"IPC sweepersim-unicorn-worker pid=")?
                        .1,
                )
            })
            .and_then(|rest| rest.split_whitespace().next())
            .map(String::from)
            .expect("an IPC line naming the worker");
        workers.push(pid);
        assert_eq!(guest_lines(&events), guest_lines(&reference));
    }
    assert_ne!(workers[0], workers[1], "each session has its own worker");
}

#[test]
fn run_has_its_own_help() {
    for args in [&["run", "--help"][..], &["run", "--for", "1s", "-h"]] {
        let result = Command::new(env!("CARGO_BIN_EXE_sweepersim"))
            .args(args)
            .output()
            .unwrap();
        let said = String::from_utf8_lossy(&result.stdout);
        assert!(
            result.status.success(),
            "{}",
            String::from_utf8_lossy(&result.stderr)
        );
        assert!(
            said.starts_with("sweepersim run ") && said.contains("--processor SLOT=library:FILE"),
            "{said}"
        );
        assert!(!said.contains("sweepersim mcp"), "{said}");
    }
}

#[test]
fn the_names_of_one_robot_are_listed() {
    let names = |robot: &str| {
        let result = Command::new(env!("CARGO_BIN_EXE_sweepersim"))
            .args(["names", "--robot", robot])
            .output()
            .unwrap();
        assert!(
            result.status.success(),
            "{}",
            String::from_utf8_lossy(&result.stderr)
        );
        String::from_utf8_lossy(&result.stdout).into_owned()
    };
    let s50 = names("roborock_s50");
    for part in [
        "\nprocessor ap\n",
        "\nprocessor mcu\n",
        "\nprocessor all\n",
        " wall_follow.code ",
        " lidar.duty ",
        " wheel.track ",
    ] {
        assert!(s50.contains(part), "{part}: {s50}");
    }
    let g1 = names("xiaomi_mijia_g1_mjstg1");
    assert!(
        g1.contains(" wheel.left.duty ") && !g1.contains("wall_follow.code"),
        "{g1}"
    );
}

#[test]
fn two_sessions_two_histories() {
    let host = EngineHost::new(HostSettings::default());
    let create = || {
        host.create(SessionRole::Independent, native_config(2))
            .unwrap()
    };
    let (first, second) = (create(), create());
    // The last simulated millisecond each history reaches.
    let reached = |session: &dyn Session, ms: u64| {
        let key = session.info().unwrap().key;
        session.start(key).unwrap();
        let until = RunUntil {
            deadline: Some(VirtualTime(ms * MS)),
            ..RunUntil::default()
        };
        wait(session, session.run_until(key, until).unwrap());
    };
    reached(first.as_ref(), 1000);
    reached(second.as_ref(), 400);
    let history = |session: &dyn Session| {
        let readouts = session.readouts(session.info().unwrap().key).unwrap();
        let mut rows = Vec::new();
        readouts.forces(
            0,
            0,
            sweepersim_engine::physics_history::CAPACITY,
            |_, row| rows.push(row),
        );
        rows
    };
    let (a, b) = (history(first.as_ref()), history(second.as_ref()));
    let ms = |ticks: u64| ticks / 72_000;
    assert!(
        ms(a.last().expect("the first session's history").ticks) >= 990,
        "{}",
        ms(a.last().unwrap().ticks)
    );
    assert!(ms(b.last().expect("the second session's history").ticks) <= 400);
    assert_ne!(a[0].run, b[0].run);
}
