use super::*;
use crate::self_test::{Act, Script, Test};
use crate::test_libraries::built;
use crate::{choices, engine_run::Command, opening::Opening, settings::Settings};
use std::{fs, path::PathBuf};
use std::{
    thread,
    time::{Duration, Instant},
};
use sweepersim_engine::{
    host::AppSession,
    session::{Pace, SlotId, SlotImage, VirtualTime},
};

fn repository(file: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(file)
}

fn in_room(cfg: Settings) -> Settings {
    Settings {
        scene: repository("scenes/room.json"),
        ..cfg
    }
}

/// Poll until `done`, as an app's timer does.
fn wait(s: &mut Session, done: impl Fn(&Session) -> bool) {
    let begun = Instant::now();
    while !done(s) {
        assert!(begun.elapsed() < Duration::from_secs(60), "{}", s.error);
        thread::sleep(Duration::from_millis(5));
        s.poll();
    }
}

fn end(s: &mut Session) {
    s.stop();
    wait(s, |s| !s.running());
}

fn bench() -> Session {
    let cfg = crate::settings::fixture("bench").unwrap();
    Session::start(in_room(cfg)).unwrap()
}

/// The test the apps run on themselves, through the session alone.
#[test]
fn the_bench_steps_places_drives_and_brakes() {
    let mut s = bench();
    let mut script = Script::new(Test::Bench);
    let begun = Instant::now();
    loop {
        assert!(
            begun.elapsed() < Duration::from_secs(60),
            "step {}: {}",
            script.step,
            s.error
        );
        thread::sleep(Duration::from_millis(50));
        s.poll();
        assert_eq!(s.error, "", "step {}", script.step);
        match script.next(&mut s, false) {
            Some(Act::Step(size)) => s.advance(choices::STEPS[size]),
            Some(Act::Place([x, y, yaw])) => {
                s.pause_for_pose();
                s.place(x, y, yaw);
            }
            Some(Act::Drive(speed)) => s.drive(speed, 0., false),
            Some(Act::Brake) => s.drive(0., 0., true),
            Some(Act::Stop) => s.stop(),
            Some(Act::Pass(_)) => break,
            _ => {}
        }
    }
    assert_eq!(s.status, Some(0));
}

#[test]
fn a_state_without_a_speed_leaves_none_on_the_label() {
    let mut s = bench();
    for (flags, known) in [(PROGRESS_SPEED, true), (0, false)] {
        s.take(News {
            progress: Some(ProgressRow {
                flags,
                speed: 0.5,
                ..Default::default()
            }),
            ..Default::default()
        });
        assert_eq!(s.reached().is_some(), known);
    }
    end(&mut s);
}

#[test]
fn a_bench_waits_for_a_data_byte_and_pauses() {
    let mut s = bench();
    wait(&mut s, Session::has_registers);
    s.until_next(false);
    assert!(s.awaiting && !s.paused);
    // This image reads nothing: pausing ends the wait.
    s.toggle();
    wait(&mut s, |s| s.paused && !s.awaiting);
    end(&mut s);
}

#[test]
fn a_command_does_not_wait_for_the_run_and_a_dropped_run_neither() {
    let mut s = bench();
    wait(&mut s, Session::has_registers);
    // The engine takes nothing more until it is released, which happens
    // only after the calls have returned.
    let (release, held) = std::sync::mpsc::channel();
    s.engine.send(Command::Hold(held));
    let (returned, calls) = std::sync::mpsc::channel();
    thread::spawn(move || {
        for _ in 0..4 {
            s.advance(choices::STEPS[5]);
        }
        s.drive(100., 0., false);
        s.toggle();
        s.set_speed(0);
        drop(s);
        let _ = returned.send(());
    });
    calls
        .recv_timeout(Duration::from_secs(60))
        .expect("a call waited for the engine");
    drop(release);
}

fn libraries() -> Settings {
    in_room(Settings {
        whole: built("minimal_universal"),
        ..Settings::default()
    })
}

#[test]
fn a_run_of_libraries_records_pauses_steps_and_takes_a_key() {
    let file = std::env::temp_dir()
        .join(std::process::id().to_string())
        .with_extension("tlm");
    let mut s = Session::start(Settings {
        record: file.clone(),
        ..libraries()
    })
    .unwrap();
    wait(&mut s, |s| s.live.sequence > 0);
    s.toggle();
    wait(&mut s, |s| s.paused);
    s.advance(1);
    s.toggle();
    wait(&mut s, |s| !s.paused);
    s.key('A');
    s.set_speed(4);
    end(&mut s);
    assert_eq!((s.status, s.error.as_str()), (Some(0), ""));
    s.verify_recording(false).unwrap();
    fs::remove_file(file).unwrap();
}

#[test]
fn a_board_of_register_libraries_takes_console_text_and_stops() {
    let cfg = in_room(Settings {
        linux_library: true,
        nav: built("s50_ap_registers"),
        mcu: built("s50_mcu_registers"),
        ..Settings::default()
    });
    let mut s = Session::start(cfg).unwrap();
    wait(&mut s, |s| s.live.sequence > 0);
    s.uart("help");
    s.toggle();
    wait(&mut s, |s| s.paused);
    s.toggle();
    wait(&mut s, |s| !s.paused);
    end(&mut s);
    assert_eq!((s.status, s.error.as_str()), (Some(0), ""));
}

#[test]
fn a_run_that_fails_ends_and_says_why() {
    // Reset vectors and a branch to itself: an MCU that never gets ready
    // cannot take a panel key.
    let idle = std::env::temp_dir()
        .join(std::process::id().to_string())
        .with_extension("idle");
    fs::write(&idle, [0, 0, 1, 0x20, 9, 0, 0, 8, 0xfe, 0xe7]).unwrap();
    let mut s = Session::start(in_room(Settings {
        linux_library: true,
        nav: built("s50_ap_registers"),
        flash: idle.clone(),
        ..Settings::default()
    }))
    .unwrap();
    s.key('A');
    wait(&mut s, |s| !s.running());
    assert_eq!(s.status, Some(1));
    assert!(s.error.contains("the MCU was not ready"), "{}", s.error);
    fs::remove_file(idle).unwrap();
}

#[test]
fn the_time_follows_every_step() {
    let mut s = Session::start(libraries()).unwrap();
    wait(&mut s, |s| s.live.sequence > 0);
    s.toggle();
    wait(&mut s, |s| s.paused);
    // The first step sets out from where the run really stands.
    s.advance(1);
    wait(&mut s, |s| s.stepped_to > 0);
    for _ in 0..5 {
        let before = s.stepped_to;
        s.advance(1);
        wait(&mut s, |s| s.stepped_to > before);
        assert_eq!(s.stepped_to, before + 1_000_000);
        assert!(s.live.ns >= s.stepped_to);
    }
    end(&mut s);
}

#[test]
fn a_stop_takes_the_fault_with_it() {
    let mut s = Session::start(libraries()).unwrap();
    s.error = "fault".into();
    s.stop();
    assert_eq!(s.error, "");
    // What the ending run says of it again is not shown again.
    s.error = "fault".into();
    wait(&mut s, |s| !s.running());
    assert_eq!(s.error, "");
}

#[test]
fn nothing_of_one_run_reaches_the_next() {
    let mut first = Session::start(libraries()).unwrap();
    wait(&mut first, |s| s.live.sequence > 0);
    // The first run goes on, telling its text, while the next one runs.
    let mut next = bench();
    wait(&mut next, Session::has_registers);
    let begun = Instant::now();
    wait(&mut next, |_| begun.elapsed() > Duration::from_secs(1));
    assert!(next.running() && next.paused, "{}", next.error);
    assert_eq!((next.ticks(), next.scans, next.consoles.printed), (0, 0, 0));
    assert!(next.core.is_empty(), "{:?}", next.core);
    end(&mut next);
    end(&mut first);
}

#[test]
fn a_run_stopped_before_it_has_opened_ends() {
    let mut opening = Opening::new(libraries());
    opening.stop();
    let (_, opened) = std::iter::repeat_with(|| {
        thread::sleep(Duration::from_millis(5));
        opening.take()
    })
    .take(6000)
    .flatten()
    .next()
    .expect("the start never finished");
    let mut session = opened.unwrap().session;
    wait(&mut session, |s| !s.running());
}

/// What the truth records of an events file say, each with its time.
fn told(events: &str) -> Vec<serde_json::Value> {
    events
        .lines()
        .map(|line| serde_json::from_str::<serde_json::Value>(line).unwrap())
        .filter(|line| line["type"] == "truth")
        .map(|line| serde_json::json!([line["t_ns"], line["truth"]]))
        .collect()
}

#[test]
fn a_run_records_the_events_the_engine_writes() {
    let file = std::env::temp_dir().join(format!("record-{}.tlm", std::process::id()));
    let events = file.with_extension("jsonl");
    let mut s = Session::start(Settings {
        record: file.clone(),
        ..libraries()
    })
    .unwrap();
    s.set_speed(4);
    wait(&mut s, |s| s.ticks() > 4 * 72_000_000);
    end(&mut s);
    assert_eq!((s.status, s.error.as_str()), (Some(0), ""));
    let recorded = fs::read_to_string(&events).unwrap();
    let last: serde_json::Value = serde_json::from_str(recorded.lines().last().unwrap()).unwrap();
    assert_eq!(last["exit_code"], 0, "{last}");

    // The same run as the command line makes it, which ends at a given time.
    let alone = std::env::temp_dir().join(format!("record-alone-{}.jsonl", std::process::id()));
    let cfg = libraries();
    let slots = [(
        SlotId("all".into()),
        SlotImage::FirmwareLibrary {
            path: cfg.whole.clone(),
        },
    )];
    let mut config =
        AppSession::config(cfg.robot_value(), cfg.scene.clone(), slots.into()).unwrap();
    config.pace = Pace::Maximum;
    config.end = Some(VirtualTime(3_000_000_000));
    let run = AppSession::open(config, Default::default(), None).unwrap();
    run.record_events(Box::new(fs::File::create(&alone).unwrap()))
        .unwrap();
    run.start().unwrap();
    run.resume().unwrap();
    let mut seen = 0;
    while let Some(now) = run.wait(seen) {
        seen = now;
    }
    run.stop().unwrap();
    let expected = told(&fs::read_to_string(&alone).unwrap());
    let ours = told(&recorded);
    let shared = expected.len().saturating_sub(expected.len() / 10);
    assert!(
        shared > 8 && ours.len() >= shared,
        "{} of {}",
        ours.len(),
        expected.len()
    );
    assert_eq!(ours[..shared], expected[..shared]);
    for file in [file, events, alone] {
        let _ = fs::remove_file(file);
    }
}
