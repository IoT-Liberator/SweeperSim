// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::column::{reading, State};
use crate::drawing::Ink;
use crate::geometry::Part;
use crate::parts::PanelKey;
use crate::self_test::{Act, Script, Test};
use crate::test_libraries::built;
use crate::{
    choices,
    engine_run::{Command, Update},
    next_session::Settings,
    opening::{play, Opening, Play},
    recording::Capture,
    refresh::{Shown, Stands},
};
use std::{fs, path::PathBuf};
use std::{
    sync::atomic::{AtomicU32, Ordering},
    thread,
    time::{Duration, Instant},
};
use sweepersim_engine::{
    host::{
        AppSession, LiveRow, MarkRow, NameRow, PhysicsRow, PinRow, TruthRow, MARK_PAUSED, MCU_MOVES,
    },
    robot_live,
    session::{Pace, SlotId, SlotImage, VirtualDuration, VirtualTime},
};

fn repository(file: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(file)
}

fn in_room(cfg: Settings) -> Settings {
    Settings {
        scene: repository("crates/engine/tests/fixtures/room.json"),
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
    let cfg = crate::self_test::fixture("bench").unwrap();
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
    let dir = Scratch::new();
    let file = dir.file("run.tlm");
    let mut s = Session::start(Settings {
        record: file,
        ..libraries()
    })
    .unwrap();
    wait(&mut s, |s| s.live.sequence > 0);
    // The computer stays awake for a run that moves, not for a paused one.
    let host = crate::SessionHost::new(libraries());
    assert!(host.keeps_awake(Some(&s)) && host.can_stop(Some(&s)));
    s.toggle();
    wait(&mut s, |s| s.paused);
    assert!(!host.keeps_awake(Some(&s)) && host.can_stop(Some(&s)));
    s.advance(1);
    s.toggle();
    wait(&mut s, |s| !s.paused);
    // Before the first run ever, until A is pressed.
    assert!(s
        .first_run_hint(false)
        .is_some_and(|hint| hint.contains('A')));
    assert_eq!(s.first_run_hint(true), None);
    assert!(!s.ends_first_run());
    s.key(PanelKey::Start);
    assert!(s.ends_first_run() && s.first_run_hint(false).is_none());
    s.set_speed(4);
    s.stop();
    assert!(!host.keeps_awake(Some(&s)) && !host.can_stop(Some(&s)));
    end(&mut s);
    assert_eq!((s.status, s.error.as_str()), (Some(0), ""));
    s.verify_recording(false).unwrap();
}

/// Who else on the computer may read or change `file`.
#[cfg(unix)]
fn rights(file: &std::path::Path) -> u32 {
    use std::os::unix::fs::PermissionsExt;
    fs::metadata(file).unwrap().permissions().mode() & 0o777
}

/// The names in `folder`, in order.
fn names(folder: &std::path::Path) -> Vec<String> {
    let mut names: Vec<_> = fs::read_dir(folder)
        .unwrap()
        .map(|entry| entry.unwrap().file_name().into_string().unwrap())
        .collect();
    names.sort();
    names
}

/// The recording of a run of `cfg` that started, and the names of its files.
fn recorded(folder: &std::path::Path, cfg: &Settings) -> (Capture, Vec<String>) {
    let before = names(folder);
    let (mut capture, _) = Capture::create(cfg).unwrap();
    let new = names(folder)
        .into_iter()
        .filter(|name| !before.contains(name))
        .collect();
    capture.run_started();
    (capture, new)
}

#[test]
fn of_the_recordings_the_app_names_those_of_the_newest_ten_runs_stay() {
    let dir = Scratch::new();
    let folder = dir.file("recordings");
    fs::create_dir(&folder).unwrap();
    crate::paths::keep_telemetry_in(&folder);
    // Older than every run, and named by a person.
    let named = [
        "kitchen.jsonl",
        "kitchen.tlm",
        "linux-hall.tlm",
        "run-hall.jsonl",
    ];
    for name in named {
        let file = fs::File::create(folder.join(name)).unwrap();
        file.set_modified(std::time::UNIX_EPOCH).unwrap();
    }
    // Still open, as in another copy of the app.
    let (open, held) = recorded(&folder, &libraries());
    assert_eq!(held.len(), 2, "{held:?}");
    let runs: Vec<_> = (0..11)
        .map(|_| {
            thread::sleep(Duration::from_millis(20));
            recorded(&folder, &libraries()).1
        })
        .collect();
    let there = |files: &[String]| files.iter().filter(|f| folder.join(f).exists()).count();
    assert_eq!(there(&runs[0]), 0, "both files of the oldest go");
    for files in runs[1..].iter().chain([&held]) {
        assert_eq!(there(files), 2, "{files:?}");
    }
    #[cfg(unix)]
    for file in &held {
        assert_eq!(rights(&folder.join(file)), 0o600, "{file}");
    }
    drop(open);
    recorded(&folder, &libraries());
    assert_eq!(there(&held), 0, "let go, it goes as the oldest");
    assert_eq!(names(&folder).len(), 2 * 10 + named.len());
    assert!(named.iter().all(|name| folder.join(name).exists()));

    // A file the person chooses is theirs, though in that folder.
    let chosen = Settings {
        record: folder.join("mine.tlm"),
        ..libraries()
    };
    recorded(&folder, &chosen);
    assert_eq!(names(&folder).len(), 2 * 11 + named.len());
}

#[test]
fn a_run_records_into_the_apps_folder_or_does_not_start() {
    let dir = Scratch::new();
    let folder = dir.file("recordings");
    crate::paths::keep_telemetry_in(&folder);
    let mut s = Session::start(libraries()).unwrap();
    let log = s.log_file().unwrap();
    assert!(log.starts_with(&folder), "{log:?}");
    #[cfg(unix)]
    assert_eq!(rights(&folder), 0o700);
    wait(&mut s, |s| s.live.sequence > 0);
    end(&mut s);
    assert_eq!((s.status, s.error.as_str()), (Some(0), ""));
    s.verify_recording(false).unwrap();

    let taken = dir.file("taken");
    fs::write(&taken, "").unwrap();
    crate::paths::keep_telemetry_in(&taken);
    let refused = Session::start(libraries()).err().unwrap();
    assert!(refused.contains("taken"), "{refused}");
}

#[test]
fn a_log_nobody_asked_for_is_for_the_owner_alone() {
    let (capture, _) = Capture::create(&libraries()).unwrap();
    #[cfg(unix)]
    assert_eq!(rights(&capture.events_path().unwrap()), 0o600);
}

/// Nothing is copied while the view does not show it, and all of it comes when
/// it does, after the end too.
#[test]
fn the_cloud_is_whole_when_it_is_asked_for_after_the_run() {
    let mut s = Session::start(libraries()).unwrap();
    wait(&mut s, Session::has_scanned);
    end(&mut s);
    assert!(s.cloud.points.is_empty());
    s.refresh_view(
        crate::scene_view::SceneView {
            cloud: true,
            ..Default::default()
        },
        0,
    );
    wait(&mut s, |s| !s.cloud.points.is_empty());
}

#[test]
fn a_run_of_one_processor_says_nothing_of_a_motor_controller() {
    let cfg = Settings {
        robot: "switchbot_k10_plus".into(),
        ..libraries()
    };
    let mut s = Session::start(cfg).unwrap();
    assert!(!s.parts.motor_controller);
    wait(&mut s, |s| s.live.sequence > 0);
    s.key(PanelKey::Start);
    s.toggle();
    wait(&mut s, |s| s.paused);
    let mcu = crate::strings::term_mcu();
    for line in [s.status_line(), s.sync_line(), s.clock_line()] {
        assert!(!line.contains(&mcu) && !line.contains("MHz"), "{line}");
    }
    // Its library tells its keys: no lane of them is one of an MCU.
    assert!(s.lanes(u64::MAX, 0.02, true, true).iter().all(|l| l.linux));
    end(&mut s);
    assert_eq!((s.status, s.error.as_str()), (Some(0), ""));
}

/// The floor marks are of the brushes of the run's own description, which may
/// name no profile or be an edited copy of a built-in one.
#[test]
fn the_floor_marks_are_of_the_run_s_own_brushes() {
    let s50 = crate::robot_model::ROBOTS[0].sdf;
    let edited = s50.replace("<sim:profile>1</sim:profile>", "").replace(
        "<sim:width>0.168</sim:width>",
        "<sim:width>0.100</sim:width>",
    );
    let scratch = Scratch::new();
    let file = scratch.file("robot.sdf");
    fs::write(&file, edited).unwrap();
    let mut s = Session::start(Settings {
        robot: file.to_str().unwrap().into(),
        ..libraries()
    })
    .unwrap();
    // Nothing is polled, so only these steps and places are taken: both brush
    // motors driven while the robot goes 5 cm ahead.
    for n in 0..2u32 {
        let ns = u64::from(n + 1) * 100_000_000;
        s.take(News {
            physics: vec![PhysicsRow {
                ns,
                sequence: u64::from(n + 1),
                flags: 1 << 7 | 1 << 8,
                ..Default::default()
            }],
            truth: vec![TruthRow {
                ns,
                pose: [0.05 * f64::from(n), 0., 0.],
                ..Default::default()
            }],
            ..Default::default()
        });
    }
    s.motion.coverage(u64::MAX);
    let mark = s.motion.marks[0].back().expect("a mark on the floor");
    assert!((mark.a[1] - mark.b[1] - 0.100).abs() < 1e-6, "{:?}", mark.a);
    end(&mut s);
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
fn the_apps_own_telemetry_takes_the_power_channels_and_keeps_them() {
    let cfg = in_room(Settings {
        linux_library: true,
        nav: built("s50_ap_registers"),
        mcu: built("s50_mcu_registers"),
        power: true,
        ..Settings::default()
    });
    assert!(cfg.check().is_err() && !cfg.repeat().power);
    let dir = Scratch::new();
    crate::paths::keep_telemetry_in(&dir.file("recordings"));
    cfg.check().unwrap();
    // As Reset asks for it again.
    let again = cfg.repeat();
    assert!(again.power);
    let mut s = Session::start(again).unwrap();
    wait(&mut s, |s| s.live.sequence > 0);
    end(&mut s);
    assert_eq!((s.status, s.error.as_str()), (Some(0), ""));
    s.verify_recording(false).unwrap();
}

#[test]
fn a_run_that_fails_ends_and_says_why() {
    // Reset vectors and a branch to itself: an MCU that never gets ready
    // cannot take a panel key.
    let dir = Scratch::new();
    let idle = dir.file("idle.bin");
    fs::write(&idle, [0, 0, 1, 0x20, 9, 0, 0, 8, 0xfe, 0xe7]).unwrap();
    let mut s = Session::start(in_room(Settings {
        linux_library: true,
        nav: built("s50_ap_registers"),
        flash: idle,
        ..Settings::default()
    }))
    .unwrap();
    s.key(PanelKey::Start);
    wait(&mut s, |s| !s.running());
    assert_eq!(s.status, Some(1));
    assert!(s.error.contains("the MCU was not ready"), "{}", s.error);
}

#[test]
fn a_second_click_before_the_mark_resumes() {
    let mut s = Session::start(libraries()).unwrap();
    wait(&mut s, |s| s.live.sequence > 0);
    s.toggle();
    assert!(s.paused, "the click shows at once");
    s.toggle();
    assert!(!s.paused);
    // What the run still tells of the pause says nothing any more.
    let before = s.live.ns;
    wait(&mut s, |s| {
        assert!(!s.paused);
        s.turns == 0 && s.live.ns > before + 100_000_000
    });
    // Nor does it when it comes after both answers.
    s.take(News {
        marks: vec![MarkRow {
            kind: MARK_PAUSED,
            ns: before,
            ..MarkRow::default()
        }],
        marks_end: s.turned,
        ..News::default()
    });
    assert!(!s.paused);
    end(&mut s);
}

/// The session `host` was asked for, once it has started.
fn started(host: &mut crate::SessionHost) -> Session {
    let begun = Instant::now();
    assert!(host.start_pending(None), "nothing goes on");
    loop {
        if let Some(opened) = host.take_opened() {
            return opened.unwrap().session;
        }
        assert!(begun.elapsed() < Duration::from_secs(60), "no session");
        thread::sleep(Duration::from_millis(5));
    }
}

#[test]
fn the_speed_chosen_holds_for_the_next_run() {
    let fast = choices::speeds().len() - 1;
    let mut host = crate::SessionHost::new(libraries());
    host.set_speed(fast, None);
    host.restart(libraries(), None);
    let mut s = started(&mut host);
    assert_eq!(s.speed, choices::speeds()[fast]);
    end(&mut s);
    // Also for an MCU alone, and chosen while the session starts.
    host.restart(
        crate::self_test::fixture("bench").map(in_room).unwrap(),
        None,
    );
    host.set_speed(0, None);
    let mut s = started(&mut host);
    assert_eq!((s.speed, host.speed()), (choices::speeds()[0], 0));
    end(&mut s);
}

#[test]
fn what_was_chosen_for_a_robot_stands_in_the_form_and_starts_nothing() {
    use crate::{
        preferences::Preferences,
        setup::{Change, File, Setup},
    };
    let dir = Scratch::new();
    let image = dir.file("linux.img");
    let library = dir.file("own.so");
    for file in [&image, &library] {
        fs::write(file, "").unwrap();
    }
    // As the settings of a K10+ are applied, with a library of the person's own
    // left on the S50.
    let mut applied = Settings {
        robot: "switchbot_k10_plus".into(),
        linux_image: image.clone(),
        ..Settings::default()
    };
    applied.others.insert(
        "roborock_s50".into(),
        crate::chosen::Files {
            nav: library.clone(),
            ..Default::default()
        },
    );
    let started_by_itself = Settings::default_scene();
    let mut host = crate::SessionHost::new(started_by_itself.clone());
    host.chosen.remember(&applied);

    // In the next launch.
    let file = Preferences::file_in(&dir.file("kept"));
    let mut kept = Preferences::default();
    kept.chosen.clone_from(&host.chosen);
    kept.save(&file).unwrap();
    let mut host = crate::SessionHost::new(started_by_itself.clone());
    host.chosen = Preferences::load(&file).chosen;
    assert!(!host.start_pending(None), "nothing starts");
    let form = host.form();
    assert_eq!(form.robot, "switchbot_k10_plus");
    assert_eq!(form.linux_image, image);
    assert_eq!(form.scene, started_by_itself.scene);
    assert_eq!(host.settings.robot, "");
    // The other robot's library comes back with it.
    let mut setup = Setup::new(&form).unwrap();
    let held = |file: File| file.of_settings(&form).clone();
    let s50 = sweepersim_robot_catalog::ROBOTS
        .iter()
        .position(|robot| robot.name == "roborock_s50")
        .unwrap();
    let fields = setup.change(Change::Robot(s50), held).unwrap();
    assert!(
        fields.contains(&(File::NavigationLibrary, library)),
        "{fields:?}"
    );

    // A run of the person's own is shown as it is.
    host.settings = Settings {
        robot: "roborock_s50".into(),
        ..started_by_itself
    };
    assert_eq!(host.form().robot, "roborock_s50");

    // A file that is gone is said where it stands.
    fs::remove_file(&image).unwrap();
    host.settings = Settings::default_scene();
    host.chosen = Preferences::load(&file).chosen;
    let form = host.form();
    let setup = Setup::new(&form).unwrap();
    let note = setup.field(File::LinuxImage, &image).note;
    assert_eq!(
        note,
        Some(crate::strings::error_missing_file(
            &image.display().to_string()
        ))
    );
}

#[test]
fn saved_board_paths_keep_map_saving() {
    let dir = Scratch::new();
    let cfg = in_room(Settings {
        linux_library: true,
        nav: built("s50_ap_registers"),
        mcu: built("s50_mcu_registers"),
        map_saving: true,
        ..Settings::default()
    });
    let file = Settings::board_file(&dir.0);
    cfg.save(&file).unwrap();
    assert!(Settings::load_board(&file).unwrap().map_saving);
}

#[test]
fn an_app_that_draws_the_scene_itself_takes_no_mesh() {
    let cfg = Settings {
        whole: built("minimal_universal"),
        ..Settings::example()
    };
    let cfg = Settings {
        scene: repository("scenes/bathroom/bathroom.json"),
        ..cfg
    };
    for (mut host, drawn) in [
        (crate::SessionHost::new(cfg.clone()), true),
        (crate::SessionHost::new(cfg.clone()).without_mesh(), false),
    ] {
        host.restart(cfg.clone(), None);
        assert!(host.start_pending(None), "nothing goes on");
        let begun = Instant::now();
        let mut opened = loop {
            if let Some(opened) = host.take_opened() {
                break opened.unwrap();
            }
            assert!(begun.elapsed() < Duration::from_secs(60), "no session");
            thread::sleep(Duration::from_millis(5));
        };
        assert_eq!(!opened.mesh.unwrap().is_empty(), drawn);
        end(&mut opened.session);
    }
}

#[test]
fn what_is_replaced_is_drawn_again_though_its_length_and_end_are_as_before() {
    let mut s = bench();
    let ray = |bin| RayRow {
        ns: 7,
        bin,
        ..RayRow::default()
    };
    let news = |bin, x| News {
        scan: Some(vec![ray(bin)]),
        trail: Some(vec![[x, 0.], [1., 1.]]),
        ..News::default()
    };
    s.take(news(1, 0.));
    for (scan, trail) in [(2, 0.), (1, 0.5)] {
        s.take(news(1, 0.));
        let before = Shown::of(&s);
        s.take(news(scan, trail));
        assert!(before != Shown::of(&s), "{scan} {trail}");
    }
    let before = Shown::of(&s);
    s.take(News {
        soft: Some(Vec::new()),
        ..News::default()
    });
    assert!(before != Shown::of(&s));
    end(&mut s);
}

#[test]
fn another_thread_has_the_true_place_without_a_poll() {
    let mut s = Session::start(libraries()).unwrap();
    let watch = s.watch();
    let asked = thread::spawn(move || {
        let begun = Instant::now();
        loop {
            if let Some(truth) = watch.truth() {
                return truth;
            }
            assert!(begun.elapsed() < Duration::from_secs(60), "no true place");
            thread::sleep(Duration::from_millis(5));
        }
    });
    let truth = asked.join().unwrap();
    assert!(truth.pose.iter().all(|v| v.is_finite()));
    end(&mut s);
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
    assert_eq!((next.ticks(), next.consoles.revision), (0, 0));
    assert!(!next.has_scanned());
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
    let dir = Scratch::new();
    let file = dir.file("record.tlm");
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
    let alone = dir.file("alone.jsonl");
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
}

/// A new folder for a test's files, removed with them when the test ends.
struct Scratch(PathBuf);

impl Scratch {
    fn new() -> Self {
        static NEXT: AtomicU32 = AtomicU32::new(0);
        let name = format!(
            "session-{}-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        );
        let path = std::env::temp_dir().join(name);
        fs::create_dir(&path).unwrap();
        Self(path)
    }

    fn file(&self, name: &str) -> PathBuf {
        self.0.join(name)
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn mcu_row(flags: u32, why: &str) -> News {
    let mut row = McuRow {
        flags,
        tick_hz: HZ as u32,
        ..McuRow::default()
    };
    row.why[..why.len()].copy_from_slice(why.as_bytes());
    News {
        mcu: Some(row),
        ..News::default()
    }
}

#[test]
fn a_refusal_is_told_once_and_a_halted_chip_pauses_every_time() {
    let mut s = bench();
    s.take(mcu_row(0, "that is a wall"));
    assert_eq!(s.error, "that is a wall");
    s.error.clear();
    s.paused = false;
    s.take(mcu_row(0, "that is a wall"));
    assert_eq!((s.paused, s.error.as_str()), (false, ""));
    for _ in 0..2 {
        s.paused = false;
        s.take(mcu_row(MCU_HALTED, "the chip stopped"));
        assert!(s.paused);
    }
    end(&mut s);
}

#[test]
fn one_poll_takes_everything_that_has_been_told() {
    let mut s = Session::start(libraries()).unwrap();
    wait(&mut s, |s| s.live.sequence > 0);
    s.toggle();
    wait(&mut s, |s| s.paused);
    // Steps and an end nobody takes: all of it waits for the next poll.
    let update = |s: &Session| {
        let update = s.engine.updates.recv_timeout(Duration::from_secs(60));
        update.expect("the engine did not answer")
    };
    let mut reached = 0;
    for _ in 0..5 {
        s.engine.send(Command::Step(VirtualDuration(1_000_000)));
        reached = loop {
            if let Update::Stepped(ns) = update(&s) {
                break ns;
            }
        };
    }
    s.engine.send(Command::Stop);
    s.ending = Some(loop {
        if let Update::Ended(why) = update(&s) {
            break why;
        }
    });
    let begun = Instant::now();
    while !s.news.ended() {
        assert!(begun.elapsed() < Duration::from_secs(60), "not read");
        thread::sleep(Duration::from_millis(5));
    }
    s.poll();
    assert!(s.progress.ns >= reached, "{} of {reached}", s.progress.ns);
    assert_eq!(s.status, Some(0));
}

#[test]
fn lost_events_are_not_told_as_lost_samples() {
    let mut s = bench();
    s.take(News {
        marks: vec![MarkRow {
            kind: MARK_LOSS,
            value: 5.,
            ..MarkRow::default()
        }],
        ..News::default()
    });
    let report = s.report(0, 0);
    assert!(report.contains(&s::physics_samples_lost(0)), "{report}");
    assert!(report.contains("5 events lost"), "{report}");
    end(&mut s);
}

#[test]
fn a_gap_is_drawn_where_pins_were_lost() {
    let mut s = bench();
    // More pin rows than can wait: the oldest, a millisecond apart, go.
    let rows = |from: u64, count: u64| News {
        pins: (from..from + count)
            .map(|i| PinRow {
                ns: i * 1_000_000,
                channel: u32::MAX,
                ..PinRow::default()
            })
            .collect(),
        ..News::default()
    };
    let mut waiting = rows(0, 1 << 18);
    waiting.join(rows(1 << 18, 500));
    s.take(waiting);
    assert_eq!(s.transfers.gaps, [(0, Some(crate::ticks(500_000_000)))]);
    end(&mut s);
}

#[test]
fn a_bench_shows_its_bumper_and_floor_sensors() {
    let mut s = bench();
    let mut row = McuRow {
        flags: MCU_MOVES,
        bumper: 1,
        cliff: 0b10,
        ..McuRow::default()
    };
    let told = |s: &mut Session, row| {
        s.take(News {
            mcu: Some(row),
            ..News::default()
        });
        [Part::Bumper, Part::Cliff(0), Part::Cliff(1)].map(|part| reading(s.live, part))
    };
    let [bumper, left, right] = told(&mut s, row);
    assert!(bumper.state == State::Alert && bumper.text.starts_with("L closed R open"));
    assert_eq!(
        (left.text, right.text),
        (
            format!("{} · {}", s::sensor_value_floor(), s::sensor_value_bit("0")),
            format!("{} · {}", s::sensor_value_drop(), s::sensor_value_bit("1"))
        )
    );
    row.bumper = 0;
    assert_eq!(told(&mut s, row)[0].state, State::Normal);
    // Without a body there is nothing to feel.
    row.flags = 0;
    assert_eq!(told(&mut s, row)[1].state, State::NotModelled);
    end(&mut s);
}

#[test]
fn a_console_line_is_shown_while_it_waits_for_its_end() {
    let mut s = bench();
    let mut name = NameRow {
        list: CHANNEL_NAMES,
        id: 40,
        ..NameRow::default()
    };
    name.name[..13].copy_from_slice(b"mcu.usart1.tx");
    let pins = |text: &str| {
        text.bytes()
            .map(|byte| PinRow {
                channel: 40,
                value: byte.into(),
                ..PinRow::default()
            })
            .collect::<Vec<_>>()
    };
    s.take(News {
        names: vec![name],
        pins: pins("boot\r\n> "),
        ..News::default()
    });
    assert_eq!(s.console(false), "boot\n> ");
    assert_eq!(s.console_count(false), s::panel_console_count(2));
    s.take(News {
        pins: pins("go\n"),
        ..News::default()
    });
    assert_eq!(s.console(false), "boot\n> go");
    end(&mut s);
}

#[test]
fn a_bench_shows_what_its_chip_writes_to_the_console() {
    let echo = crate::self_test::fixture("echo").unwrap();
    let mut s = Session::start(in_room(Settings {
        flash: echo.flash,
        ..Settings::default()
    }))
    .unwrap();
    s.toggle();
    wait(&mut s, |s| {
        s.console(false) == "The test firmware has started"
    });
    end(&mut s);
}

#[test]
fn the_bumper_travel_is_shown_in_millimetres() {
    let mut s = bench();
    s.live.sequence = 1;
    s.live.travel_mm = 2.5;
    let report = s.report(1, 0);
    let travel = report
        .lines()
        .find(|line| line.starts_with(&s::inspector_label_travel()))
        .unwrap();
    assert!(travel.ends_with("2.50 mm"), "{travel}");
    end(&mut s);
}

#[test]
fn a_recording_that_cannot_make_its_events_leaves_no_telemetry() {
    let dir = Scratch::new();
    fs::write(dir.file("x.jsonl"), b"kept").unwrap();
    let told = Capture::create(&Settings {
        record: dir.file("x.tlm"),
        ..libraries()
    })
    .err()
    .unwrap();
    assert!(told.contains("x.jsonl"), "{told}");
    assert!(!dir.file("x.tlm").exists());
    assert_eq!(fs::read(dir.file("x.jsonl")).unwrap(), b"kept");
}

#[test]
fn a_recording_takes_two_new_files_or_none_and_names_the_one_in_the_way() {
    for (name, events) in [("x.tlm", "x.jsonl"), ("run.2", "run.2.jsonl")] {
        for there in [name, events] {
            let dir = Scratch::new();
            fs::write(dir.file(there), b"kept").unwrap();
            let cfg = Settings {
                record: dir.file(name),
                ..libraries()
            };
            let told = cfg.check().unwrap_err();
            assert!(told.contains(there), "{told}");
            let told = Session::start(cfg).err().unwrap();
            assert!(told.contains(there), "{told}");
            assert_eq!(fs::read(dir.file(there)).unwrap(), b"kept");
            assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 1, "{name}, {there}");
        }
    }
}

#[test]
fn a_run_without_a_chosen_recording_still_has_a_log() {
    let (capture, telemetry) = Capture::create(&libraries()).unwrap();
    assert!(telemetry.is_none());
    let log = capture.events_path().unwrap();
    assert!(log.is_file(), "{}", log.display());
    drop(capture);
    assert!(!log.exists(), "a run that never started keeps its log");
    let bench = Settings {
        flash: "flash.bin".into(),
        whole: Default::default(),
        ..libraries()
    };
    assert!(Capture::create(&bench).unwrap().0.events_path().is_none());
}

#[test]
fn a_run_that_does_not_open_leaves_no_recording() {
    let dir = Scratch::new();
    let library = dir.file("no-library");
    fs::write(&library, b"text").unwrap();
    let cfg = Settings {
        record: dir.file("x.tlm"),
        whole: library,
        ..libraries()
    };
    assert!(Session::start(cfg).is_err());
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 1);
}

#[test]
fn a_place_into_a_wall_is_told_each_time_and_the_bench_runs_on() {
    // The house has what a robot cannot be put into; the plain room takes any pose.
    let cfg = crate::self_test::fixture("bench").unwrap();
    let mut s = Session::start(Settings {
        scene: repository("scenes/default/house.json"),
        ..cfg
    })
    .unwrap();
    wait(&mut s, Session::has_registers);
    for _ in 0..2 {
        s.place(-100., -100., 0.);
        wait(&mut s, |s| !s.error.is_empty());
        // Running on: what the command and the row told of it is taken by now,
        // and the row goes on saying why.
        let run_on = |s: &mut Session| {
            let before = s.ticks();
            wait(s, |s| s.ticks() > before + 36_000_000);
        };
        s.toggle();
        run_on(&mut s);
        s.error.clear();
        run_on(&mut s);
        assert_eq!((s.paused, s.error.as_str()), (false, ""));
        s.toggle();
        assert!(s.paused);
    }
    end(&mut s);
}

#[test]
fn each_figure_of_a_bench_has_one_source_whatever_a_batch_holds() {
    let mut s = bench();
    let told = LiveRow {
        ns: 5,
        sequence: 1,
        flags: robot_live::CLIFF_ADC | robot_live::FIRST_CLIFF,
        cliff_adc: [300, 0, 0, 0],
        travel_mm: 8.86,
        raw_gyro: [1, 2, 3],
        ..LiveRow::default()
    };
    let mcu = McuRow {
        flags: MCU_MOVES,
        ns: 5,
        ..McuRow::default()
    };
    let shown = |s: &Session| {
        let travel = s.report(1, 0);
        let travel = travel
            .lines()
            .find(|line| line.starts_with(&s::inspector_label_travel()))
            .unwrap()
            .to_owned();
        (reading(s.live, Part::Cliff(0)), travel, s.live.raw_gyro)
    };
    let both = News {
        live: Some(told),
        mcu: Some(mcu),
        ..News::default()
    };
    s.take(both);
    let first = shown(&s);
    assert!(first.1.ends_with("8.86 mm"), "{}", first.1);
    for news in [
        News {
            mcu: Some(mcu),
            ..News::default()
        },
        News {
            live: Some(told),
            ..News::default()
        },
    ] {
        s.take(news);
        assert_eq!(shown(&s), first);
    }
    end(&mut s);
}

#[test]
fn a_refusal_goes_with_the_next_command_that_succeeds() {
    let cfg = crate::self_test::fixture("bench").unwrap();
    let mut s = Session::start(Settings {
        scene: repository("scenes/default/house.json"),
        ..cfg
    })
    .unwrap();
    wait(&mut s, Session::has_registers);
    s.place(-100., -100., 0.);
    wait(&mut s, |s| !s.error.is_empty());
    s.drive(0., 0., true);
    wait(&mut s, |s| s.error.is_empty());
    s.place(-100., -100., 0.);
    wait(&mut s, |s| !s.error.is_empty());
    s.toggle();
    wait(&mut s, |s| s.error.is_empty());
    end(&mut s);
}

#[test]
fn a_row_that_comes_late_neither_tells_nor_takes_back_a_refusal() {
    let mut s = bench();
    wait(&mut s, Session::has_registers);
    let (answer, answers) = std::sync::mpsc::channel();
    let engine = std::mem::replace(&mut s.engine.updates, answers);
    let answered = |s: &mut Session, update| {
        answer.send(update).unwrap();
        s.take_updates();
    };
    let why = "that is a wall";
    // The row of a refusal is read after the success of the next command.
    answered(&mut s, Update::Refused(why.into()));
    answered(&mut s, Update::Done);
    s.take(mcu_row(0, why));
    assert_eq!(s.error, "");
    // A row read before a refusal is taken after its answer.
    answered(&mut s, Update::Refused(why.into()));
    s.take(mcu_row(0, ""));
    assert_eq!(s.error, why);
    s.engine.updates = engine;
    end(&mut s);
}

#[test]
fn a_late_mark_of_a_step_does_not_say_the_run_goes_on() {
    let mut s = Session::start(libraries()).unwrap();
    wait(&mut s, |s| s.live.sequence > 0);
    s.toggle();
    wait(&mut s, |s| s.paused);
    s.advance(1);
    wait(&mut s, |s| s.stepped_to > 0 && s.under_way == 0);
    // The step's "goes on" arrives after its end was told, alone.
    s.take(News {
        marks: vec![MarkRow {
            ns: s.stepped_to - 1,
            kind: MARK_RUNNING,
            ..MarkRow::default()
        }],
        // Told after every answer, so that only the step speaks against it.
        marks_end: s.turned + 100,
        ..News::default()
    });
    assert!(s.paused);
    end(&mut s);
}

#[test]
fn the_vector_table_is_told_in_hexadecimal_wherever_it_is() {
    let mut s = bench();
    wait(&mut s, Session::has_registers);
    let dump = s.register_dump();
    let line = dump.lines().find(|line| line.starts_with("VTOR")).unwrap();
    assert!(line.contains("0x"), "{line}");
    end(&mut s);
}

#[test]
fn a_scene_that_cannot_be_read_is_named() {
    let dir = Scratch::new();
    let file = dir.file("notes.txt");
    fs::write(&file, b"some notes").unwrap();
    let told = Session::start(Settings {
        scene: file,
        ..libraries()
    })
    .err()
    .unwrap();
    assert!(told.contains("notes.txt"), "{told}");
}

#[test]
fn a_click_while_a_run_ends_asks_for_the_next_one() {
    let mut s = Session::start(libraries()).unwrap();
    assert_eq!(play(None, Some(&s), false), Play::Toggle);
    s.stop();
    // Not ended yet: no poll has told so.
    assert!(s.running());
    assert_eq!(play(None, Some(&s), false), Play::Next);
    // Settings that wait for the end of the run are not lost to a click.
    assert_eq!(play(None, Some(&s), true), Play::Nothing);
    wait(&mut s, |s| !s.running());
    assert_eq!(play(None, Some(&s), false), Play::Next);
    let mut opening = Opening::new(libraries());
    assert_eq!(play(Some(&opening), Some(&s), false), Play::Nothing);
    opening.stop();
    assert_eq!(play(Some(&opening), Some(&s), false), Play::Next);
}

#[test]
fn a_halted_chip_stays_paused_when_it_is_asked_to_run() {
    let mut s = bench();
    s.take(mcu_row(MCU_HALTED, "the chip stopped"));
    s.toggle();
    assert!(s.paused);
    end(&mut s);
}

#[test]
fn a_step_of_a_waiting_run_is_shown_at_once() {
    let mut s = Session::start(libraries()).unwrap();
    wait(&mut s, |s| s.live.sequence > 0);
    let going = Stands::of(&s);
    wait(&mut s, |s| s.ticks() > 72_000);
    assert!(
        Stands::of(&s) == going,
        "a running run is drawn in its own time"
    );
    s.toggle();
    wait(&mut s, |s| s.paused);
    let waiting = Stands::of(&s);
    let before = s.ticks();
    s.advance(1);
    wait(&mut s, |s| s.ticks() > before);
    assert!(Stands::of(&s) != waiting);
    end(&mut s);
}

/// An ended run of the bench with walls in every cell of 2 m round the robot,
/// and a path across it.
fn mapped() -> Session {
    let mut s = bench();
    end(&mut s);
    let [x, y, _] = [1.0, 1.0, 0.0];
    s.live.pose = [x, y, 0.0];
    s.map.head.width = 40;
    s.map.head.height = 40;
    s.map.head.cell = 0.05;
    s.map.head.fitted = 1;
    s.map.head.pose_valid = 1;
    s.map.head.x = x;
    s.map.head.y = y;
    s.map.grid = vec![1; 1600];
    s.map.path = (0..=40).map(|i| [f64::from(i) * 0.05, y]).collect();
    s.parts.robot_map = true;
    s
}

/// From above over a mesh the robot's own map is drawn flat over the picture:
/// none of it lies on the robot.
#[test]
fn the_robots_map_is_not_drawn_over_the_robot() {
    use crate::drawing::{scene, Ink, Surface};
    use crate::geometry::Drawn;
    use crate::scene_view::{Projection, SceneView};
    type P = (f64, f64);
    #[derive(Default)]
    struct Map(Vec<Vec<P>>);
    impl Surface for Map {
        fn line(&mut self, a: P, b: P, ink: Ink, _: f64) {
            if matches!(ink, Ink::Blue) {
                self.0.push(vec![a, b]);
            }
        }
        fn rect(&mut self, _: P, _: f64, _: f64, _: Ink) {}
        fn disc(&mut self, at: P, _: f64, ink: Ink) {
            if matches!(ink, Ink::Gold) {
                self.0.push(vec![at]);
            }
        }
        fn polygon(&mut self, points: &[P], ink: Ink) {
            if matches!(ink, Ink::Blue) {
                self.0.push(points.to_vec());
            }
        }
        fn text(&mut self, _: P, _: &str, _: f64, _: Ink, _: f64) {}
        fn width(&mut self, text: &str, size: f64) -> f64 {
            text.chars().count() as f64 * size * 0.55
        }
    }
    let s = mapped();
    let [x, y, _] = s.live.pose;
    let view = SceneView {
        robot: true,
        solid: true,
        trail: false,
        ..SceneView::default()
    };
    let mut drawn = Map::default();
    scene(&mut drawn, &s, view, 600., 400., true);
    assert!(drawn.0.len() > 40, "the map itself is there");
    let projection = Projection::new(&s, view, 600., 400.);
    let (centre_x, centre_y) = s.geometry.shell_centre(x, y, 0.);
    let centre = projection.at(centre_x, centre_y, 0.);
    let radius = s.geometry.radius * projection.z;
    for shape in &drawn.0 {
        let span = |of: fn(&P) -> f64| {
            let values = shape.iter().map(of);
            (
                values.clone().fold(f64::MAX, f64::min),
                values.fold(f64::MIN, f64::max),
            )
        };
        let ((left, right), (top, bottom)) = (span(|p| p.0), span(|p| p.1));
        let near = (centre.0.clamp(left, right), centre.1.clamp(top, bottom));
        let distance = (near.0 - centre.0).hypot(near.1 - centre.1);
        assert!(distance > radius / 2., "drawn over the robot: {shape:?}");
    }
}

/// The figures of the robot's map are written once in a drawing, beside the
/// inset of a scene that has one, and not where a view has them elsewhere.
#[test]
fn the_maps_figures_are_written_once_and_clear_of_the_inset() {
    use crate::drawing::{compare, inset, scene, Ink, Surface};
    use crate::scene_view::SceneView;
    type P = (f64, f64);
    struct Texts(Vec<(P, String)>);
    impl Surface for Texts {
        fn line(&mut self, _: P, _: P, _: Ink, _: f64) {}
        fn rect(&mut self, _: P, _: f64, _: f64, _: Ink) {}
        fn disc(&mut self, _: P, _: f64, _: Ink) {}
        fn polygon(&mut self, _: &[P], _: Ink) {}
        fn text(&mut self, at: P, text: &str, _: f64, _: Ink, _: f64) {
            self.0.push((at, text.to_owned()));
        }
        fn width(&mut self, text: &str, size: f64) -> f64 {
            text.chars().count() as f64 * size * 0.55
        }
    }
    let s = mapped();
    let summary = s.map_window_summary(false);
    let (w, h) = (900., 600.);
    let written = |draw: &dyn Fn(&mut Texts)| {
        let mut drawn = Texts(Vec::new());
        draw(&mut drawn);
        let at = drawn.0.iter().filter(|t| t.1 == summary).map(|t| t.0);
        at.collect::<Vec<_>>()
    };
    let view = |map, robot, map_summary| SceneView {
        map,
        robot,
        map_summary,
        ..SceneView::default()
    };
    for (map, robot) in [(0, true), (1, false), (2, false)] {
        let at = written(&|p| scene(p, &s, view(map, robot, true), w, h, false));
        assert_eq!(at.len(), 1, "map mode {map}");
        if map == 0 {
            let (left, _, width, _) = inset(&s, view(map, robot, true), w, h).unwrap();
            assert!(at[0].0 > left + width, "under the inset: {at:?}");
        }
        let none = written(&|p| scene(p, &s, view(map, robot, false), w, h, false));
        assert!(none.is_empty(), "map mode {map}");
    }
    assert!(written(&|p| scene(p, &s, view(0, false, true), w, h, false)).is_empty());
    // The comparison has them in its heading, not in its panes.
    for pane in [1, 2] {
        assert!(
            written(&|p| compare(p, &s, pane, w, h)).is_empty(),
            "{pane}"
        );
    }
}

/// The names of rooms that lie close together in a small drawing do not cover
/// each other; a large one has them all.
#[test]
fn room_names_do_not_cover_each_other() {
    use crate::drawing::{scene, Ink, Surface};
    use crate::scene::Room;
    use crate::scene_view::SceneView;
    type P = (f64, f64);
    struct Names(Vec<P>);
    impl Surface for Names {
        fn line(&mut self, _: P, _: P, _: Ink, _: f64) {}
        fn rect(&mut self, _: P, _: f64, _: f64, _: Ink) {}
        fn disc(&mut self, _: P, _: f64, _: Ink) {}
        fn polygon(&mut self, _: &[P], _: Ink) {}
        fn text(&mut self, at: P, text: &str, _: f64, _: Ink, _: f64) {
            if text.starts_with("Room") {
                self.0.push(at);
            }
        }
        fn width(&mut self, _: &str, _: f64) -> f64 {
            40.
        }
    }
    let mut s = bench();
    end(&mut s);
    let (w, h) = s.scene.extent();
    s.scene.dock = None;
    s.scene.segments = Some(
        (0..9)
            .map(|i| Room {
                name: format!("Room {i}"),
                x: w * (0.2 + 0.3 * f64::from(i % 3)),
                y: h * (0.2 + 0.3 * f64::from(i / 3)),
            })
            .collect(),
    );
    let written = |s: &Session, w, h| {
        let mut names = Names(Vec::new());
        scene(&mut names, s, SceneView::default(), w, h, false);
        names.0
    };
    assert_eq!(written(&s, 1200., 900.).len(), 9);
    s.scene.dock = Some(vec![w * 0.5, h * 0.5]);
    assert_eq!(written(&s, 1200., 900.).len(), 8, "a name under the dock's");
    let few = written(&s, 150., 110.);
    assert!(!few.is_empty() && few.len() < 9, "{few:?}");
    for (i, a) in few.iter().enumerate() {
        for b in &few[..i] {
            assert!((a.0 - b.0).abs() >= 54. || (a.1 - b.1).abs() >= 21.);
        }
    }
}

/// Turns belong to the isometric view; from above the scene lies as drawn.
#[test]
fn the_view_from_above_is_not_turned() {
    use crate::scene_view::{Projection, SceneView};
    let s = mapped();
    let angle = |iso, turned| {
        let view = SceneView {
            iso,
            angle: turned,
            ..SceneView::default()
        };
        Projection::new(&s, view, 600., 400.).angle
    };
    assert_eq!(angle(false, 1.5), 0.);
    assert!((angle(true, 1.5) - angle(true, 0.) - 1.5).abs() < 1e-9);
    assert!(SceneView::opening().iso);
}

/// What a drawing wrote, and the ends of its blue lines.
#[derive(Default)]
struct Written {
    texts: Vec<((f64, f64), String)>,
    path: Vec<((f64, f64), (f64, f64))>,
}

impl crate::drawing::Surface for Written {
    fn line(&mut self, a: (f64, f64), b: (f64, f64), ink: crate::drawing::Ink, _: f64) {
        if matches!(ink, crate::drawing::Ink::Blue) {
            self.path.push((a, b));
        }
    }
    fn rect(&mut self, _: (f64, f64), _: f64, _: f64, _: crate::drawing::Ink) {}
    fn disc(&mut self, _: (f64, f64), _: f64, _: crate::drawing::Ink) {}
    fn polygon(&mut self, _: &[(f64, f64)], _: crate::drawing::Ink) {}
    fn text(&mut self, at: (f64, f64), text: &str, _: f64, _: crate::drawing::Ink, _: f64) {
        self.texts.push((at, text.to_owned()));
    }
    fn width(&mut self, text: &str, size: f64) -> f64 {
        text.chars().count() as f64 * size * 0.55
    }
}

#[test]
fn the_comparison_turns_the_robots_own_map_at_the_scale_of_the_others() {
    let mut s = mapped();
    s.map.head.angle = std::f64::consts::FRAC_PI_2;
    let drawn = |pane| {
        let mut written = Written::default();
        crate::drawing::compare(&mut written, &s, pane, 400., 300.);
        let ((ax, ay), (bx, by)) = written.path[0];
        (bx - ax, by - ay)
    };
    let (own, over) = (drawn(1), drawn(2));
    assert!((own.0 - over.0).abs() < 1e-6 && (own.1 - over.1).abs() < 1e-6);
    assert!(own.0.abs() < 1e-6, "not turned: {own:?}");
}

#[test]
fn the_comparisons_legend_names_every_mark() {
    use crate::strings as s;
    let legend = |session: &Session, w| {
        let mut written = Written::default();
        crate::drawing::compare_legend(&mut written, session, w, 60.);
        written.texts
    };
    let mut session = mapped();
    let words =
        |texts: &[((f64, f64), String)]| texts.iter().map(|t| t.1.clone()).collect::<Vec<_>>();
    let four = [
        s::map_true_path(),
        s::map_believed_path(),
        s::map_walls(),
        s::map_free_space(),
    ];
    assert_eq!(words(&legend(&session, 900.)), four);
    session.map.labels = vec![Default::default()];
    assert_eq!(words(&legend(&session, 900.))[4], s::map_rooms());
    // A narrow drawing has them on more lines, none past its edge.
    assert!(legend(&session, 260.).iter().all(|t| t.0 .0 < 260.));
}

#[test]
fn the_inset_has_the_maps_figures_and_folds_to_its_title() {
    use crate::drawing::{inset, scene};
    use crate::scene_view::SceneView;
    let s = mapped();
    let written = |view: SceneView| {
        let mut written = Written::default();
        scene(&mut written, &s, view, 900., 600., false);
        written.texts.into_iter().map(|t| t.1).collect::<Vec<_>>()
    };
    let open = SceneView::default();
    let folded = SceneView {
        map_collapsed: true,
        ..open
    };
    assert!(written(open).contains(&s.map_line()));
    assert!(!written(folded).contains(&s.map_line()));
    assert!(written(folded).contains(&crate::strings::map_title()));
    let height = |view| inset(&s, view, 900., 600.).unwrap().3;
    assert!(height(folded) < 40. && height(open) > 100.);
}

/// The robot's rooms tint the floor in the pictures drawn with depth.
#[test]
fn the_robots_rooms_tint_the_floor_under_the_trail() {
    use crate::scene_overlay::triangles;
    use crate::scene_view::{Projection, SceneView};
    let mut s = mapped();
    s.map.set_rooms(vec![1; 1600]);
    for iso in [false, true] {
        let view = SceneView {
            robot: true,
            iso,
            ..SceneView::default()
        };
        let mut drawn = Vec::new();
        triangles(
            &s,
            view,
            &Projection::new(&s, view, 600., 400.),
            false,
            &mut drawn,
        );
        let tints: Vec<_> = drawn.iter().filter(|v| v.colour[3] < 255).collect();
        // A quad per row of the room, not per cell.
        assert_eq!(tints.len(), 40 * 6, "iso {iso}");
        assert!(tints.iter().all(|v| v.at[2] < 0.018));
    }
}

/// Put transfers into the session as the run's pin rows would.
fn feed(s: &mut Session, rows: &[(u64, usize, u64, u64)]) {
    for &(tick, source, value, reply) in rows {
        let channel = crate::channels::Source::try_from(source).expect("a channel");
        s.transfers.counts[source] += 1;
        s.transfers
            .keep(crate::transfers::Event(tick, channel, value, reply));
    }
}

#[test]
fn the_analyzer_lists_every_channel_apart_and_reads_mosi_and_miso() {
    let mut s = bench();
    feed(
        &mut s,
        &[(10, 4, 0x80, 0xD1), (20, 1, 65, 0), (30, 9, 1, 0)],
    );
    let lanes = s.lanes(u64::MAX, 0.02, true, true);
    let names: Vec<_> = lanes.iter().map(|l| l.name.clone()).collect();
    assert_eq!(
        names.len(),
        10,
        "no Linux runs beside the MCU alone: {names:?}"
    );
    assert_eq!(&names[3..5], ["SPI2 MOSI", "SPI2 MISO"]);
    assert_eq!(lanes[3].value, Some(0x80));
    assert_eq!(lanes[4].value, Some(0xD1));
    assert_eq!(lanes[9].value, Some(1));

    let miso = s.bytes(u64::MAX, Some(4), true, true);
    assert_eq!((miso.shown, miso.total), (1, 1));
    assert!(miso.rows.contains("80     D1"), "{}", miso.rows);
    let all = s.bytes(u64::MAX, None, true, true);
    assert_eq!((all.shown, all.total), (3, 3));
    let rows: Vec<_> = all.rows.lines().collect();
    assert!(rows[0].contains("Bumper") && rows[2].contains("SPI2"));
    end(&mut s);
}

#[test]
fn a_lane_holds_no_more_marks_than_a_window_has_pixels() {
    let mut s = bench();
    let rows: Vec<_> = (0..100_000)
        .map(|n| (n * (HZ as u64 / 1000), 2, n & 0xFF, 0))
        .collect();
    feed(&mut s, &rows);
    let lanes = s.lanes(u64::MAX, 100., true, false);
    let marks = &lanes[1].markers;
    assert!(marks.len() > 100 && marks.len() <= 2001, "{}", marks.len());
    assert!(marks[0].0 > marks[1].0, "newest first");
    let table = s.bytes(u64::MAX, Some(1), true, false);
    assert_eq!((table.shown, table.total), (100_000, 100_000));
    assert_eq!(table.rows.lines().count(), 300);
    end(&mut s);
}

#[test]
fn the_cursor_steps_by_windows_and_returns_to_the_newest() {
    let mut s = bench();
    let ms = HZ as u64 / 1000;
    feed(&mut s, &[(ms, 1, 1, 0), (100 * ms, 1, 2, 0)]);
    let back = s.step_review(u64::MAX, 0.02, false);
    assert_eq!(back, 80 * ms);
    assert_eq!(s.step_review(back, 0.02, true), u64::MAX);
    assert_eq!(s.review_position(u64::MAX), 1.);
    end(&mut s);
}

#[test]
fn every_channel_has_its_count_and_a_peripheral_its_detail() {
    use crate::channels::Row;
    let mut s = bench();
    feed(&mut s, &[(10, 2, 7, 0), (20, 3, 8, 0), (30, 5, 1, 0)]);
    let rows = Row::all();
    let counts = s.peripheral_counts();
    let count = |name: &str| {
        let at = rows
            .iter()
            .position(|row| row.name(&s.board).as_deref() == Some(name))
            .unwrap();
        counts[at].clone()
    };
    assert_eq!(count("USART2 TX"), "1 B");
    assert_eq!(count("USART1 TX"), "0 B");
    assert_eq!(count("UART0 TX"), s::sensor_value_no_signal());
    let usart2 = Row::Peripheral(1);
    let detail = s.peripheral_detail(usart2);
    assert!(
        detail.contains(&("TX · CH7".into(), "1 B".into())),
        "{detail:?}"
    );
    let latest = s.latest_transfers(usart2);
    assert!(latest.lines().next().unwrap().contains("USART2 RX"));
    assert_eq!(s.latest_transfers(Row::Channel(0)), s::mcu_latest_waiting());
    let card: Vec<_> = s.processor().into_iter().map(|row| row.0).collect();
    assert_eq!(card[..3], [s::mcu_engine(), s::mcu_clock(), s::mcu_tick()]);
    assert_eq!(card.len(), crate::channels::data().cpu.len());
    end(&mut s);
}

/// Speed and Step follow what the session says it can do, not what kind of
/// screen it is.
#[test]
fn speed_and_step_are_what_the_session_can_do() {
    let mut libraries = Session::start(libraries()).unwrap();
    assert!(libraries.controls.pace && libraries.controls.step);
    let mut board = Session::start(in_room(Settings {
        linux_library: true,
        nav: built("s50_ap_registers"),
        mcu: built("s50_mcu_registers"),
        ..Settings::default()
    }))
    .unwrap();
    assert!(!board.controls.pace && !board.controls.step);
    board.set_speed(4);
    board.advance(1);
    assert!((board.speed - 1.).abs() < 1e-9 && !board.paused);
    end(&mut board);
    assert_eq!(board.error, "");
    end(&mut libraries);
}

/// The station's model stands where the scene's `dock` puts it, turned the same
/// way, in the isometric view alone, and its marker goes once it is drawn.
#[test]
fn a_scenes_station_is_drawn_in_the_isometric_view() {
    use crate::robot_model::{shared, station_drawn, Vec3};
    let mut s = bench();
    end(&mut s);
    // By its file: a build tree elsewhere has no built-in robots beside it.
    s.config.robot = repository("robots/s50/robot.sdf").display().to_string();
    s.scene.dock = Some(vec![2., 3., std::f64::consts::FRAC_PI_2]);
    s.scene.dock_file = Some(repository("robots/s50/dock.sdf").display().to_string());
    let (file, _) = s.station().unwrap();
    assert!(!station_drawn(&s, true), "before the model is read");
    let begun = Instant::now();
    let model = loop {
        if let Some(model) = shared(s.config.robot_value(), Some(&file)) {
            break model.unwrap();
        }
        assert!(begun.elapsed() < Duration::from_secs(60));
        thread::sleep(Duration::from_millis(10));
    };
    assert!(station_drawn(&s, true) && !station_drawn(&s, false));
    let placed = model.in_scene(&s, true).unwrap()[12].unwrap();
    // 100 mm ahead of its origin, into the room.
    let ahead = placed.transform_point3(Vec3::new(100., 0., 0.));
    assert!(ahead.distance(Vec3::new(2., 3.1, 0.)) < 1e-5, "{ahead}");
    assert!(
        model.in_scene(&s, false).unwrap()[12].is_none(),
        "from above"
    );

    s.scene.dock_file = None;
    assert!(
        model.in_scene(&s, true).unwrap()[12].is_none(),
        "a marker only"
    );
    assert!(!station_drawn(&s, true));
}

#[test]
fn a_silent_firmware_is_said_to_have_printed_nothing() {
    // Before the first poll, so nothing has been taken.
    let mut s = Session::start(libraries()).unwrap();
    assert_eq!(s.console(true), crate::strings::console_firmware_silent());
    end(&mut s);
}

/// Keeps the words a drawing writes.
#[derive(Default)]
struct Words(String);
impl crate::drawing::Surface for Words {
    fn line(&mut self, _: (f64, f64), _: (f64, f64), _: Ink, _: f64) {}
    fn rect(&mut self, _: (f64, f64), _: f64, _: f64, _: Ink) {}
    fn disc(&mut self, _: (f64, f64), _: f64, _: Ink) {}
    fn polygon(&mut self, _: &[(f64, f64)], _: Ink) {}
    fn text(&mut self, _: (f64, f64), text: &str, _: f64, _: Ink, _: f64) {
        self.0 += text;
        self.0.push('\n');
    }
    fn width(&mut self, _: &str, _: f64) -> f64 {
        0.
    }
}

/// Everything the MCU's page, the tiles and the status bar say.
fn said(s: &Session) -> String {
    let mut words = Words::default();
    crate::drawing::wiring(&mut words, s, 1200., 600., crate::channels::Row::at(0));
    let mut all = words.0;
    all += &s.clock_line();
    let titles = crate::readouts::tile_titles(s.board.get("imu"), s.geometry.lidar.is_some());
    for (title, tile) in titles.iter().zip(s.tiles()) {
        all += &format!("\n{title} {} {}", tile.shown(), tile.note);
    }
    for (key, value) in s.processor() {
        all += &format!("\n{key} {value}");
    }
    for name in s.row_names().into_iter().flatten() {
        all += &format!("\n{name}");
    }
    for row in crate::channels::Row::all() {
        for (key, value) in s.peripheral_detail(row) {
            all += &format!("\n{key} {value}");
        }
    }
    all
}

#[test]
fn a_board_with_no_described_wiring_is_told_by_its_parts() {
    let cfg = Settings {
        robot: "xiaomi_mijia_g1_mjstg1".into(),
        ..libraries()
    };
    let mut s = Session::start(cfg).unwrap();
    wait(&mut s, |s| s.live.sequence > 0);
    let all = said(&s);
    for name in [
        "USART", "UART", "SPI", "TIM", "EXTI", "GPIO", "DMA", "PE9", "CH6", "Bosch", "MHz", "LiDAR",
    ] {
        assert!(!all.contains(name), "{name} in:\n{all}");
    }
    assert!(all.contains("IMU") && all.contains("Motors"), "{all}");
    end(&mut s);
}

#[test]
fn a_described_board_is_told_by_its_names() {
    let mut s = bench();
    wait(&mut s, Session::has_registers);
    let all = said(&s);
    for name in [
        "USART2 · DMA",
        "SPI2 MOSI",
        "TIM2 · TIM3",
        "EXTI · GPIO",
        "PE9 · Left",
        "RX · CH6",
        "EXTI15 · DRDY",
        "UART0 TX",
        "Bosch IMU",
        "72 MHz",
        "IMU · SPI2",
    ] {
        assert!(all.contains(name), "{name} not in:\n{all}");
    }
    end(&mut s);
}

#[test]
fn a_run_that_has_not_begun_has_no_time_to_miss() {
    let run = Session::start(libraries()).unwrap();
    let line = run.status_line();
    let none = crate::strings::sensor_value_no_signal();
    assert!(!line.contains(&none), "{line}");
    assert!(!line.contains("T+"), "{line}");
}
