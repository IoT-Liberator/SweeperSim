// SPDX-License-Identifier: Apache-2.0
//! State machine, admission and configuration checks against a fake backend
//! owner that advances virtual time in 1 ms ticks.

use super::handle::{stop_report, Command, Handle, HandleParts, Launch, OwnerExit, Plan, Shared};
use super::*;
use std::{
    num::{NonZeroU32, NonZeroU64},
    sync::mpsc,
    thread::JoinHandle,
    time::{Duration, Instant},
};

struct Fake {
    fail: bool,
    panic: bool,
}

fn fake_owner(shared: &Shared, mailbox: mpsc::Receiver<Command>, launch: Launch, fail: bool, panic: bool) {
    if fail {
        return shared.fail("fake", "cannot load".into(), native::clock(0));
    }
    // Inputs admitted before start land at time zero.
    for (id, _) in launch.injections {
        let at = Stamp { time: VirtualTime(0), order: 0 };
        shared.injection(id, InjectionStatus::Applied { at, effects: Vec::new() });
    }
    shared.loaded(native::clock(0));
    let (mut ms, mut target, mut running) = (0u64, None, false);
    loop {
        let command = if running {
            match mailbox.try_recv() {
                Ok(command) => Some(command),
                Err(mpsc::TryRecvError::Empty) => None,
                Err(mpsc::TryRecvError::Disconnected) => return,
            }
        } else {
            match mailbox.recv() {
                Ok(command) => Some(command),
                Err(_) => return,
            }
        };
        if let Some(command) = command {
            match command {
                Command::Run { .. } if panic => panic!("backend bug"),
                Command::Run { deadline } => {
                    target = deadline.map(|d| d.0.div_ceil(MS));
                    running = true;
                }
                Command::Pause(cause) => {
                    running = false;
                    shared.land(SessionState::Paused, stop_report(StopReason::Paused(cause), native::clock(ms)), StampTiming::Exact);
                }
                Command::Stop => {
                    shared.land(SessionState::Stopped, stop_report(StopReason::Stopped, native::clock(ms)), StampTiming::Exact);
                    return;
                }
                Command::Step { count } => {
                    ms += u64::from(count.get());
                    let mut report = stop_report(StopReason::StepCompleted, native::clock(ms));
                    report.completed_steps = count.get();
                    shared.land(SessionState::Paused, report, StampTiming::Exact);
                }
                Command::Inject { id, .. } => {
                    let at = Stamp { time: VirtualTime(ms * MS), order: 0 };
                    shared.injection(id, InjectionStatus::Applied { at, effects: Vec::new() });
                }
                Command::SetPace(_) | Command::Trace(_) | Command::Inspect { .. } => {}
            }
            continue;
        }
        if target == Some(ms) {
            running = false;
            shared.land(SessionState::Paused, stop_report(StopReason::Deadline, native::clock(ms)), StampTiming::Exact);
            continue;
        }
        ms += 1;
        shared.set_clock(native::clock(ms));
        std::thread::sleep(Duration::from_micros(200));
    }
}

impl Plan for Fake {
    fn launch(&self, shared: Arc<Shared>, mailbox: mpsc::Receiver<Command>, launch: Launch) -> std::io::Result<JoinHandle<()>> {
        let (fail, panic) = (self.fail, self.panic);
        std::thread::Builder::new().spawn(move || {
            let _exit = OwnerExit { shared: &shared, backend: "fake" };
            fake_owner(&shared, mailbox, launch, fail, panic);
        })
    }
}

fn config(end: Option<u64>) -> SessionConfig {
    SessionConfig {
        robot: robot_model(),
        scene: SceneConfig { asset: "unused".into(), start: StartPose::Dock },
        slots: BTreeMap::new(),
        seed: 0,
        pace: Pace::Maximum,
        coupling: Coupling::Parallel,
        recording: RecordingConfig { max_trace_bytes: NonZeroU64::new(1 << 20).unwrap(), signal_interval: None },
        end: end.map(|ms| VirtualTime(ms * MS)),
    }
}

fn handle(capabilities: Capabilities, end: Option<u64>, fail: bool) -> Handle {
    handle_with(capabilities, end, Fake { fail, panic: false })
}

fn handle_with(capabilities: Capabilities, end: Option<u64>, fake: Fake) -> Handle {
    Handle::new(HandleParts {
        id: SessionId::from_serial(7).unwrap(),
        role: SessionRole::Independent,
        mode: RunMode::Native,
        config: config(end),
        capabilities,
        plan: Box::new(fake),
        initial: native::clock(0),
        start: Pose { position_m: [0.0; 3], rpy_rad: [0.0; 3] },
        legacy: None,
        processors: crate::robot::resolve_value("roborock_s50").unwrap().robot.processors,
    })
}

fn key(generation: u64) -> SessionKey {
    SessionKey { id: SessionId::from_serial(7).unwrap(), generation: Generation(generation) }
}

fn finish(session: &Handle, ticket: RunTicket) -> StopReport {
    let begun = Instant::now();
    loop {
        match session.poll_run(ticket).unwrap() {
            RunProgress::Complete(report) => return report,
            RunProgress::Running(_) => {
                assert!(begun.elapsed() < Duration::from_secs(10), "run did not finish");
                std::thread::sleep(Duration::from_millis(1));
            }
        }
    }
}

fn until(ms: u64) -> RunUntil {
    RunUntil { deadline: Some(VirtualTime(ms * MS)), ..RunUntil::default() }
}

#[test]
fn lifecycle_follows_the_contract() {
    let session = handle(native_capabilities(), Some(1000), false);
    let k = key(0);
    assert_eq!(session.info().unwrap().state, SessionState::Created);
    assert!(matches!(session.run_until(k, until(5)), Err(SessionError::InvalidState { .. })));
    let info = session.start(k).unwrap();
    assert_eq!((info.state, info.clock.committed), (SessionState::Paused, VirtualTime(0)));
    assert!(matches!(session.start(k), Err(SessionError::InvalidState { .. })));

    let ticket = session.run_until(k, until(5)).unwrap();
    let report = finish(&session, ticket);
    assert_eq!((report.reason, report.clock.committed), (StopReason::Deadline, VirtualTime(5 * MS)));
    assert_eq!(session.info().unwrap().state, SessionState::Paused);

    // A deadline at the current time completes without running.
    let now = session.run_until(k, until(5)).unwrap();
    assert_eq!(finish(&session, now).reason, StopReason::Deadline);
    assert!(matches!(session.run_until(k, until(4)), Err(SessionError::InvalidArgument { .. })));
    assert!(matches!(session.run_until(k, until(2000)), Err(SessionError::InvalidArgument { .. })));

    let open = session.resume(k).unwrap();
    assert_eq!(session.info().unwrap().state, SessionState::Running);
    let paused = session.pause(k, PauseCause::Requested).unwrap();
    assert_eq!(paused.reason, StopReason::Paused(PauseCause::Requested));
    assert_eq!(finish(&session, open), paused);
    // Pausing a paused session reports the frontier it holds.
    assert_eq!(session.pause(k, PauseCause::WallLimit).unwrap().clock, paused.clock);

    let step = session.step(k, StepUnit::NativeTick, NonZeroU32::new(3).unwrap()).unwrap();
    assert_eq!((step.reason, step.completed_steps), (StopReason::StepCompleted, 3));
    assert_eq!(step.clock.committed.0, paused.clock.committed.0 + 3 * MS);

    let stopped = session.stop(k).unwrap();
    assert_eq!(stopped.reason, StopReason::Stopped);
    assert_eq!(session.stop(k).unwrap(), stopped);
    assert!(matches!(session.resume(k), Err(SessionError::InvalidState { .. })));
    assert!(matches!(session.run_until(key(1), until(9)), Err(SessionError::InvalidState { .. })));
}

#[test]
fn reset_starts_a_new_generation_and_retires_old_keys() {
    let session = handle(native_capabilities(), None, false);
    session.start(key(0)).unwrap();
    let ticket = session.run_until(key(0), until(3)).unwrap();
    finish(&session, ticket);
    let events = |k| {
        let query = EventQuery {
            since: None,
            from: None,
            before: None,
            around: None,
            filter: EventFilter::default(),
            limit: std::num::NonZeroUsize::new(100).unwrap(),
            max_bytes: std::num::NonZeroUsize::new(1 << 20).unwrap(),
        };
        session.events(k, query)
    };
    assert!(!events(key(0)).unwrap().items.is_empty());
    let info = session.reset(key(0), None).unwrap();
    assert_eq!((info.key, info.state, info.clock.committed), (key(1), SessionState::Paused, VirtualTime(0)));
    assert!(matches!(session.resume(key(0)), Err(SessionError::InvalidState { .. })));
    assert!(matches!(session.poll_run(ticket), Err(SessionError::InvalidState { .. })));
    // The new generation's stream starts empty except for its own load.
    let page = events(key(1)).unwrap();
    assert_eq!(page.items.len(), 1);
    assert_eq!(page.items[0].event, Event::State(SessionState::Paused));
}

#[test]
fn inputs_admitted_before_a_reset_do_not_reach_the_new_generation() {
    let session = handle(native_capabilities(), None, false);
    let press = Injection { when: Landing::At(VirtualTime(5 * MS)), input: Input::Button { id: "start".into(), hold: VirtualDuration(MS) } };
    let old = session.inject(key(0), press.clone()).unwrap();
    session.reset(key(0), None).unwrap();
    assert!(matches!(session.poll_injection(old), Err(SessionError::InvalidState { .. })));
    session.start(key(1)).unwrap();
    let leaked = InjectionTicket { session: key(1), id: old.id };
    assert!(matches!(session.poll_injection(leaked), Err(SessionError::InvalidArgument { .. })));
    // A stopped, never started session cancels its inputs for good too.
    let session = handle(native_capabilities(), None, false);
    let ticket = session.inject(key(0), press).unwrap();
    session.stop(key(0)).unwrap();
    assert!(matches!(session.poll_injection(ticket).unwrap(), InjectionStatus::Cancelled { .. }));
    let restarted = session.reset(key(0), None).unwrap();
    assert_eq!(restarted.state, SessionState::Paused);
    let leaked = InjectionTicket { session: key(1), id: ticket.id };
    assert!(session.poll_injection(leaked).is_err());
}

#[test]
fn a_backend_that_cannot_load_fails_the_start() {
    let session = handle(native_capabilities(), None, true);
    match session.start(key(0)) {
        Err(SessionError::BackendFailure { backend, .. }) => assert_eq!(backend, "fake"),
        other => panic!("expected a backend failure, got {other:?}"),
    }
    assert_eq!(session.info().unwrap().state, SessionState::Failed);
}

#[test]
fn a_panicking_backend_fails_the_session_instead_of_hanging_it() {
    let session = handle_with(native_capabilities(), None, Fake { fail: false, panic: true });
    session.start(key(0)).unwrap();
    let ticket = session.run_until(key(0), until(5)).unwrap();
    let report = finish(&session, ticket);
    assert!(matches!(report.reason, StopReason::Failed(SessionError::BackendFailure { .. })), "{report:?}");
    assert_eq!(session.info().unwrap().state, SessionState::Failed);
    // Repeated stop reports the failure; nothing waits forever.
    assert_eq!(session.stop(key(0)).unwrap(), report);
}

#[test]
fn emulated_admission_matches_what_the_board_can_do() {
    let session = handle(emulated_capabilities(), Some(60_000), false);
    let k = key(0);
    let press = |when| Injection { when, input: Input::Button { id: "start".into(), hold: VirtualDuration(250 * MS) } };
    // Before load: only the board's own scheduled press.
    assert!(session.inject(k, press(Landing::At(VirtualTime(120_000 * MS)))).is_err(), "past the end");
    let session = handle(emulated_capabilities(), Some(300_000), false);
    assert!(session.inject(k, press(Landing::At(VirtualTime(120_000 * MS)))).is_ok());
    assert!(matches!(session.inject(k, press(Landing::At(VirtualTime(30_000 * MS)))), Err(SessionError::Unsupported { .. })));
    assert!(matches!(session.inject(k, press(Landing::NextBoundary)), Err(SessionError::Unsupported { .. })));
    let unknown = Injection { when: Landing::NextBoundary, input: Input::Button { id: "power".into(), hold: VirtualDuration(MS) } };
    assert!(matches!(session.inject(k, unknown), Err(SessionError::InvalidArgument { .. })));
    session.start(k).unwrap();
    let ticket = session.inject(k, press(Landing::NextBoundary)).unwrap();
    let begun = Instant::now();
    while session.poll_injection(ticket).unwrap() == InjectionStatus::Pending {
        assert!(begun.elapsed() < Duration::from_secs(5));
        std::thread::sleep(Duration::from_millis(1));
    }
    let bus = |channel: &str| Injection {
        when: Landing::NextBoundary,
        input: Input::Bus { channel: ChannelId(channel.into()), bytes: b"\n".to_vec(), spacing: None },
    };
    assert!(session.inject(k, bus("ap.uart0.rx")).is_ok());
    assert!(matches!(session.inject(k, bus("mcu.usart2.rx")), Err(SessionError::Unsupported { .. })));
    // Only the configured end is a deadline; no stepping, no pace changes.
    assert!(matches!(session.run_until(k, until(1000)), Err(SessionError::Unsupported { .. })));
    assert!(matches!(session.step(k, StepUnit::SyncBoundary, NonZeroU32::MIN), Err(SessionError::Unsupported { .. })));
    assert!(matches!(session.set_pace(k, Pace::RealTime), Err(SessionError::Unsupported { .. })));
    let factor = Pace::Factor(NonZeroU64::new(2000).unwrap());
    assert!(matches!(session.set_pace(k, factor), Err(SessionError::Unsupported { .. })));
    assert!(matches!(session.reset(k, None), Err(SessionError::Unsupported { .. })));
    let conditional = RunUntil {
        deadline: None,
        conditions: vec![Trigger { condition: Condition::Fault(None), occurrence: NonZeroU64::MIN }],
        stop_on_faults: Vec::new(),
    };
    assert!(matches!(session.run_until(k, conditional), Err(SessionError::Unsupported { .. })));
    assert!(matches!(session.cpu_state(k, &SlotId("mcu".into())), Err(SessionError::Unsupported { .. })));
    let ticket = session.run_until(k, until(300_000)).unwrap();
    assert!(matches!(session.poll_run(ticket).unwrap(), RunProgress::Running(_) | RunProgress::Complete(_)));
    session.stop(k).unwrap();
}

fn scene_file(tag: &str) -> PathBuf {
    let path = std::env::temp_dir().join(format!("sweepersim-host-test-{}-{tag}.scene", std::process::id()));
    std::fs::write(&path, "lidar 4 4 0.5 1 1 0 ................\n").unwrap();
    path
}

fn native_config(scene: &Path, library: &Path) -> SessionConfig {
    let mut config = config(Some(1000));
    config.scene.asset = scene.into();
    for slot in ["ap", "mcu"] {
        config.slots.insert(SlotId(slot.into()), SlotImage::NativeLibrary { path: library.into(), abi_version: 1 });
    }
    config
}

fn expect_error(host: &EngineHost, config: SessionConfig, unsupported: bool) {
    match host.create(SessionRole::Independent, CreateSession::Config(config)) {
        Err(SessionError::Unsupported { .. }) if unsupported => {}
        Err(SessionError::InvalidArgument { .. }) if !unsupported => {}
        Err(other) => panic!("unexpected error {other}"),
        Ok(_) => panic!("configuration accepted"),
    }
}

#[test]
fn configuration_is_validated_before_anything_loads() {
    let scene = scene_file("config");
    // Any existing file passes the existence check; nothing is loaded here.
    let library = scene.clone();
    let host = EngineHost::new(HostSettings::default());
    let session = host.create(SessionRole::Independent, CreateSession::Config(native_config(&scene, &library))).unwrap();
    let info = session.info().unwrap();
    assert_eq!((info.mode, info.state), (RunMode::Native, SessionState::Created));
    assert_eq!(info.capabilities.deadlines, DeadlineSupport::Any { resolution: VirtualDuration(MS) });

    let mut wrong_robot = native_config(&scene, &library);
    wrong_robot.robot.id = "xiaomi_mijia_g1_mjstg1".into();
    expect_error(&host, wrong_robot, true);
    let mut extra_slot = native_config(&scene, &library);
    extra_slot.slots.insert(SlotId("wifi".into()), SlotImage::NativeLibrary { path: library.clone(), abi_version: 1 });
    expect_error(&host, extra_slot, false);
    let mut mixed = native_config(&scene, &library);
    mixed.slots.insert(SlotId("ap".into()), SlotImage::Vendor { artifacts: ImageArtifacts::Raw(library.clone()) });
    expect_error(&host, mixed, true);
    let mut abi = native_config(&scene, &library);
    abi.slots.insert(SlotId("mcu".into()), SlotImage::NativeLibrary { path: library.clone(), abi_version: 2 });
    expect_error(&host, abi, true);
    let mut missing = native_config(&scene, &library);
    missing.scene.asset = "/nonexistent/scene.json".into();
    expect_error(&host, missing, false);
    let mut zero = native_config(&scene, &library);
    zero.end = Some(VirtualTime(0));
    expect_error(&host, zero, false);
    let mut odd = native_config(&scene, &library);
    odd.recording.signal_interval = Some(VirtualDuration(MS / 2));
    expect_error(&host, odd, false);

    let mut emulated = native_config(&scene, &library);
    emulated.slots.insert(SlotId("ap".into()), SlotImage::Vendor {
        artifacts: ImageArtifacts::BootDirectory { root: std::env::temp_dir(), kernel: None },
    });
    emulated.slots.insert(SlotId("mcu".into()), SlotImage::Vendor { artifacts: ImageArtifacts::Raw(library.clone()) });
    // No Unicorn on this host.
    expect_error(&host, emulated.clone(), false);
    // A Unicorn library but no worker process to run it: refused at create,
    // naming the path looked for.
    let no_worker = EngineHost::new(HostSettings {
        unicorn_library: Some(library.clone()),
        shim_dir: Some(std::env::temp_dir()),
        unicorn_worker: Some("/nonexistent/unicorn-worker".into()),
    });
    match no_worker.create(SessionRole::Independent, CreateSession::Config(emulated.clone())) {
        Err(error) => assert!(error.to_string().contains("/nonexistent/unicorn-worker"), "{error}"),
        Ok(_) => panic!("an emulated session started without its worker"),
    }
    // Any existing file stands in for the worker: the session is not run.
    let equipped = EngineHost::new(HostSettings {
        unicorn_library: Some(library.clone()),
        shim_dir: Some(std::env::temp_dir()),
        unicorn_worker: Some(library.clone()),
    });
    let session = equipped.create(SessionRole::Independent, CreateSession::Config(emulated.clone())).unwrap();
    assert_eq!(session.info().unwrap().mode, RunMode::VendorEmulated);
    // The AP speed is for an emulated AP; a native session refuses it.
    assert!(ApSpeed::parse("4").unwrap().is_default() && ApSpeed::default().to_string() == "4");
    let slower = || CreateOptions { ap_speed: ApSpeed::parse("1").unwrap(), ..CreateOptions::default() };
    assert!(equipped.create_with(SessionRole::Independent, CreateSession::Config(emulated.clone()), slower()).is_ok());
    match equipped.create_with(SessionRole::Independent, CreateSession::Config(native_config(&scene, &library)), slower()) {
        Err(SessionError::InvalidArgument { detail }) => assert!(detail.contains("AP speed"), "{detail}"),
        other => panic!("{:?}", other.map(|_| ())),
    }
    assert_eq!(session.info().unwrap().capabilities.deadlines, DeadlineSupport::ConfiguredEnd);
    // Creating an unstarted graph needs no image contents or worker launch.
    let node = SlotImage::ProcessorLibrary { path: library.clone(), abi_version: 1 };
    for (local_ap, local_mcu) in [(true, false), (false, true), (true, true)] {
        let mut graph = emulated.clone();
        if local_ap { graph.slots.insert(SlotId("ap".into()), node.clone()); }
        if local_mcu { graph.slots.insert(SlotId("mcu".into()), node.clone()); }
        let provider = if local_ap { &host } else { &equipped };
        let created = provider.create(SessionRole::Independent, CreateSession::Config(graph)).unwrap();
        let info = created.info().unwrap();
        assert_eq!(info.mode, RunMode::ProcessorGraph);
        assert_eq!(info.state, SessionState::Created);
        for (name, local) in [("ap", local_ap), ("mcu", local_mcu)] {
            let slot = &info.capabilities.slots[&SlotId(name.into())];
            assert_eq!(slot.execution, if local { Execution::Native } else { Execution::Emulated });
        }
    }
    let mut aggregate = native_config(&scene, &library);
    aggregate.slots.insert(SlotId("mcu".into()), node);
    expect_error(&host, aggregate, true);
    let mut powered = emulated.clone();
    powered.slots.insert(SlotId("ap".into()), SlotImage::ProcessorLibrary { path: library.clone(), abi_version: 2 });
    expect_error(&host, powered, true);

    let mut paced = emulated.clone();
    paced.pace = Pace::Factor(NonZeroU64::new(2000).unwrap());
    expect_error(&equipped, paced, true);
    let mut elf = emulated;
    elf.slots.insert(SlotId("mcu".into()), SlotImage::Custom { artifacts: ImageArtifacts::Elf(library.clone()) });
    expect_error(&equipped, elf, true);

    let mut moved = native_config(&scene, &library);
    moved.scene.start = StartPose::World(Pose { position_m: [1.5, 1.25, 0.0], rpy_rad: [0.0, 0.0, 0.5] });
    let session = host.create(SessionRole::Independent, CreateSession::Config(moved)).unwrap();
    let truth = session.observation(session.info().unwrap().key, ObservationRequest::default()).unwrap().truth.clone();
    assert_eq!(truth.pose.position_m, [1.5, 1.25, 0.0]);
    let _ = std::fs::remove_file(scene);
}

#[test]
fn the_registry_mints_fresh_ids_and_destroy_invalidates_handles() {
    let scene = scene_file("registry");
    let host = EngineHost::new(HostSettings::default());
    let create = |role| host.create(role, CreateSession::Config(native_config(&scene, &scene)));
    let first = create(SessionRole::Independent).unwrap();
    let app = create(SessionRole::Application).unwrap();
    assert!(matches!(create(SessionRole::Application), Err(SessionError::InvalidState { .. })));
    let (a, b) = (first.info().unwrap().key, app.info().unwrap().key);
    assert!(b.id.serial() > a.id.serial());
    assert_eq!(host.application_session().unwrap().unwrap().info().unwrap().key, b);
    assert_eq!(host.list().unwrap().len(), 2);
    host.destroy(b).unwrap();
    assert!(host.application_session().unwrap().is_none());
    assert!(matches!(app.stop(b), Err(SessionError::InvalidState { .. })));
    assert!(host.session(b.id).is_err());
    let third = create(SessionRole::Application).unwrap();
    assert!(third.info().unwrap().key.id.serial() > b.id.serial());
    assert!(matches!(host.create(SessionRole::Independent, CreateSession::Replay(ReplayRequest { record: "r".into(), until: None })), Err(SessionError::Unsupported { .. })));
    assert_eq!(host.catalog(&[]).unwrap()[0].model.id, robot_model().id);
    let _ = std::fs::remove_file(scene);
}

#[test]
fn the_process_model_reports_its_canonical_id_and_source() {
    let model = robot_model();
    assert_eq!((model.id.as_str(), model.sdf.to_str()), ("roborock_s50", Some("builtin:roborock_s50")));
    // An id in another spelling, and the same model as a file, name the process model.
    for (id, sdf) in [
        ("roborock_s50", "builtin:roborock_s50"),
        ("roborock_s50", concat!(env!("CARGO_MANIFEST_DIR"), "/../../robots/s50/robot.sdf")),
    ] {
        let asked = RobotModel { id: id.into(), sdf: sdf.into(), model_config: None };
        assert_eq!(check_robot(&asked), Ok(()), "{sdf}");
    }
    assert_eq!(select_robot("Roborock-S50").unwrap(), model);
    assert_eq!(select_robot(concat!(env!("CARGO_MANIFEST_DIR"), "/../../robots/s50/robot.sdf")).unwrap(), model);
}

#[test]
fn a_session_for_another_model_is_refused_naming_both() {
    for (id, sdf) in [
        ("roborock_s6_pure", "builtin:roborock_s6_pure"),
        ("roborock_s6_pure", concat!(env!("CARGO_MANIFEST_DIR"), "/../../robots/s6-pure/robot.sdf")),
    ] {
        let e = check_robot(&RobotModel { id: id.into(), sdf: sdf.into(), model_config: None }).unwrap_err();
        assert!(e.contains("roborock_s50") && e.contains("roborock_s6_pure") && e.contains("one robot model per process"), "{e}");
    }
    let e = select_robot("xiaomi-mijia-g1-mjstg1").unwrap_err();
    assert!(e.contains("roborock_s50") && e.contains("xiaomi_mijia_g1_mjstg1"), "{e}");
    // An id that does not belong to its file is not accepted either.
    let mixed = RobotModel { id: "roborock_s50".into(), sdf: "builtin:xiaomi_mijia_g1_mjstg1".into(), model_config: None };
    assert!(check_robot(&mixed).is_err());
    assert_eq!(robot_model().id, "roborock_s50");
}

/// The model of a process started with `SWEEPERSIM_ROBOT`: this test re-runs
/// itself as a child with the variable set (the variable is read once).
#[test]
fn the_environment_selects_the_process_model() {
    if let Ok(expect) = std::env::var("SWEEPERSIM_ROBOT_PROBE") {
        let (id, sdf) = expect.split_once('|').unwrap();
        let model = robot_model();
        assert_eq!((model.id.as_str(), model.sdf.to_str().unwrap()), (id, sdf));
        return;
    }
    let file = concat!(env!("CARGO_MANIFEST_DIR"), "/../../robots/s6-pure/robot.sdf");
    for (value, expect) in [
        ("xiaomi-mijia-g1-mjstg1", "xiaomi_mijia_g1_mjstg1|builtin:xiaomi_mijia_g1_mjstg1".to_string()),
        (file, format!("roborock_s6_pure|{file}")),
    ] {
        let out = std::process::Command::new(std::env::current_exe().unwrap())
            .args(["--exact", "host::tests::the_environment_selects_the_process_model", "--test-threads=1"])
            .env("SWEEPERSIM_ROBOT", value)
            .env("SWEEPERSIM_ROBOT_PROBE", &expect)
            .output()
            .unwrap();
        assert!(out.status.success(), "{value}: {}", String::from_utf8_lossy(&out.stdout));
        assert!(String::from_utf8_lossy(&out.stdout).contains("1 passed"), "{value}");
    }
}

#[test]
fn a_catalog_lists_only_the_channels_of_slots_the_robot_has() {
    let mut robot = crate::robot::resolve_value("roborock_s50").unwrap().robot;
    robot.processors[0].name = "linux".into();
    robot.processors[1].name = "motion".into();
    let listed = describe(robot_model(), &robot);
    let ids: Vec<&str> = listed.channels.iter().map(|c| c.id.0.as_str())
        .chain(listed.signals.iter().map(|s| s.id.0.as_str())).collect();
    assert!(!ids.iter().any(|id| id.starts_with("ap.") || id.starts_with("mcu.")), "{ids:?}");
}

#[test]
fn a_state_is_not_read_before_its_event_is_written() {
    for state in [SessionState::Paused, SessionState::Stopped, SessionState::Failed] {
        let session = handle(native_capabilities(), Some(1000), false);
        let shared = session.shared().clone();
        // While the test holds the store, no event can be written.
        let store = shared.store();
        let owner = shared.clone();
        let landing = std::thread::spawn(move || {
            owner.land(state, stop_report(StopReason::Stopped, native::clock(0)), StampTiming::Exact);
        });
        // Until the owner is seen to stop at the store with the status locked.
        let mut locked_since = None;
        while locked_since.is_none_or(|since: Instant| since.elapsed() < Duration::from_millis(100)) {
            match shared.status.try_lock() {
                Ok(status) => {
                    assert_ne!(status.state, state, "read before its event was written");
                    locked_since = None;
                }
                Err(_) => {
                    locked_since.get_or_insert_with(Instant::now);
                }
            }
            std::thread::sleep(Duration::from_millis(1));
        }
        drop(store);
        landing.join().unwrap();
        assert_eq!(shared.status().state, state);
    }
}

#[test]
fn the_catalog_lists_every_robot_with_its_geometry() {
    let file = PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/../../robots/s50/robot.sdf"));
    let listed = EngineHost::new(HostSettings::default()).catalog(std::slice::from_ref(&file)).unwrap();
    let ids: Vec<&str> = listed.iter().map(|r| r.model.id.as_str()).collect();
    assert_eq!(ids, ["roborock_s50", "roborock_s6_pure", "xiaomi_mijia_g1_mjstg1", "roborock_s50"]);
    assert_eq!(listed[3].model.sdf, file);
    let s50 = &listed[0].geometry;
    assert_eq!(s50.imu, Some([0.11, 0.0, 0.077]));
    assert_eq!((s50.radius, s50.wheels[0].position, s50.wheels[0].ticks_per_rev), (0.1765, [0.0, 0.1195, 0.035], 262.0));
    assert_eq!(s50.rangers.last().map(|r| (r.name.as_str(), r.yaw)), Some(("wall_follow", -1.117011)));
    assert_eq!(s50.lidar.map(|l| (l.position, l.turret_radius)), Some(([0.031, 0.0, 0.088], Some(0.044))));
    assert_eq!(s50.dock_receivers.len(), 3);
    use crate::session::RangerKind::{Floor, Proximity, Wall};
    let kinds = |i: usize| listed[i].geometry.rangers.iter().map(|r| r.kind).collect::<Vec<_>>();
    assert_eq!(kinds(0), [Floor, Floor, Floor, Floor, Wall]);
    assert_eq!(kinds(2), [Floor, Floor, Floor, Floor, Proximity, Proximity, Proximity, Proximity]);
    assert_eq!([0, 1, 2].map(|i| listed[i].geometry.side_brushes), [1, 1, 2]);
    assert_eq!(listed[2].geometry.lidar, None);
}

#[test]
fn a_registered_scene_is_checked_for_geometry_only() {
    let mesh = "mesh1 2 2 0.5 ....\n2\n0 0 0 1 0 0 1 1 0\n0 0 0 1 1 0 0 1 0\n0\n0\n";
    let check = |polygon: &str| {
        let surface = format!(r#"<surface width="2" height="2" cell="0.5"><region surface="cork" polygon="{polygon}"/></surface>"#);
        check_scene_geometry((2, 2, 0.5, "...."), [0.5, 0.5, 0.0], Some(mesh), Some(&surface), None)
    };
    // Which surfaces a robot knows is its session's question.
    assert_eq!(check("0 0 1 0 1 1 0 1"), Ok(()));
    let refused = check("0 0 0.2 0 0.2 0.2 0 0.2").unwrap_err();
    assert!(refused.contains("holds no floor triangle"), "{refused}");
}
