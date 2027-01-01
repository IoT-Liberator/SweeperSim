// SPDX-License-Identifier: Apache-2.0
//! State machine, admission and configuration checks against a fake backend
//! owner that advances virtual time in 1 ms ticks.

use super::handle::{Handle, HandleParts};
use super::session_loop::{RobotPlan, Scheduled};
use super::shared::stop_report;
use super::*;
use crate::{
    processor::{Inspect, Inspected},
    robot_classes::{
        Advanced, Class, Happening, InputError, Observed, Processors, RunningRobot, Setup,
    },
};
use std::{
    num::{NonZeroU32, NonZeroU64},
    sync::Arc,
    time::{Duration, Instant},
};
use sweepersim_error::Error;

/// A robot that only passes time, 1 ms at each step.
struct FakeRobot {
    ms: u64,
    fault: FakeFault,
    scene: Arc<SceneState>,
}

impl RunningRobot for FakeRobot {
    fn step(&self) -> u64 {
        crate::tick::PER_MS
    }

    fn advance(&mut self, _until: u64, _out: &mut Vec<Happening>) -> Result<Advanced, Error> {
        assert!(self.fault != FakeFault::Panics, "backend bug");
        self.ms += 1;
        std::thread::sleep(Duration::from_micros(200));
        Ok(Advanced {
            now: self.ms * crate::tick::PER_MS,
            show: false,
            refused: None,
        })
    }

    fn input(
        &mut self,
        _input: &Input,
        _ending: bool,
        _out: &mut Vec<Happening>,
    ) -> Result<Option<u64>, InputError> {
        match self.fault {
            FakeFault::Input => Err(InputError::Failed(sweepersim_error::Error::fault(
                "the board stopped",
            ))),
            _ => Ok(None),
        }
    }

    fn trace(&mut self, _on: bool) {}

    fn observe(&self) -> Observed {
        let start = Pose {
            position_m: [0.0; 3],
            rpy_rad: [0.0; 3],
        };
        let observation =
            super::handle::initial_observation(clock(self.ms), self.scene.clone(), start);
        Observed {
            observation,
            signals: Vec::new(),
            counters: Vec::new(),
        }
    }

    fn inspect(&mut self, _slot: &SlotId, _what: Inspect) -> Result<Inspected, Error> {
        Err(Error::fault("nothing to read"))
    }

    fn finish(&mut self, _out: &mut Vec<Happening>) -> Result<(), Error> {
        match self.fault {
            FakeFault::Closing => Err(Error::fault("the recording could not be written")),
            _ => Ok(()),
        }
    }
}

/// What goes wrong with a fake robot.
#[derive(Clone, Copy, PartialEq)]
enum FakeFault {
    Nothing,
    Panics,
    Input,
    Closing,
}

fn fake(setup: Setup, fault: FakeFault) -> Result<Box<dyn RunningRobot>, Error> {
    Ok(Box::new(FakeRobot {
        ms: 0,
        fault,
        scene: setup.scene_state,
    }))
}

const fn class(open: fn(Setup) -> Result<Box<dyn RunningRobot>, Error>) -> Class {
    Class {
        board: "",
        emulated: false,
        register_libraries: false,
        chip_id: false,
        takes: |_, _| &[],
        open,
        link: |_| None,
        pin_channels: |_| Vec::new(),
        pair: None,
    }
}
const RUNS: Class = class(|setup| fake(setup, FakeFault::Nothing));
const FAILS_TO_LOAD: Class = class(|_| Err(Error::fault("cannot load")));
const PANICS: Class = class(|setup| fake(setup, FakeFault::Panics));
const FAILS_ON_INPUT: Class = class(|setup| fake(setup, FakeFault::Input));
const FAILS_TO_CLOSE: Class = class(|setup| fake(setup, FakeFault::Closing));

fn plan(class: &'static Class, end: Option<u64>) -> RobotPlan {
    let setup = |readouts| {
        let robot = Arc::new(crate::description::s50().clone().as_ref().clone());
        let config = SceneConfig {
            asset: "unused".into(),
            start: StartPose::Dock,
        };
        Setup {
            processors: Processors::Images {
                robot,
                images: BTreeMap::new(),
                seed: 0,
            },
            scene: crate::scene::command::SceneSpec::parse("lidar 1 1 1 0 0 0 .").unwrap(),
            end: None,
            sample_ms: 1,
            cpu: Default::default(),
            shim_dir: None,
            scene_state: Arc::new(SceneState {
                revision: 0,
                config,
            }),
            readouts,
            battery_soc: None,
            trace: false,
            telemetry: None,
            map_request: Default::default(),
            pace: Pace::Maximum,
            scheduled: Vec::new(),
            options: Default::default(),
        }
    };
    RobotPlan {
        setup: Box::new(setup),
        class,
        manner: Manner {
            backend: "fake",
            self_paced: false,
            live_inputs: true,
        },
        end: end.map(|ms| VirtualTime(ms * MS)),
        initial: clock(0),
        scheduled: None,
    }
}

fn config(end: Option<u64>) -> SessionConfig {
    SessionConfig {
        robot: robot_model(None).unwrap(),
        scene: SceneConfig {
            asset: "unused".into(),
            start: StartPose::Dock,
        },
        slots: BTreeMap::new(),
        seed: 0,
        pace: Pace::Maximum,
        coupling: Coupling::Parallel,
        recording: RecordingConfig {
            max_trace_bytes: NonZeroU64::new(1 << 20).unwrap(),
            signal_interval: None,
        },
        battery_soc: None,
        board: Default::default(),
        libraries: Default::default(),
        end: end.map(|ms| VirtualTime(ms * MS)),
    }
}

fn handle(capabilities: Capabilities, end: Option<u64>, fail: bool) -> Handle {
    handle_with(capabilities, end, if fail { &FAILS_TO_LOAD } else { &RUNS })
}

fn handle_with(capabilities: Capabilities, end: Option<u64>, class: &'static Class) -> Handle {
    handle_planned(capabilities, end, plan(class, end))
}

fn handle_planned(capabilities: Capabilities, end: Option<u64>, plan: RobotPlan) -> Handle {
    Handle::new(HandleParts {
        id: SessionId::from_serial(7).unwrap(),
        role: SessionRole::Independent,
        mode: RunMode::FirmwareLibraries,
        config: config(end),
        capabilities,
        plan,
        initial: clock(0),
        start: Pose {
            position_m: [0.0; 3],
            rpy_rad: [0.0; 3],
        },
        telemetry: None,
        readouts: Default::default(),
        processors: crate::description::resolve_value("roborock_s50")
            .unwrap()
            .robot
            .processors,
        floors: Vec::new(),
    })
}

fn key(generation: u64) -> SessionKey {
    SessionKey {
        id: SessionId::from_serial(7).unwrap(),
        generation: Generation(generation),
    }
}

fn finish(session: &Handle, ticket: RunTicket) -> StopReport {
    let begun = Instant::now();
    loop {
        match session.poll_run(ticket).unwrap() {
            RunProgress::Complete(report) => return report,
            RunProgress::Running(_) => {
                assert!(
                    begun.elapsed() < Duration::from_secs(10),
                    "run did not finish"
                );
                std::thread::sleep(Duration::from_millis(1));
            }
        }
    }
}

fn until(ms: u64) -> RunUntil {
    RunUntil {
        deadline: Some(VirtualTime(ms * MS)),
        ..RunUntil::default()
    }
}

#[test]
fn lifecycle_follows_the_contract() {
    let session = handle(native_capabilities(None).unwrap(), Some(1000), false);
    let k = key(0);
    assert_eq!(session.info().unwrap().state, SessionState::Created);
    assert!(matches!(
        session.run_until(k, until(5)),
        Err(SessionError::InvalidState { .. })
    ));
    let info = session.start(k).unwrap();
    assert_eq!(
        (info.state, info.clock.committed),
        (SessionState::Paused, VirtualTime(0))
    );
    assert!(matches!(
        session.start(k),
        Err(SessionError::InvalidState { .. })
    ));

    let ticket = session.run_until(k, until(5)).unwrap();
    let report = finish(&session, ticket);
    assert_eq!(
        (report.reason, report.clock.committed),
        (StopReason::Deadline, VirtualTime(5 * MS))
    );
    assert_eq!(session.info().unwrap().state, SessionState::Paused);

    // A deadline at the current time completes without running.
    let now = session.run_until(k, until(5)).unwrap();
    assert_eq!(finish(&session, now).reason, StopReason::Deadline);
    assert!(matches!(
        session.run_until(k, until(4)),
        Err(SessionError::InvalidArgument { .. })
    ));
    assert!(matches!(
        session.run_until(k, until(2000)),
        Err(SessionError::InvalidArgument { .. })
    ));

    let open = session.resume(k).unwrap();
    assert_eq!(session.info().unwrap().state, SessionState::Running);
    let paused = session.pause(k, PauseCause::Requested).unwrap();
    assert_eq!(paused.reason, StopReason::Paused(PauseCause::Requested));
    assert_eq!(finish(&session, open), paused);
    // Pausing a paused session reports the frontier it holds.
    assert_eq!(
        session.pause(k, PauseCause::WallLimit).unwrap().clock,
        paused.clock
    );

    let step = session
        .step(k, StepUnit::NativeTick, NonZeroU32::new(3).unwrap())
        .unwrap();
    assert_eq!(
        (step.reason, step.completed_steps),
        (StopReason::StepCompleted, 3)
    );
    assert_eq!(step.clock.committed.0, paused.clock.committed.0 + 3 * MS);

    let stopped = session.stop(k).unwrap();
    assert_eq!(stopped.reason, StopReason::Stopped);
    assert_eq!(session.stop(k).unwrap(), stopped);
    assert!(matches!(
        session.resume(k),
        Err(SessionError::InvalidState { .. })
    ));
    assert!(matches!(
        session.run_until(key(1), until(9)),
        Err(SessionError::InvalidState { .. })
    ));
}

#[test]
fn reset_starts_a_new_generation_and_retires_old_keys() {
    let session = handle(native_capabilities(None).unwrap(), None, false);
    session.start(key(0)).unwrap();
    let ticket = session.run_until(key(0), until(3)).unwrap();
    finish(&session, ticket);
    let events = |k| {
        let query = EventQuery {
            since: None,
            from: None,
            before: None,
            filter: EventFilter::default(),
            limit: std::num::NonZeroUsize::new(100).unwrap(),
            max_bytes: std::num::NonZeroUsize::new(1 << 20).unwrap(),
        };
        session.events(k, query)
    };
    assert!(!events(key(0)).unwrap().items.is_empty());
    let info = session.reset(key(0)).unwrap();
    assert_eq!(
        (info.key, info.state, info.clock.committed),
        (key(1), SessionState::Paused, VirtualTime(0))
    );
    assert!(matches!(
        session.resume(key(0)),
        Err(SessionError::InvalidState { .. })
    ));
    assert!(matches!(
        session.poll_run(ticket),
        Err(SessionError::InvalidState { .. })
    ));
    // The new generation's stream starts empty except for its own load.
    let page = events(key(1)).unwrap();
    assert_eq!(page.items.len(), 1);
    assert_eq!(page.items[0].event, Event::State(SessionState::Paused));
}

#[test]
fn inputs_admitted_before_a_reset_do_not_reach_the_new_generation() {
    let session = handle(native_capabilities(None).unwrap(), None, false);
    let press = Injection {
        when: Landing::At(VirtualTime(5 * MS)),
        input: Input::Button {
            id: "start".into(),
            hold: VirtualDuration(MS),
        },
    };
    let old = session.inject(key(0), press.clone()).unwrap();
    session.reset(key(0)).unwrap();
    assert!(matches!(
        session.poll_injection(old),
        Err(SessionError::InvalidState { .. })
    ));
    session.start(key(1)).unwrap();
    let leaked = InjectionTicket {
        session: key(1),
        id: old.id,
    };
    assert!(matches!(
        session.poll_injection(leaked),
        Err(SessionError::InvalidArgument { .. })
    ));
    // A stopped, never started session cancels its inputs for good too.
    let session = handle(native_capabilities(None).unwrap(), None, false);
    let ticket = session.inject(key(0), press).unwrap();
    session.stop(key(0)).unwrap();
    assert!(matches!(
        session.poll_injection(ticket).unwrap(),
        InjectionStatus::Cancelled { .. }
    ));
    let restarted = session.reset(key(0)).unwrap();
    assert_eq!(restarted.state, SessionState::Paused);
    let leaked = InjectionTicket {
        session: key(1),
        id: ticket.id,
    };
    assert!(session.poll_injection(leaked).is_err());
}

#[test]
fn a_backend_that_cannot_load_fails_the_start() {
    let session = handle(native_capabilities(None).unwrap(), None, true);
    match session.start(key(0)) {
        Err(SessionError::BackendFailure { backend, .. }) => assert_eq!(backend, "fake"),
        other => panic!("expected a backend failure, got {other:?}"),
    }
    assert_eq!(session.info().unwrap().state, SessionState::Failed);
}

#[test]
fn a_panicking_backend_fails_the_session_instead_of_hanging_it() {
    let session = handle_with(native_capabilities(None).unwrap(), None, &PANICS);
    session.start(key(0)).unwrap();
    let ticket = session.run_until(key(0), until(5)).unwrap();
    let report = finish(&session, ticket);
    assert!(
        matches!(
            report.reason,
            StopReason::Failed(SessionError::BackendFailure { .. })
        ),
        "{report:?}"
    );
    assert_eq!(session.info().unwrap().state, SessionState::Failed);
    // Repeated stop reports the failure; nothing waits forever.
    assert_eq!(session.stop(key(0)).unwrap(), report);
}

#[test]
fn emulated_admission_matches_what_the_board_can_do() {
    let session = handle(
        emulated_capabilities(None, Some(VirtualTime(120_000 * MS)))
            .unwrap()
            .unwrap(),
        Some(60_000),
        false,
    );
    let k = key(0);
    let press = |when| Injection {
        when,
        input: Input::Button {
            id: "start".into(),
            hold: VirtualDuration(250 * MS),
        },
    };
    // Before load: only the board's own scheduled press.
    assert!(
        session
            .inject(k, press(Landing::At(VirtualTime(120_000 * MS))))
            .is_err(),
        "past the end"
    );
    let session = handle(
        emulated_capabilities(None, Some(VirtualTime(120_000 * MS)))
            .unwrap()
            .unwrap(),
        Some(300_000),
        false,
    );
    assert!(session
        .inject(k, press(Landing::At(VirtualTime(120_000 * MS))))
        .is_ok());
    assert!(matches!(
        session.inject(k, press(Landing::At(VirtualTime(30_000 * MS)))),
        Err(SessionError::Unsupported { .. })
    ));
    assert!(matches!(
        session.inject(k, press(Landing::NextBoundary)),
        Err(SessionError::Unsupported { .. })
    ));
    let unknown = Injection {
        when: Landing::NextBoundary,
        input: Input::Button {
            id: "power".into(),
            hold: VirtualDuration(MS),
        },
    };
    assert!(matches!(
        session.inject(k, unknown),
        Err(SessionError::InvalidArgument { .. })
    ));
    session.start(k).unwrap();
    let ticket = session.inject(k, press(Landing::NextBoundary)).unwrap();
    let begun = Instant::now();
    while session.poll_injection(ticket).unwrap() == InjectionStatus::Pending {
        assert!(begun.elapsed() < Duration::from_secs(5));
        std::thread::sleep(Duration::from_millis(1));
    }
    let bus = |channel: &str| Injection {
        when: Landing::NextBoundary,
        input: Input::Bus {
            channel: ChannelId(channel.into()),
            bytes: b"\n".to_vec(),
            spacing: None,
        },
    };
    assert!(session.inject(k, bus("ap.uart0.rx")).is_ok());
    assert!(matches!(
        session.inject(k, bus("mcu.usart2.rx")),
        Err(SessionError::Unsupported { .. })
    ));
    // Only the configured end is a deadline; no stepping, no pace changes.
    assert!(matches!(
        session.run_until(k, until(1000)),
        Err(SessionError::Unsupported { .. })
    ));
    assert!(matches!(
        session.step(k, StepUnit::SyncBoundary, NonZeroU32::MIN),
        Err(SessionError::Unsupported { .. })
    ));
    assert!(matches!(
        session.set_pace(k, Pace::RealTime),
        Err(SessionError::Unsupported { .. })
    ));
    let factor = Pace::Factor(NonZeroU64::new(2000).unwrap());
    assert!(matches!(
        session.set_pace(k, factor),
        Err(SessionError::Unsupported { .. })
    ));
    assert!(matches!(
        session.reset(k),
        Err(SessionError::Unsupported { .. })
    ));
    assert!(matches!(
        session.cpu_state(k, &SlotId("mcu".into())),
        Err(SessionError::Unsupported { .. })
    ));
    let ticket = session.run_until(k, until(300_000)).unwrap();
    assert!(matches!(
        session.poll_run(ticket).unwrap(),
        RunProgress::Running(_) | RunProgress::Complete(_)
    ));
    session.stop(k).unwrap();
}

fn scene_file(tag: &str) -> PathBuf {
    let path = std::env::temp_dir().join(format!(
        "sweepersim-host-test-{}-{tag}.scene",
        std::process::id()
    ));
    std::fs::write(&path, "lidar 4 4 0.5 1 1 0 ................\n").unwrap();
    path
}

fn native_config(scene: &Path, library: &Path) -> SessionConfig {
    let mut config = config(Some(1000));
    config.scene.asset = scene.into();
    for slot in ["ap", "mcu"] {
        config.slots.insert(
            SlotId(slot.into()),
            SlotImage::FirmwareLibrary {
                path: library.into(),
            },
        );
    }
    config
}

fn expect_error(host: &EngineHost, config: SessionConfig, unsupported: bool) {
    match host.create(SessionRole::Independent, config) {
        Err(SessionError::Unsupported { .. }) if unsupported => {}
        Err(SessionError::InvalidArgument { .. }) if !unsupported => {}
        Err(other) => panic!("unexpected error {other}"),
        Ok(_) => panic!("configuration accepted"),
    }
}

fn expect_refusal(host: &EngineHost, config: SessionConfig, expected: &str) {
    match host.create(SessionRole::Independent, config) {
        Err(SessionError::Refused { code, .. }) => assert_eq!(code, expected),
        other => panic!("{:?}", other.map(|_| ())),
    }
}

#[test]
fn a_session_without_an_emulated_linux_takes_no_chip_id_file() {
    let scene = scene_file("chip-id");
    let mut config = native_config(&scene, &scene);
    config.board.chip_id_file = Some(scene.clone());
    expect_error(&EngineHost::new(HostSettings::default()), config, true);
}

#[test]
fn configuration_is_validated_before_anything_loads() {
    let scene = scene_file("config");
    // Any existing file passes the existence check; nothing is loaded here.
    let library = scene.clone();
    let host = EngineHost::new(HostSettings::default());
    let session = host
        .create(SessionRole::Independent, native_config(&scene, &library))
        .unwrap();
    let info = session.info().unwrap();
    assert_eq!(
        (info.mode, info.state),
        (RunMode::FirmwareLibraries, SessionState::Created)
    );
    assert_eq!(
        info.capabilities.deadlines,
        DeadlineSupport::Any {
            resolution: VirtualDuration(MS)
        }
    );

    let mut wrong_robot = native_config(&scene, &library);
    wrong_robot.robot.id = "xiaomi_mijia_g1_mjstg1".into();
    expect_error(&host, wrong_robot, true);
    let mut extra_slot = native_config(&scene, &library);
    extra_slot.slots.insert(
        SlotId("wifi".into()),
        SlotImage::FirmwareLibrary {
            path: library.clone(),
        },
    );
    expect_refusal(&host, extra_slot, "processor_slots");
    let mut mixed = native_config(&scene, &library);
    mixed.slots.insert(
        SlotId("ap".into()),
        SlotImage::Vendor {
            artifacts: ImageArtifacts::Raw(library.clone()),
        },
    );
    expect_refusal(&host, mixed, "mixed_firmware_library");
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
    emulated.slots.insert(
        SlotId("ap".into()),
        SlotImage::Vendor {
            artifacts: ImageArtifacts::BootDirectory {
                root: std::env::temp_dir(),
                kernel: None,
            },
        },
    );
    emulated.slots.insert(
        SlotId("mcu".into()),
        SlotImage::Vendor {
            artifacts: ImageArtifacts::Raw(library.clone()),
        },
    );
    // No Unicorn on this host.
    expect_error(&host, emulated.clone(), false);
    // A Unicorn library but no worker process to run it: refused at create,
    // naming the path looked for.
    let no_worker = EngineHost::new(HostSettings {
        unicorn_library: Some(library.clone()),
        shim_dir: Some(std::env::temp_dir()),
        unicorn_worker: Some("/nonexistent/sweepersim-unicorn-worker".into()),
    });
    match no_worker.create(SessionRole::Independent, emulated.clone()) {
        Err(error) => assert!(
            error
                .to_string()
                .contains("/nonexistent/sweepersim-unicorn-worker"),
            "{error}"
        ),
        Ok(_) => panic!("an emulated session started without its worker"),
    }
    // Any existing file stands in for the worker: the session is not run.
    let equipped = EngineHost::new(HostSettings {
        unicorn_library: Some(library.clone()),
        shim_dir: Some(std::env::temp_dir()),
        unicorn_worker: Some(library.clone()),
    });
    let session = equipped
        .create(SessionRole::Independent, emulated.clone())
        .unwrap();
    assert_eq!(session.info().unwrap().mode, RunMode::VendorImages);
    // The AP speed is for an emulated AP; a native session refuses it.
    assert!(ApSpeed::parse("4").unwrap().is_default() && ApSpeed::default().to_string() == "4");
    let slower = |mut config: SessionConfig| {
        config.board.ap_speed = ApSpeed::parse("1").unwrap();
        equipped.create(SessionRole::Independent, config)
    };
    assert!(slower(emulated.clone()).is_ok());
    match slower(native_config(&scene, &library)) {
        Err(SessionError::InvalidArgument { detail }) => {
            assert!(detail.contains("AP speed"), "{detail}")
        }
        other => panic!("{:?}", other.map(|_| ())),
    }
    assert_eq!(
        session.info().unwrap().capabilities.deadlines,
        DeadlineSupport::ConfiguredEnd
    );
    // Creating an unstarted graph needs no image contents or worker launch.
    let filled = SlotImage::RegisterLibrary {
        path: library.clone(),
    };
    for (local_ap, local_mcu) in [(true, false), (false, true), (true, true)] {
        let mut graph = emulated.clone();
        if local_ap {
            graph.slots.insert(SlotId("ap".into()), filled.clone());
        }
        if local_mcu {
            graph.slots.insert(SlotId("mcu".into()), filled.clone());
        }
        let provider = if local_ap { &host } else { &equipped };
        let created = provider.create(SessionRole::Independent, graph).unwrap();
        let info = created.info().unwrap();
        assert_eq!(info.mode, RunMode::RegisterLibraries);
        assert_eq!(info.state, SessionState::Created);
        for (name, local) in [("ap", local_ap), ("mcu", local_mcu)] {
            let slot = &info.capabilities.slots[&SlotId(name.into())];
            assert_eq!(
                slot.execution,
                if local {
                    Execution::Native
                } else {
                    Execution::Emulated
                }
            );
        }
    }
    let mut aggregate = native_config(&scene, &library);
    aggregate.slots.insert(SlotId("mcu".into()), filled);
    expect_refusal(&host, aggregate, "mixed_firmware_library");
    let mut paced = emulated.clone();
    paced.pace = Pace::Factor(NonZeroU64::new(2000).unwrap());
    expect_error(&equipped, paced, true);
    let mut elf = emulated;
    elf.slots.insert(
        SlotId("mcu".into()),
        SlotImage::Custom {
            artifacts: ImageArtifacts::Elf(library.clone()),
        },
    );
    expect_error(&equipped, elf, true);

    let mut moved = native_config(&scene, &library);
    moved.scene.start = StartPose::World(Pose {
        position_m: [1.5, 1.25, 0.0],
        rpy_rad: [0.0, 0.0, 0.5],
    });
    let session = host.create(SessionRole::Independent, moved).unwrap();
    let truth = session
        .observation(session.info().unwrap().key)
        .unwrap()
        .truth
        .clone();
    assert_eq!(truth.pose.position_m, [1.5, 1.25, 0.0]);
    let _ = std::fs::remove_file(scene);
}

#[test]
fn the_registry_mints_fresh_ids_and_destroy_invalidates_handles() {
    let scene = scene_file("registry");
    let host = EngineHost::new(HostSettings::default());
    let create = |role| host.create(role, native_config(&scene, &scene));
    let first = create(SessionRole::Independent).unwrap();
    let app = create(SessionRole::Application).unwrap();
    assert!(matches!(
        create(SessionRole::Application),
        Err(SessionError::InvalidState { .. })
    ));
    let (a, b) = (first.info().unwrap().key, app.info().unwrap().key);
    assert!(b.id.serial() > a.id.serial());
    assert_eq!(
        host.application_session()
            .unwrap()
            .unwrap()
            .info()
            .unwrap()
            .key,
        b
    );
    assert_eq!(host.list().unwrap().len(), 2);
    host.destroy(b).unwrap();
    assert!(host.application_session().unwrap().is_none());
    assert!(matches!(
        app.stop(b),
        Err(SessionError::InvalidState { .. })
    ));
    assert!(host.session(b.id).is_err());
    let third = create(SessionRole::Application).unwrap();
    assert!(third.info().unwrap().key.id.serial() > b.id.serial());
    assert_eq!(
        host.catalog(&[]).unwrap()[0].model.id,
        robot_model(None).unwrap().id
    );
    let _ = std::fs::remove_file(scene);
}

#[test]
fn a_model_reports_its_canonical_id_and_source() {
    let model = robot_model(None).unwrap();
    assert_eq!(
        (model.id.as_str(), model.sdf.to_str()),
        ("roborock_s50", Some("builtin:roborock_s50"))
    );
    assert_eq!(robot_model(Some("Roborock-S50")).unwrap(), model);
    let file = concat!(env!("CARGO_MANIFEST_DIR"), "/../../robots/s50/robot.sdf");
    assert_eq!(robot_model(Some(file)).unwrap().sdf.to_str(), Some(file));
}

#[test]
fn a_catalog_lists_only_the_channels_of_slots_the_robot_has() {
    let mut robot = crate::description::resolve_value("roborock_s50")
        .unwrap()
        .robot;
    robot.processors[0].name = "linux".into();
    robot.processors[1].name = "motion".into();
    let listed = describe(robot_model(None).unwrap(), &robot);
    let ids: Vec<&str> = listed
        .channels
        .iter()
        .map(|c| c.id.0.as_str())
        .chain(listed.signals.iter().map(|s| s.id.0.as_str()))
        .collect();
    assert!(
        !ids.iter()
            .any(|id| id.starts_with("ap.") || id.starts_with("mcu.")),
        "{ids:?}"
    );
}

#[test]
fn a_state_is_not_read_before_its_event_is_written() {
    for state in [
        SessionState::Paused,
        SessionState::Stopped,
        SessionState::Failed,
    ] {
        let session = handle(native_capabilities(None).unwrap(), Some(1000), false);
        let shared = session.shared().clone();
        // While the test holds the store, no event can be written.
        let store = shared.store();
        let owner = shared.clone();
        let landing = std::thread::spawn(move || {
            owner.land(
                state,
                stop_report(StopReason::Stopped, clock(0)),
                StampTiming::Exact,
            );
        });
        // Until the owner is seen to stop at the store with the status locked.
        let mut locked_since = None;
        while locked_since.is_none_or(|since: Instant| since.elapsed() < Duration::from_millis(100))
        {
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
    let file = PathBuf::from(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../robots/s50/robot.sdf"
    ));
    let listed = EngineHost::new(HostSettings::default())
        .catalog(std::slice::from_ref(&file))
        .unwrap();
    let ids: Vec<&str> = listed.iter().map(|r| r.model.id.as_str()).collect();
    let built_in = crate::description::builtin_model_ids();
    assert_eq!(ids[..built_in.len()], *built_in);
    assert_eq!(ids[built_in.len()..], ["roborock_s50"]);
    assert_eq!(listed[built_in.len()].model.sdf, file);
    let s50 = &listed[0].geometry;
    assert_eq!(s50.imu, Some([0.103, 0.0, 0.077]));
    assert_eq!(
        (
            s50.radius,
            s50.wheels[0].position,
            s50.wheels[0].ticks_per_rev
        ),
        (0.1765, [0.0, 0.1195, 0.035], 262.0)
    );
    assert_eq!(
        s50.rangers.last().map(|r| (r.name.as_str(), r.yaw)),
        Some(("wall_follow", -1.117011))
    );
    assert_eq!(
        s50.lidar.map(|l| (l.position, l.turret_radius)),
        Some(([0.031, 0.0, 0.088], Some(0.044)))
    );
    assert_eq!(s50.dock_receivers.len(), 3);
    use crate::session::RangerKind::{Floor, Proximity, Wall};
    let kinds = |i: usize| {
        listed[i]
            .geometry
            .rangers
            .iter()
            .map(|r| r.kind)
            .collect::<Vec<_>>()
    };
    assert_eq!(kinds(0), [Floor, Floor, Floor, Floor, Wall]);
    assert_eq!(
        kinds(2),
        [Floor, Floor, Floor, Floor, Proximity, Proximity, Proximity, Proximity]
    );
    assert_eq!(
        [0, 1, 2].map(|i| listed[i].geometry.side_brushes.len()),
        [1, 1, 2]
    );
    let brush = |i: usize| {
        listed[i]
            .geometry
            .main_brush
            .map(|b| (b.position, b.width, b.rpm))
    };
    assert_eq!(brush(0), Some(([0.0, 0.0, 0.012], 0.168, 1300.0)));
    let side = listed[2].geometry.side_brushes[0];
    assert_eq!(
        (side.position, side.sweep_radius),
        ([0.094, 0.108, 0.008], 0.072)
    );
    assert_eq!((side.rpm_normal, side.rpm_wall_follow), (130.0, 280.0));
    assert_eq!(s50.drive_limits, Some([0.3, 1.5]));
    assert_eq!(listed[2].geometry.lidar, None);
}

#[test]
fn a_registered_scene_is_checked_for_geometry_only() {
    let mesh = "mesh1 2 2 0.5 ....\n2\n0 0 0 1 0 0 1 1 0\n0 0 0 1 1 0 0 1 0\n0\n0\n";
    let check = |polygon: &str| {
        let surface = format!(
            r#"<surface width="2" height="2" cell="0.5"><region surface="cork" polygon="{polygon}"/></surface>"#
        );
        check_scene_geometry(
            (2, 2, 0.5, "...."),
            [0.5, 0.5, 0.0],
            Some(mesh),
            Some(&surface),
            None,
        )
    };
    // Which surfaces a robot knows is its session's question.
    assert_eq!(check("0 0 1 0 1 1 0 1"), Ok(()));
    let refused = check("0 0 0.2 0 0.2 0.2 0 0.2").unwrap_err();
    assert!(
        refused.to_string().contains("holds no floor triangle"),
        "{refused}"
    );
}

/// What a session says of its stamps is what its events do.
#[test]
fn an_emulated_session_stamps_exact_times() {
    let capabilities = crate::robot_classes::roborock_s50::capabilities::emulated_for(
        &["ap".into(), "mcu".into()],
        None,
    );
    assert_eq!(capabilities.event_timing, StampTiming::Exact);
}

/// The clock of an S50 with libraries after `ms` steps.
fn clock(ms: u64) -> Clock {
    crate::robot_classes::library_clock(ms, &crate::description::s50().processors)
}

#[test]
fn board_ticks_map_to_nanoseconds_without_drift() {
    let c = clock(1500);
    assert_eq!(c.committed, VirtualTime(1_500_000_000));
    assert_eq!(c.physics.ticks, 600);
}

/// A time asked for is reached: it rounds up to the robot's step.
#[test]
fn a_time_between_steps_rounds_up() {
    use super::session_loop::on_step;
    let step = crate::tick::PER_MS;
    for (ns, ms) in [
        (0, 0),
        (1, 1),
        (1_000_000, 1),
        (1_000_001, 2),
        (2_000_000, 2),
        (2_000_005, 3),
    ] {
        assert_eq!(on_step(VirtualTime(ns), step), ms * step, "{ns} ns");
    }
}

/// The failure of a session, as its stop report says it.
fn failure(report: &StopReport) -> String {
    match &report.reason {
        StopReason::Failed(SessionError::BackendFailure { detail, .. }) => detail.clone(),
        other => format!("{other:?}"),
    }
}

/// A robot that fails while it takes an input fails the run: it is not a
/// refusal of the input.
#[test]
fn an_input_that_fails_the_robot_fails_the_run() {
    let session = handle_with(
        native_capabilities(None).unwrap(),
        Some(1000),
        &FAILS_ON_INPUT,
    );
    session.start(key(0)).unwrap();
    let press = Input::Button {
        id: "start".into(),
        hold: VirtualDuration(MS),
    };
    session
        .inject(
            key(0),
            Injection {
                when: Landing::NextBoundary,
                input: press,
            },
        )
        .unwrap();
    let report = session.stop(key(0)).unwrap();
    assert_eq!(failure(&report), "the board stopped");
    assert_eq!(session.info().unwrap().state, SessionState::Failed);
}

/// What could not be closed at the end of a run fails it.
#[test]
fn a_run_that_cannot_be_closed_fails() {
    let session = handle_with(
        native_capabilities(None).unwrap(),
        Some(1000),
        &FAILS_TO_CLOSE,
    );
    session.start(key(0)).unwrap();
    let report = session.stop(key(0)).unwrap();
    assert_eq!(failure(&report), "the recording could not be written");
    assert_eq!(session.info().unwrap().state, SessionState::Failed);
}

/// The press a board makes by itself is the only input it takes for that
/// time: another button, or the same again, is refused with the reason.
#[test]
fn only_the_scheduled_press_is_left_to_the_robot() {
    let scheduled = Scheduled {
        at: VirtualTime(20 * MS),
        button: "start",
        refusal: "one press only".into(),
    };
    let mut capabilities = emulated_capabilities(None, Some(VirtualTime(120_000 * MS)))
        .unwrap()
        .unwrap();
    capabilities.input_landing = LandingSupport::NextBoundary {
        preloaded: vec![scheduled.at],
    };
    let mut plan = plan(&RUNS, Some(1000));
    plan.scheduled = Some(scheduled.clone());
    let session = handle_planned(capabilities, Some(1000), plan);
    let press = |id: &str| {
        let input = Input::Button {
            id: id.into(),
            hold: VirtualDuration(MS),
        };
        session
            .inject(
                key(0),
                Injection {
                    when: Landing::At(scheduled.at),
                    input,
                },
            )
            .unwrap()
    };
    let tickets = [press("start"), press("dock"), press("start")];
    session.start(key(0)).unwrap();
    let refused = InjectionStatus::Rejected(SessionError::Unsupported {
        operation: "inject",
        detail: "one press only".into(),
    });
    let status = tickets.map(|ticket| session.poll_injection(ticket).unwrap());
    // The robot says itself when it has made the first.
    assert_eq!(status, [InjectionStatus::Pending, refused.clone(), refused]);
}

/// A session of one virtualised processor promises only what its class takes:
/// the robot has no switch under its scanner's cap.
#[test]
fn a_virtualised_processor_offers_its_keys_and_no_cap_fault() {
    let mut virtualised = config(None);
    let flash = SlotImage::Vendor {
        artifacts: ImageArtifacts::FlashImage("flash".into()),
    };
    virtualised.slots = [(SlotId("linux".into()), flash)].into();
    let capabilities = super::images_for(&virtualised, &k10());
    assert!(!capabilities.fault_kinds.contains("cap_pressed"));
    assert!(
        capabilities.fault_kinds.contains("bin_removed"),
        "{:?}",
        capabilities.fault_kinds
    );
    assert_eq!(
        capabilities.buttons,
        ["dock", "start"].map(String::from).into()
    );
}

fn k10() -> crate::description::Robot {
    crate::description::Robot::parse(include_str!("../../../../robots/k10-plus/robot.sdf")).unwrap()
}

/// The commands and the console of the radio link are those of a run of a
/// flash image of a robot whose description wires the link.
#[test]
fn a_flash_image_takes_commands_over_the_radio_link() {
    let mut run = config(None);
    let flash = SlotImage::Vendor {
        artifacts: ImageArtifacts::FlashImage("flash".into()),
    };
    run.slots = [(SlotId("linux".into()), flash)].into();
    let with = super::images_for(&run, &k10());
    assert_eq!(
        with.commands
            .iter()
            .map(|command| command.id)
            .collect::<Vec<_>>(),
        ["clean", "dock"]
    );
    let console = with.mcu_console.clone().unwrap();
    assert_eq!(console.0, "linux.radio_link");
    assert!(with
        .channels
        .iter()
        .any(|channel| channel.id == console && !channel.can_inject));
    assert!(with.supports_input(&Input::Command { id: "clean".into() }.target()));

    let mut unwired = k10();
    unwired.wires.remove("radio_link");
    let kernel = ImageArtifacts::Kernel {
        image: "Image".into(),
        tree: "dtb".into(),
        initrd: None,
    };
    let mut own = run.clone();
    own.slots = [(
        SlotId("linux".into()),
        SlotImage::Custom { artifacts: kernel },
    )]
    .into();
    for capabilities in [
        super::images_for(&run, &unwired),
        super::images_for(&own, &k10()),
    ] {
        assert!(capabilities.commands.is_empty());
        assert_eq!(capabilities.mcu_console, None);
        assert!(!capabilities
            .channels
            .iter()
            .any(|channel| channel.id == console));
    }
    // Firmware libraries have no link to stand in for.
    let library = super::native_for(&k10());
    assert!(library.commands.is_empty() && library.mcu_console.is_none());
}

#[test]
fn a_command_is_taken_by_name_and_only_where_the_run_has_it() {
    let command = |id: &str| Injection {
        when: Landing::NextBoundary,
        input: Input::Command { id: id.into() },
    };
    let none = handle(native_capabilities(None).unwrap(), Some(1000), false);
    assert!(matches!(
        none.inject(key(0), command("clean")),
        Err(SessionError::Unsupported { .. })
    ));
    let mut run = config(None);
    let flash = SlotImage::Vendor {
        artifacts: ImageArtifacts::FlashImage("flash".into()),
    };
    run.slots = [(SlotId("linux".into()), flash)].into();
    let session = handle(super::images_for(&run, &k10()), Some(1000), false);
    session.start(key(0)).unwrap();
    let refused = SessionError::InvalidArgument {
        detail: "no command named pause".into(),
    };
    assert_eq!(session.inject(key(0), command("pause")), Err(refused));
    assert!(session.inject(key(0), command("clean")).is_ok());
    session.stop(key(0)).unwrap();
}

#[test]
fn an_unused_seed_is_refused() {
    let scene = scene_file("seed");
    let any = scene.clone();
    let host = EngineHost::new(HostSettings {
        unicorn_library: Some(any.clone()),
        shim_dir: Some(std::env::temp_dir()),
        unicorn_worker: Some(any.clone()),
    });
    let mut emulated = native_config(&scene, &any);
    emulated.slots.insert(
        SlotId("ap".into()),
        SlotImage::Vendor {
            artifacts: ImageArtifacts::BootDirectory {
                root: std::env::temp_dir(),
                kernel: None,
            },
        },
    );
    emulated.slots.insert(
        SlotId("mcu".into()),
        SlotImage::Vendor {
            artifacts: ImageArtifacts::Raw(any.clone()),
        },
    );
    emulated.seed = 7;
    match host.create(SessionRole::Independent, emulated) {
        Err(SessionError::Unsupported { detail, .. }) => {
            assert!(detail.contains("seed"), "{detail}")
        }
        other => panic!("a seed nothing reads was taken: {:?}", other.map(|_| ())),
    }
    let _ = std::fs::remove_file(scene);
}

#[test]
fn an_option_nothing_reads_is_refused_by_name() {
    let scene = scene_file("options");
    let host = EngineHost::new(HostSettings {
        unicorn_library: Some(scene.clone()),
        shim_dir: Some(std::env::temp_dir()),
        unicorn_worker: Some(scene.clone()),
    });
    let refused =
        |config: SessionConfig, names: &str| match host.create(SessionRole::Independent, config) {
            Err(
                SessionError::Unsupported { detail, .. } | SessionError::InvalidArgument { detail },
            ) => {
                assert!(detail.contains(names), "{names}: {detail}")
            }
            other => panic!("{names}: {:?}", other.map(|_| ())),
        };
    let native = native_config(&scene, &scene);
    let mut emulated = native.clone();
    emulated.slots.insert(
        SlotId("ap".into()),
        SlotImage::Vendor {
            artifacts: ImageArtifacts::BootDirectory {
                root: std::env::temp_dir(),
                kernel: None,
            },
        },
    );
    emulated.slots.insert(
        SlotId("mcu".into()),
        SlotImage::Vendor {
            artifacts: ImageArtifacts::Raw(scene.clone()),
        },
    );
    let interval = |mut config: SessionConfig| {
        config.recording.signal_interval = Some(VirtualDuration(10 * MS));
        config
    };
    refused(interval(emulated.clone()), "sample interval");
    let mut serial = native.clone();
    serial.coupling = Coupling::Serial;
    refused(serial, "serial coupling");
    let mut bench = native.clone();
    bench.board.board_access = true;
    refused(bench, "board access");
    let mut pressed = native.clone();
    pressed.board.start_press_at = Some(VirtualTime(20 * MS));
    refused(pressed, "timed press");
    let mut library = emulated.clone();
    library.slots.insert(
        SlotId("ap".into()),
        SlotImage::RegisterLibrary {
            path: scene.clone(),
        },
    );
    library.board.magnetic_field_ut = Some("20,0,-44".parse().unwrap());
    refused(library, "magnetic field");

    // A robot with one processor takes the seed and the interval, and a
    // caller that asks every board for the same leaves it what it takes.
    let mut single = interval(config(Some(1000)));
    single.robot = robot_model(Some(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../robots/k10-plus/robot.sdf"
    )))
    .unwrap();
    single.scene.asset = scene.clone();
    let flash = SlotImage::Custom {
        artifacts: ImageArtifacts::FlashImage(scene.clone()),
    };
    single.slots.insert(SlotId("linux".into()), flash);
    single.seed = 7;
    request_board_features(&mut single, true, VirtualTime(20 * MS));
    assert_eq!(single.board, BoardOptions::default());
    // Its processor runs on every computer: emulated where not virtualised.
    host.create(SessionRole::Independent, single).unwrap();
    let mut board = emulated;
    request_board_features(&mut board, true, VirtualTime(20 * MS));
    assert!(board.board.board_access && board.board.start_press_at.is_some());
    let _ = std::fs::remove_file(scene);
}

/// What an app reads of a robot besides its drawing: the keys its board
/// wires, and what a run of each form of an image tells of itself.
#[test]
fn the_catalog_tells_the_keys_and_what_an_image_shows() {
    let catalog = EngineHost::new(Default::default()).catalog(&[]).unwrap();
    let of = |name: &str| {
        catalog
            .iter()
            .find(|robot| robot.model.id == name)
            .expect(name)
    };
    let k10 = of("switchbot_k10_plus");
    assert_eq!(k10.buttons, ["start", "dock"]);
    assert_eq!(of("roborock_s50").buttons, ["start", "dock", "spot"]);
    // A board that wires no key takes all three.
    assert_eq!(of("roborock_s6_pure").buttons, ["start", "dock", "spot"]);
    let ap = of("roborock_s50")
        .processors
        .iter()
        .find(|p| p.role == "navigation")
        .unwrap();
    assert!(ap
        .images
        .iter()
        .all(|form| form.robot_map && form.console_input));
    assert_eq!(k10.processors.len(), 1, "the radio is no processor to fill");
    let forms = k10.processors[0].images;
    let [form] = forms else {
        panic!("one form of image: {forms:?}");
    };
    assert_eq!(
        (form.files, form.robot_map, form.console_input),
        (&["flash_image"][..], true, false)
    );
    assert_eq!(k10.libraries_only, None);
    assert!(!k10.chip_id, "its Linux chip takes no ID file");
    // Its processor can be run either way, the S50's cannot.
    assert!(k10.processors[0].cpu.is_some());
    assert_eq!(ap.cpu, None);
}

/// A robot with receivers of its own is listed with them, and its firmware
/// libraries are given what they see of the station.
#[test]
fn the_k10_is_listed_with_its_own_receivers() {
    let listed = EngineHost::new(HostSettings::default())
        .catalog(&[])
        .unwrap();
    let k10 = listed
        .iter()
        .find(|r| r.model.id == "switchbot_k10_plus")
        .unwrap();
    assert_eq!(k10.geometry.dock_receivers.len(), 3);
    let names = firmware_names(Some("switchbot_k10_plus")).unwrap();
    for name in [
        "dock_ir.top.level",
        "battery.voltage",
        "dock.present",
        "charger.gate",
    ] {
        assert!(names.contains(name), "{name} is missing");
    }
}

#[test]
fn a_robot_is_offered_only_the_parts_it_can_lose() {
    let offered = |robot: &str| -> Vec<String> {
        let facts = robot_facts(robot).unwrap();
        fault_kinds()
            .iter()
            .filter(|(kind, ..)| ["bin_removed", "cloth_fitted", "tank_fitted"].contains(kind))
            .flat_map(|(kind, listed, _)| {
                fault_targets(kind, listed, &facts)
                    .into_iter()
                    .map(String::from)
                    .collect::<Vec<_>>()
            })
            .collect()
    };
    assert_eq!(offered("roborock_s50"), ["bin"]);
    assert_eq!(offered("roborock_s6_pure"), [""; 0]);
    assert_eq!(offered("xiaomi_mijia_g1_mjstg1"), [""; 0]);
    assert_eq!(offered("switchbot_k10_plus"), ["bin", "cloth", "tank"]);
}

#[test]
fn a_robot_with_a_station_of_its_own_starts_seated_unless_it_is_placed() {
    let scene = |ground: &str| {
        let mut spec = crate::scene::command::SceneSpec::parse("lidar 1 1 1 0.5 0.5 0 .").unwrap();
        if ground == "station" {
            spec.ground.dock = crate::dock::fixture([1., 2., 0.]).dock;
        }
        spec
    };
    let start = |robot: &str, ground: &str, start: &StartPose| {
        let robot = crate::description::resolve_value(robot).unwrap().robot;
        let mut spec = scene(ground);
        seat(&mut spec, &robot, start).unwrap();
        spec.start
    };
    let placed = StartPose::World(Pose {
        position_m: [0.5, 0.5, 0.],
        rpy_rad: [0.; 3],
    });
    let seated = start("switchbot_k10_plus", "station", &StartPose::Dock);
    assert!(
        (seated[0] - 1.2786).abs() < 1e-4 && seated[1] == 2. && seated[2] == 0.,
        "{seated:?}"
    );
    assert_eq!(
        start("switchbot_k10_plus", "station", &placed),
        [0.5, 0.5, 0.]
    );
    assert_eq!(
        start("switchbot_k10_plus", "none", &StartPose::Dock),
        [0.5, 0.5, 0.]
    );
    assert_eq!(
        start("roborock_s50", "station", &StartPose::Dock),
        [0.5, 0.5, 0.]
    );
}

/// The K10+'s station is wider than the S50's that the default house was laid
/// out around.
#[test]
fn the_k10_has_room_seated_in_the_default_house() {
    let house =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/default/house.json");
    let robot = std::sync::Arc::new(
        crate::description::resolve_value("switchbot_k10_plus")
            .unwrap()
            .robot,
    );
    let command = crate::scene::json::scene_file(&house).unwrap();
    let mut spec = crate::scene::command::SceneSpec::parse(&command).unwrap();
    seat(&mut spec, &robot, &StartPose::Dock).unwrap();
    let surveyed = crate::world::World::new(robot.clone())
        .survey(0, &spec.room())
        .unwrap();
    assert!(surveyed.has_place_for(&robot));
}

/// The apps enable speed and Step by what a session promises, so each kind's
/// promise is what its controls show.
#[test]
fn each_kind_of_session_says_which_controls_it_has() {
    let slots = ["ap".to_string(), "mcu".to_string()];
    let both = Controls {
        pace: true,
        step: true,
    };
    assert_eq!(super::native_for(&k10()).controls(), both);
    assert_eq!(
        crate::robot_classes::roborock_s50::capabilities::emulated_for(&slots, None).controls(),
        Controls::default()
    );
    let image = SlotImage::Vendor {
        artifacts: ImageArtifacts::Raw("mcu".into()),
    };
    assert_eq!(
        crate::robot_classes::roborock_s50::capabilities::alone_for(&slots, &image, true)
            .controls(),
        both
    );
    let mut run = config(None);
    let flash = SlotImage::Vendor {
        artifacts: ImageArtifacts::FlashImage("flash".into()),
    };
    run.slots = [(SlotId("linux".into()), flash)].into();
    assert_eq!(super::images_for(&run, &k10()).controls(), both);
}

/// A library run is offered the keys and the cap switch its robot has.
#[test]
fn a_library_run_offers_the_robot_s_own_buttons() {
    let of = |id: &str| native_capabilities(Some(id)).unwrap();
    let g1 = of("xiaomi_mijia_g1_mjstg1");
    assert!(!g1.buttons.contains("cap"));
    for robot in [g1, of("roborock_s50")] {
        let keys: Vec<_> = robot
            .channels
            .iter()
            .filter_map(|c| c.id.0.strip_prefix("panel.key."))
            .collect();
        assert!(
            keys.iter().all(|key| robot.buttons.contains(*key)),
            "{keys:?} {:?}",
            robot.buttons
        );
    }
    assert!(of("roborock_s50").buttons.contains("cap"));
}

#[test]
fn a_fraction_of_a_millisecond_is_refused_not_rounded() {
    let mut asked = config(None);
    for (ns, taken) in [(MS, Some(1)), (MS + MS / 2, None), (MS / 2, None)] {
        asked.recording.signal_interval = Some(VirtualDuration(ns));
        assert_eq!(super::sample_ms(&asked).ok(), taken, "{ns} ns");
    }
}

#[test]
fn a_package_s_worker_has_its_emulator_beside_it() {
    let root = std::env::temp_dir().join(format!("sweepersim-package-{}", std::process::id()));
    for (package, library) in [
        ("windows", "windows/worker/unicorn.dll"),
        ("linux", "linux/worker/libunicorn.so.2"),
        ("Contents/MacOS", "Contents/Frameworks/libunicorn.2.dylib"),
    ] {
        let (package, library) = (root.join(package), root.join(library));
        std::fs::create_dir_all(&package).unwrap();
        std::fs::create_dir_all(library.parent().unwrap()).unwrap();
        std::fs::write(&library, "").unwrap();
        let (found, shims) = build::packed_emulator(&package.join("worker-program")).unwrap();
        let same = |a: &Path, b: &Path| a.canonicalize().unwrap() == b.canonicalize().unwrap();
        assert!(same(&found, &library) && same(&shims, library.parent().unwrap()));
    }
    std::fs::remove_dir_all(&root).unwrap();
    assert!(build::packed_emulator(Path::new("/nonexistent/worker-program")).is_none());
}
