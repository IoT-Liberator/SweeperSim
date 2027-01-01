// SPDX-License-Identifier: Apache-2.0
//! `sweepersim run`: one independent session through the Session contract,
//! from creation to destruction, with its events written as they publish.

use super::options::{Origin, RunSpec, START_PRESS_AT};
use super::{exit, Exit};
use std::{
    collections::BTreeMap,
    fs::File,
    io::{self, BufWriter, Write},
    num::NonZeroU64,
    path::PathBuf,
    sync::Arc,
    time::{Duration, Instant},
};
use sweepersim_engine::derived::{Berth, Travel};
use sweepersim_engine::host::{
    cpu_notice, json, offered_firmware, read_firmware, request_board_features, robot_facts,
    robot_model, scene_berth, unread_members, verdict, Closing, EngineHost, EventFile,
    HostSettings, WRITTEN_EVENT_BYTES,
};
use sweepersim_engine::session::*;

const DEFAULT_TRACE_BYTES: u64 = 256 << 20;
const POLL: Duration = Duration::from_millis(2);

fn config_error(message: impl std::fmt::Display) -> Exit {
    exit(2, format!("configuration error: {message}"))
}

/// Errors of `create` and admission: the caller's configuration or the
/// backend's capabilities, not the run.
fn admission(error: SessionError) -> Exit {
    match error {
        SessionError::BackendFailure { .. } | SessionError::NotAnswering { .. } => {
            exit(3, format!("run failure: {error}"))
        }
        _ => config_error(error),
    }
}

pub fn session_config(spec: &RunSpec) -> Result<SessionConfig, Exit> {
    let scene = spec
        .scene
        .clone()
        .ok_or_else(|| config_error("--scene FILE is required"))?;
    let value = spec.robot.clone().or_else(super::environment_robot);
    let robot = robot_model(value.as_deref()).map_err(config_error)?;
    // The robot's own slot names; a slot it lacks keeps the usual one, and
    // the engine refuses it.
    let names = robot_facts(value.as_deref().unwrap_or(&robot.id))
        .map_err(config_error)?
        .slots;
    let ap = SlotId(names.first().map_or("ap", String::as_str).into());
    let mcu = SlotId(names.get(1).map_or("mcu", String::as_str).into());
    if spec.firmware.is_some() && names.len() == 1 {
        return Err(config_error(
            "--firmware fills a processor that only drives, and this robot has none",
        ));
    }
    let image = |artifacts, origin: &Origin| match origin {
        Origin::Vendor => SlotImage::Vendor { artifacts },
        Origin::Custom => SlotImage::Custom { artifacts },
    };
    if spec.flash.is_some() && (spec.root.is_some() || spec.linux_image.is_some()) {
        return Err(config_error("--flash replaces --root and --linux-image"));
    }
    if spec.linux_image.is_some() && spec.root.is_none() && spec.device_tree.is_none() {
        return Err(config_error(
            "--linux-image needs --root DIR or --device-tree FILE",
        ));
    }
    if spec.device_tree.is_some()
        && (spec.linux_image.is_none() || spec.root.is_some() || spec.flash.is_some())
    {
        return Err(config_error(
            "--device-tree goes with --linux-image, without --root or --flash",
        ));
    }
    if spec.initrd.is_some() && spec.device_tree.is_none() {
        return Err(config_error("--initrd goes with --device-tree"));
    }
    let mut slots = BTreeMap::new();
    if let Some((root, origin)) = &spec.root {
        let kernel = spec.linux_image.clone();
        // A replaced kernel makes the system the owner's own.
        let origin = if kernel.is_some() {
            &Origin::Custom
        } else {
            origin
        };
        slots.insert(
            ap,
            image(
                ImageArtifacts::BootDirectory {
                    root: root.clone(),
                    kernel,
                },
                origin,
            ),
        );
    } else if let Some((flash, origin)) = &spec.flash {
        slots.insert(ap, image(ImageArtifacts::FlashImage(flash.clone()), origin));
    } else if let (Some(kernel), Some(tree)) = (&spec.linux_image, &spec.device_tree) {
        let artifacts = ImageArtifacts::Kernel {
            image: kernel.clone(),
            tree: tree.clone(),
            initrd: spec.initrd.clone(),
        };
        slots.insert(ap, image(artifacts, &Origin::Custom));
    }
    if let Some((path, origin)) = &spec.firmware {
        slots.insert(mcu, image(ImageArtifacts::Raw(path.clone()), origin));
    }
    for (slot, filled) in &spec.processors {
        let image = if filled.registers {
            SlotImage::RegisterLibrary {
                path: filled.file.clone(),
            }
        } else {
            SlotImage::FirmwareLibrary {
                path: filled.file.clone(),
            }
        };
        if slots.insert(SlotId(slot.clone()), image).is_some() {
            return Err(config_error(format!("processor {slot} is given twice")));
        }
    }
    let start = match spec.start {
        None => StartPose::Dock,
        Some([x, y, yaw]) => StartPose::World(Pose {
            position_m: [x, y, 0.0],
            rpy_rad: [0.0, 0.0, yaw],
        }),
    };
    check_times(spec)?;
    let trace_bytes = spec.max_trace_bytes.unwrap_or(DEFAULT_TRACE_BYTES);
    let link = spec.link_config().map_err(config_error)?;
    let record = spec.recording().map_err(config_error)?;
    let mut config = SessionConfig {
        robot,
        scene: SceneConfig {
            asset: scene,
            start,
        },
        slots,
        seed: spec.seed,
        pace: spec.pace.unwrap_or(Pace::Maximum),
        coupling: if spec.serial {
            Coupling::Serial
        } else {
            Coupling::Parallel
        },
        recording: RecordingConfig {
            max_trace_bytes: NonZeroU64::new(trace_bytes)
                .ok_or_else(|| config_error("max_trace_bytes must be positive"))?,
            signal_interval: spec.sample_interval,
        },
        end: match spec.duration {
            Some(VirtualDuration(0)) => return Err(config_error("--for must be positive")),
            Some(duration) => Some(VirtualTime(duration.0)),
            None => None,
        },
        battery_soc: None,
        board: BoardOptions {
            cpu: spec.cpu,
            ap_speed: spec.ap_speed,
            map_saving: spec.map_saving,
            chip_id_file: spec.chip_id_file.clone(),
            magnetic_field_ut: spec.magnetic_field_ut,
            without_stand_in: spec.no_stand_in,
            record_slam: spec.record_slam.clone(),
            ..Default::default()
        },
        libraries: LibraryOptions {
            link,
            record,
            storage: spec.storage.clone(),
        },
    };
    request_board_features(&mut config, false, START_PRESS_AT);
    Ok(config)
}

/// What can be told of the inputs' times without the run: none of them at or
/// after the end, and none for the service console without one, as the
/// firmware has set no baud rate yet when the run starts.
fn check_times(spec: &RunSpec) -> Result<(), Exit> {
    for sent in &spec.send {
        if sent.at.is_none() && sent.channel.ends_with(".usart1.rx") {
            let hex: String = sent
                .bytes
                .iter()
                .map(|byte| format!("{byte:02x}"))
                .collect();
            return Err(config_error(format!(
                "--send {channel}: the firmware has set no baud rate when the run starts; give a time, such as {channel}={hex}@1s",
                channel = sent.channel
            )));
        }
    }
    let Some(end) = spec.duration else {
        return Ok(());
    };
    let sends = spec
        .send
        .iter()
        .filter_map(|sent| sent.at.map(|at| ("--send", at)));
    let press = spec.press_start_at.map(|at| ("--press-start-at", at));
    let commands = spec
        .commands
        .iter()
        .map(|command| ("--command-at", command.at));
    for (option, at) in sends.chain(press).chain(commands) {
        // An input lands at the next whole millisecond.
        if at.0.div_ceil(1_000_000).saturating_mul(1_000_000) >= end.0 {
            return Err(config_error(format!(
                "{option} at {:.3} s is not before the end of --for",
                at.0 as f64 / 1e9
            )));
        }
    }
    Ok(())
}

fn create_file(path: &PathBuf) -> Result<BufWriter<File>, Exit> {
    File::create(path)
        .map(BufWriter::new)
        .map_err(|e| config_error(format!("{}: {e}", path.display())))
}

struct Output {
    file: EventFile<Box<dyn Write>>,
    moved: Moved,
}

/// What the true poses of the run add up to.
struct Moved {
    travel: Travel,
    pose: [f64; 3],
    berth: Option<Berth>,
}

impl Moved {
    fn to(&mut self, at: VirtualTime, pose: Pose) {
        self.pose = [pose.position_m[0], pose.position_m[1], pose.rpy_rad[2]];
        self.travel
            .to(at.0 as f64 / 1e6, self.pose[0], self.pose[1], None);
    }

    fn words(&self) -> String {
        let driven = format!(
            "{:.2} m driven, at most {:.2} m/s",
            self.travel.distance_m, self.travel.top_speed_m_s
        );
        match self.berth.map(|berth| berth.error(self.pose)) {
            Some(e) => format!(
                "{driven}; {:.3} m and {:.3} rad from docked",
                e.distance_m, e.heading_error_rad
            ),
            None => driven,
        }
    }
}

fn failure(why: impl std::fmt::Display) -> Exit {
    exit(3, format!("run failure: {why}"))
}

impl Output {
    /// Write every event published since the last call.
    fn drain(&mut self, session: &dyn Session, key: SessionKey) -> Result<(), Exit> {
        let moved = &mut self.moved;
        let seen = |entry: &EventEntry| match &entry.event {
            Event::Truth(truth) => moved.to(entry.stamp.time, truth.pose),
            // Not in the output, which is compared between runs.
            Event::Host(text) => eprintln!("sweepersim: {text}"),
            _ => {}
        };
        self.file.take(session, key, seen).map_err(failure)
    }
}

fn stop_summary(report: &StopReport) -> String {
    let seconds = report.clock.committed.0 as f64 / 1e9;
    format!("{} at {seconds:.3} s", json::stop_reason(&report.reason))
}

pub fn run(spec: RunSpec) -> Exit {
    match run_inner(spec) {
        Ok(code) | Err(code) => code,
    }
}

fn run_inner(spec: RunSpec) -> Result<Exit, Exit> {
    let mut config = session_config(&spec)?;
    let end = config.end;
    // This run writes its events as they come; a session that is read back
    // later (MCP) keeps the longer history.
    if spec.max_trace_bytes.is_none() {
        config.recording.max_trace_bytes = WRITTEN_EVENT_BYTES;
    }
    // Registers are read from a paused session: the run pauses at its end
    // instead of stopping there.
    if spec.registers {
        config.end = None;
    }
    let out: Box<dyn Write> = match spec.output.as_ref().filter(|p| p.as_os_str() != "-") {
        Some(path) => Box::new(create_file(path)?),
        None => Box::new(BufWriter::new(io::stdout())),
    };
    let (host, session) = open_session(&spec, &config)?;
    for sentence in unread_members(
        Some(&config.scene.asset),
        Some(&config.robot.sdf.to_string_lossy()),
    ) {
        eprintln!("sweepersim: {sentence}");
    }
    if config.mode() != Some(RunMode::FirmwareLibraries) {
        if let Some(sentence) = cpu_notice(&config.robot, spec.cpu) {
            eprintln!("sweepersim: {sentence}");
        }
    }
    let mut info = session.info().map_err(admission)?;
    let key = info.key;
    if spec.registers && readable(&info).next().is_none() {
        let _ = host.destroy(key);
        return Err(config_error(
            "--registers reads an image of your own (--custom-firmware)",
        ));
    }
    if spec.registers
        && end.is_some()
        && info.capabilities.deadlines == DeadlineSupport::ConfiguredEnd
    {
        let _ = host.destroy(key);
        return Err(config_error(
            "--registers reads a paused run, and two emulated chips stop for good at the end of --for: leave --for out and end the run with --wall-limit",
        ));
    }
    // The header says the end asked for, also where the run pauses there.
    Arc::make_mut(&mut info.config).end = end;
    let moved = moved(&config, session.as_ref(), key)?;
    let file = EventFile::begin(out, &info).map_err(|e| failure(format!("writing events: {e}")))?;
    let mut output = Output { file, moved };

    let result = drive(&spec, session.as_ref(), key, end, &mut output);
    // Whatever happened, publish what was recorded and close the session.
    let mut drained = output.drain(session.as_ref(), key);
    if spec.registers && result.is_ok() && drained.is_ok() {
        drained = registers(session.as_ref(), key, &info, &mut output);
    }
    let closing = Closing::of(session.as_ref(), key);
    let _ = host.destroy(key);
    let (written, skipped) = output.file.counts();
    let (code, message, report) = match (result, drained) {
        (Err(exit), _) | (Ok(_), Err(exit)) => (exit.code, exit.message, None),
        (Ok(report), Ok(())) => {
            let (code, message) = verdict(&report, end, skipped);
            (code, message, Some(report))
        }
    };
    let _ = output
        .file
        .end(key, &closing, report.as_ref(), (code, &message));
    let Closing {
        info: last_info,
        whole,
        ..
    } = closing;
    let wall = whole.as_ref().map_or(0.0, |m| m.wall_ns as f64 / 1e9);
    let virtual_s = last_info
        .as_ref()
        .map_or(0.0, |i| i.clock.committed.0 as f64 / 1e9);
    let rate = whole
        .as_ref()
        .and_then(|m| m.real_time_ratio)
        .map_or("n/a".into(), |r| format!("{r:.2}x"));
    eprintln!(
        "sweepersim: {} session {}: {}; {virtual_s:.3} s virtual in {wall:.3} s wall ({rate}); {}; {written} events; exit {code}: {message}",
        last_info.as_ref().map_or("?", |i| json::mode(i.mode)),
        key.id.serial(),
        report.as_ref().map_or_else(|| "no stop report".into(), stop_summary),
        output.moved.words(),
    );
    Ok(Exit { code, message })
}

/// The slots whose registers a session reads.
fn readable(info: &SessionInfo) -> impl Iterator<Item = &SlotId> {
    let slots = info.capabilities.slots.iter();
    slots
        .filter(|(_, caps)| caps.operations.contains(&SlotOperation::Registers))
        .map(|(slot, _)| slot)
}

/// Record each readable processor's registers as they stand.
fn registers(
    session: &dyn Session,
    key: SessionKey,
    info: &SessionInfo,
    output: &mut Output,
) -> Result<(), Exit> {
    for slot in readable(info) {
        let state = session.cpu_state(key, slot).map_err(failure)?;
        output
            .file
            .registers(slot, &state)
            .map_err(|e| failure(format!("writing events: {e}")))?;
    }
    Ok(())
}

/// The sums of a run that begins where `session` stands.
fn moved(config: &SessionConfig, session: &dyn Session, key: SessionKey) -> Result<Moved, Exit> {
    let start = session.observation(key).map_err(admission)?.truth.pose;
    let pose = [start.position_m[0], start.position_m[1], start.rpy_rad[2]];
    let source = config.robot.sdf.to_string_lossy();
    let berth = scene_berth(&config.scene.asset, &source).map_err(config_error)?;
    Ok(Moved {
        travel: Travel::from(pose),
        pose,
        berth,
    })
}

/// The engine host and its one session, as the run specification asks.
fn open_session(
    spec: &RunSpec,
    config: &SessionConfig,
) -> Result<(EngineHost, Arc<dyn Session>), Exit> {
    let host = EngineHost::new(HostSettings {
        unicorn_library: spec.unicorn_library.clone(),
        shim_dir: spec.shim_dir.clone(),
        unicorn_worker: spec.unicorn_worker.clone(),
    });
    if let Some(dir) = &spec.storage {
        std::fs::create_dir_all(dir)
            .map_err(|e| config_error(format!("{}: {e}", dir.display())))?;
    }
    let session: Arc<dyn Session> = host
        .create(SessionRole::Independent, config.clone())
        .map_err(|error| with_options(error, spec))?;
    Ok((host, session))
}

/// A refusal for an empty slot, with the options that fill it.
fn with_options(error: SessionError, spec: &RunSpec) -> Exit {
    let missing = matches!(
        error,
        SessionError::Refused {
            code: "processor_missing",
            ..
        }
    );
    let mut refused = admission(error);
    if missing {
        // The navigating processor's slot comes first.
        let value = spec.robot.clone().or_else(super::environment_robot);
        let value = value
            .or_else(|| robot_model(None).ok().map(|model| model.id))
            .unwrap_or_default();
        let whole = spec
            .processors
            .values()
            .filter(|given| !given.registers)
            .find(|given| {
                offered_firmware(&value, &read_firmware(std::slice::from_ref(&given.file)))
                    .contains_key("all")
            });
        if let Some(given) = whole {
            let file = given.file.display();
            refused.message += &format!(
                "; {file} is for the whole robot: give it as --processor all=library:{file}"
            );
            return refused;
        }
        let filled = robot_facts(&value).is_ok_and(|facts| {
            facts
                .slots
                .first()
                .is_some_and(|slot| spec.processors.contains_key(slot))
        });
        refused.message += if !filled && spec.root.is_none() && spec.flash.is_none() {
            "; give --processor, --root or --flash"
        } else {
            "; give --processor or --firmware"
        };
    }
    refused
}

fn give<'a>(
    session: &dyn Session,
    key: SessionKey,
    inputs: Vec<(&'a str, Injection)>,
    given: &mut Vec<(&'a str, InjectionTicket)>,
) -> Result<(), Exit> {
    for (what, input) in inputs {
        given.push((what, session.inject(key, input).map_err(admission)?));
    }
    Ok(())
}

/// The first of the inputs that the run refused.
fn rejected(session: &dyn Session, given: &[(&str, InjectionTicket)]) -> Result<(), Exit> {
    for &(what, ticket) in given {
        if let InjectionStatus::Rejected(error) =
            session.poll_injection(ticket).map_err(admission)?
        {
            return Err(config_error(format!("{what} was rejected: {error}")));
        }
    }
    Ok(())
}

/// Start, run to the deadline, and return the final stop report.
fn drive(
    spec: &RunSpec,
    session: &dyn Session,
    key: SessionKey,
    end: Option<VirtualTime>,
    output: &mut Output,
) -> Result<StopReport, Exit> {
    if spec.trace {
        session.configure_trace(key, true).map_err(admission)?;
    }
    let press = spec.press_start_at.map(|at| {
        let hold = spec.press_hold.unwrap_or(VirtualDuration(250_000_000));
        Injection {
            when: Landing::At(at),
            input: Input::Button {
                id: "start".into(),
                hold,
            },
        }
    });
    let sends = spec.send.iter().map(|sent| Injection {
        when: sent.at.map_or(Landing::NextBoundary, Landing::At),
        input: Input::Bus {
            channel: ChannelId(sent.channel.clone()),
            bytes: sent.bytes.clone(),
            spacing: None,
        },
    });
    let commands = spec.commands.iter().map(|command| Injection {
        when: Landing::At(command.at),
        input: Input::Command {
            id: command.id.clone(),
        },
    });
    // Each input with what a refusal of it calls it. A timed one is given
    // before the start; the others go in once the run stands.
    let inputs = press
        .into_iter()
        .map(|press| ("the Start/Clean press", press));
    let inputs = inputs.chain(commands.map(|command| ("--command-at", command)));
    let (timed, untimed): (Vec<_>, Vec<_>) = inputs
        .chain(sends.map(|send| ("--send", send)))
        .partition(|(_, input)| input.when != Landing::NextBoundary);
    let mut given = Vec::new();
    give(session, key, timed, &mut given)?;
    let started = session
        .start(key)
        .map_err(|e| exit(3, format!("run failure: the backend did not load: {e}")))?;
    debug_assert_eq!(started.state, SessionState::Paused);
    give(session, key, untimed, &mut given)?;
    let request = RunUntil {
        deadline: end.filter(|_| spec.registers),
        ..RunUntil::default()
    };
    let mut ticket = session.run_until(key, request.clone()).map_err(admission)?;
    let began = Instant::now();
    let mut paused_once = false;
    loop {
        output.drain(session, key)?;
        let progress = session
            .poll_run(ticket)
            .map_err(|e| exit(3, format!("run failure: {e}")))?;
        let clock = match progress {
            RunProgress::Complete(report) => {
                rejected(session, &given)?;
                return Ok(report);
            }
            RunProgress::Running(clock) => clock,
        };
        if spec
            .wall_limit
            .is_some_and(|limit| began.elapsed() >= limit)
        {
            let report = session
                .pause(key, PauseCause::WallLimit)
                .map_err(|e| exit(3, format!("run failure: {e}")))?;
            return Ok(report);
        }
        // Diagnostic: pause once at a virtual time, hold, and carry on. The
        // run's results must not change.
        if let (Some(at), false) = (spec.pause_at, paused_once) {
            if clock.committed >= at {
                paused_once = true;
                let report = session
                    .pause(key, PauseCause::Requested)
                    .map_err(|e| exit(3, format!("run failure: {e}")))?;
                if !matches!(report.reason, StopReason::Paused(_)) {
                    return Ok(report);
                }
                eprintln!(
                    "sweepersim: paused at {:.3} s virtual (lower bound), holding",
                    report.clock.committed.0 as f64 / 1e9
                );
                std::thread::sleep(spec.pause_hold.unwrap_or(Duration::from_secs(2)));
                output.drain(session, key)?;
                ticket = session.run_until(key, request.clone()).map_err(admission)?;
                continue;
            }
        }
        if let Err(refused) = rejected(session, &given) {
            let _ = session.stop(key);
            return Err(refused);
        }
        std::thread::sleep(POLL);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::options::RunSpec;

    fn spec(robot: Option<&str>) -> RunSpec {
        RunSpec {
            robot: robot.map(String::from),
            scene: Some("scene.json".into()),
            processors: [("ap", "nav.dylib"), ("mcu", "mcu.dylib")]
                .map(|(slot, file)| {
                    (
                        slot.into(),
                        crate::options::Filled {
                            registers: false,
                            file: file.into(),
                        },
                    )
                })
                .into(),
            ..RunSpec::default()
        }
    }

    const S50_FILE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../robots/s50/robot.sdf");

    #[test]
    fn native_model_and_explicit_sdf_belong_to_each_session() {
        for name in [None, Some("roborock-s50"), Some("ROBOROCK_S50")] {
            let config = session_config(&spec(name)).map_err(|e| e.message).unwrap();
            assert_eq!(config.robot.id, "roborock_s50");
            assert_eq!(config.robot.sdf.to_str(), Some("builtin:roborock_s50"));
            assert_eq!(config.slots.len(), 2);
        }
        let file = session_config(&spec(Some(S50_FILE)))
            .map_err(|e| e.message)
            .unwrap();
        assert_eq!(file.robot.sdf.to_str(), Some(S50_FILE));
        assert_eq!(robot_model(None).unwrap().id, "roborock_s50");
    }

    #[test]
    fn a_time_at_the_end_of_the_clock_is_refused_as_past_the_end() {
        let mut late = spec(None);
        late.duration = Some(VirtualDuration(1_000_000_000));
        late.press_start_at = Some(VirtualTime(u64::MAX));
        assert!(check_times(&late)
            .unwrap_err()
            .message
            .contains("--press-start-at"));
    }

    #[test]
    fn native_model_errors_are_reported() {
        let e = session_config(&spec(Some("nonsense"))).unwrap_err();
        assert!(
            e.message.contains("not a built-in model")
                && e.message.contains("not an existing file"),
            "{}",
            e.message
        );
    }

    #[test]
    fn the_usage_states_the_rule_of_the_option() {
        let words = |t: &str| t.split_whitespace().collect::<Vec<_>>().join(" ");
        assert!(words(crate::RUN_USAGE).contains(&words(sweepersim_engine::host::ROBOT_RULE)));
    }
}
