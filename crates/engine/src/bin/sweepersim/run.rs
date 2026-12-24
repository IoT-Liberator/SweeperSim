// SPDX-License-Identifier: Apache-2.0
//! `sweepersim run`: one independent session through the Session contract,
//! from creation to destruction, with its events written as they publish.

use super::options::{Origin, RunSpec, START_PRESS_AT};
use super::{exit, Exit};
use sweepersim_engine::host::{json, offered_firmware, read_firmware, robot_facts, scene_station, request_board_features, robot_model, EngineHost, HostSettings};
use sweepersim_engine::session::*;
use sweepersim_engine::derived::{Berth, Travel};
use std::{
    collections::BTreeMap,
    fs::File,
    io::{self, BufWriter, Write},
    num::{NonZeroU64, NonZeroUsize},
    path::PathBuf,
    sync::Arc,
    time::{Duration, Instant},
};

const DEFAULT_TRACE_BYTES: u64 = 256 << 20;
const POLL: Duration = Duration::from_millis(2);

fn config_error(message: impl std::fmt::Display) -> Exit {
    exit(2, format!("configuration error: {message}"))
}

/// Errors of `create` and admission: the caller's configuration or the
/// backend's capabilities, not the run.
fn admission(error: SessionError) -> Exit {
    match error {
        SessionError::BackendFailure { .. } => exit(3, format!("run failure: {error}")),
        _ => config_error(error),
    }
}

pub fn session_config(spec: &RunSpec) -> Result<SessionConfig, Exit> {
    let scene = spec.scene.clone().ok_or_else(|| config_error("--scene FILE is required"))?;
    let value = spec.robot.clone().or_else(super::environment_robot);
    let robot = robot_model(value.as_deref()).map_err(config_error)?;
    // The robot's own slot names; a slot it lacks keeps the usual one, and
    // the engine refuses it.
    let names = robot_facts(value.as_deref().unwrap_or(&robot.id)).map_err(config_error)?.slots;
    let ap = SlotId(names.first().map_or("ap", String::as_str).into());
    let mcu = SlotId(names.get(1).map_or("mcu", String::as_str).into());
    if spec.firmware.is_some() && names.len() == 1 {
        return Err(config_error("--firmware fills a processor that only drives, and this robot has none"));
    }
    let image = |artifacts, origin: &Origin| match origin {
        Origin::Vendor => SlotImage::Vendor { artifacts },
        Origin::Custom => SlotImage::Custom { artifacts },
    };
    if spec.flash.is_some() && (spec.root.is_some() || spec.linux_image.is_some()) {
        return Err(config_error("--flash replaces --root and --linux-image"));
    }
    if spec.linux_image.is_some() && spec.root.is_none() && spec.device_tree.is_none() {
        return Err(config_error("--linux-image needs --root DIR or --device-tree FILE"));
    }
    if spec.device_tree.is_some() && (spec.linux_image.is_none() || spec.root.is_some() || spec.flash.is_some()) {
        return Err(config_error("--device-tree goes with --linux-image, without --root or --flash"));
    }
    if spec.initrd.is_some() && spec.device_tree.is_none() {
        return Err(config_error("--initrd goes with --device-tree"));
    }
    let mut slots = BTreeMap::new();
    if let Some((root, origin)) = &spec.root {
        let kernel = spec.linux_image.clone();
        // A replaced kernel makes the system the owner's own.
        let origin = if kernel.is_some() { &Origin::Custom } else { origin };
        slots.insert(ap, image(ImageArtifacts::BootDirectory { root: root.clone(), kernel }, origin));
    } else if let Some((flash, origin)) = &spec.flash {
        slots.insert(ap, image(ImageArtifacts::FlashImage(flash.clone()), origin));
    } else if let (Some(kernel), Some(tree)) = (&spec.linux_image, &spec.device_tree) {
        let artifacts = ImageArtifacts::Kernel { image: kernel.clone(), tree: tree.clone(), initrd: spec.initrd.clone() };
        slots.insert(ap, image(artifacts, &Origin::Custom));
    }
    if let Some((path, origin)) = &spec.firmware {
        slots.insert(mcu, image(ImageArtifacts::Raw(path.clone()), origin));
    }
    for (slot, filled) in &spec.processors {
        let image = if filled.registers {
            SlotImage::RegisterLibrary { path: filled.file.clone() }
        } else {
            SlotImage::FirmwareLibrary { path: filled.file.clone() }
        };
        if slots.insert(SlotId(slot.clone()), image).is_some() {
            return Err(config_error(format!("processor {slot} is given twice")));
        }
    }
    let start = match spec.start {
        None => StartPose::Dock,
        Some([x, y, yaw]) => StartPose::World(Pose { position_m: [x, y, 0.0], rpy_rad: [0.0, 0.0, yaw] }),
    };
    let trace_bytes = spec.max_trace_bytes.unwrap_or(DEFAULT_TRACE_BYTES);
    let link = spec.link_config().map_err(config_error)?;
    let record = spec.recording().map_err(config_error)?;
    let mut config = SessionConfig {
        robot,
        scene: SceneConfig { asset: scene, start },
        slots,
        seed: spec.seed,
        pace: spec.pace.unwrap_or(Pace::Maximum),
        coupling: if spec.serial { Coupling::Serial } else { Coupling::Parallel },
        recording: RecordingConfig {
            max_trace_bytes: NonZeroU64::new(trace_bytes).ok_or_else(|| config_error("max_trace_bytes must be positive"))?,
            signal_interval: spec.sample_interval,
        },
        end: match spec.duration {
            Some(VirtualDuration(0)) => return Err(config_error("--for must be positive")),
            Some(duration) => Some(VirtualTime(duration.0)),
            None => None,
        },
        battery_soc: None,
        board: BoardOptions {
            ap_speed: spec.ap_speed,
            map_saving: spec.map_saving,
            magnetic_field_ut: spec.magnetic_field_ut,
            ..Default::default()
        },
        libraries: LibraryOptions { link, record, storage: spec.storage.clone() },
    };
    request_board_features(&mut config, false, START_PRESS_AT);
    Ok(config)
}

fn create_file(path: &PathBuf) -> Result<BufWriter<File>, Exit> {
    File::create(path)
        .map(BufWriter::new)
        .map_err(|e| config_error(format!("{}: {e}", path.display())))
}

struct Output {
    out: Box<dyn Write>,
    cursor: Option<Cursor>,
    written: u64,
    skipped: u64,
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
        self.travel.to(at.0 as f64 / 1e6, self.pose[0], self.pose[1], None);
    }

    fn words(&self) -> String {
        let driven = format!("{:.2} m driven, at most {:.2} m/s", self.travel.distance_m, self.travel.top_speed_m_s);
        match self.berth.map(|berth| berth.error(self.pose)) {
            Some(e) => format!("{driven}; {:.3} m and {:.3} rad from docked", e.distance_m, e.heading_error_rad),
            None => driven,
        }
    }
}

impl Output {
    fn line(&mut self, text: &str) -> Result<(), Exit> {
        writeln!(self.out, "{text}").map_err(|e| exit(3, format!("run failure: writing events: {e}")))
    }

    /// Write every event published since the last call.
    fn drain(&mut self, session: &dyn Session, key: SessionKey) -> Result<(), Exit> {
        loop {
            let query = EventQuery {
                since: self.cursor,
                from: None,
                before: None,
                around: None,
                filter: EventFilter::default(),
                limit: NonZeroUsize::new(4096).unwrap(),
                max_bytes: NonZeroUsize::new(64 << 20).unwrap(),
            };
            let page = session.events(key, query).map_err(|e| exit(3, format!("run failure: reading events: {e}")))?;
            self.skipped += page.skipped;
            for entry in &page.items {
                if let Event::Truth(truth) = &entry.event {
                    self.moved.to(entry.stamp.time, truth.pose);
                }
                self.line(&json::event(entry))?;
                self.written += 1;
            }
            self.cursor = Some(page.next);
            if !page.more {
                return Ok(());
            }
        }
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
    let config = session_config(&spec)?;
    let out: Box<dyn Write> = match spec.output.as_ref().filter(|p| p.as_os_str() != "-") {
        Some(path) => Box::new(create_file(path)?),
        None => Box::new(BufWriter::new(io::stdout())),
    };
    let observer = match &spec.observer_text {
        Some(path) => Some(Box::new(create_file(path)?) as Box<dyn Write + Send>),
        None => None,
    };
    let end = config.end;
    let (host, session) = open_session(&spec, &config, observer)?;
    let info = session.info().map_err(admission)?;
    let key = info.key;
    let mut output = Output { out, cursor: None, written: 0, skipped: 0, moved: moved(&config, session.as_ref(), key)? };
    let header = header_line(&config, &info, end);
    output.line(&header)?;

    let result = drive(&spec, session.as_ref(), key, end, &mut output);
    // Whatever happened, publish what was recorded and close the session.
    let drained = output.drain(session.as_ref(), key);
    let final_info = session.info().ok();
    let whole = session.metrics(key, MetricsQuery::Run).ok();
    let last = session.metrics(key, MetricsQuery::Latest).ok();
    let _ = host.destroy(key);
    let (code, message, report) = match (result, drained) {
        (Err(exit), _) | (Ok(_), Err(exit)) => (exit.code, exit.message, None),
        (Ok(report), Ok(())) => classify(&report, end, output.skipped),
    };
    let wall = whole.as_ref().map_or(0.0, |m| m.wall_ns as f64 / 1e9);
    let virtual_s = final_info.as_ref().map_or(0.0, |i| i.clock.committed.0 as f64 / 1e9);
    let ratio = whole.as_ref().and_then(|m| m.real_time_ratio);
    let summary = summary_line(&Ended {
        key,
        info: final_info.as_ref(),
        report: report.as_ref(),
        whole: whole.as_ref(),
        last: last.as_ref(),
        output: &output,
        code,
        message: &message,
    });
    let _ = output.line(&summary);
    let _ = output.out.flush();
    let rate = ratio.map_or("n/a".into(), |r| format!("{r:.2}x"));
    eprintln!(
        "sweepersim: {} session {}: {}; {virtual_s:.3} s virtual in {wall:.3} s wall ({rate}); {}; {} events; exit {code}: {message}",
        final_info.as_ref().map_or("?", |i| json::mode(i.mode)),
        key.id.serial(),
        report.as_ref().map_or_else(|| "no stop report".into(), stop_summary),
        output.moved.words(),
        output.written,
    );
    Ok(Exit { code, message })
}

/// The sums of a run that begins where `session` stands.
fn moved(config: &SessionConfig, session: &dyn Session, key: SessionKey) -> Result<Moved, Exit> {
    let start = session.observation(key, ObservationRequest::default()).map_err(admission)?.truth.pose;
    let pose = [start.position_m[0], start.position_m[1], start.rpy_rad[2]];
    let source = config.robot.sdf.to_string_lossy();
    let robot = robot_facts(source.strip_prefix("builtin:").unwrap_or(&source)).map_err(config_error)?;
    let station = scene_station(&config.scene.asset).map_err(admission)?;
    let berth = station.zip(robot.contacts_ahead_m).map(|((description, at), ahead)| Berth::new(&description, at, ahead));
    Ok(Moved { travel: Travel::from(pose), pose, berth: berth.transpose().map_err(config_error)? })
}

/// The engine host and its one session, as the run specification asks.
fn open_session(
    spec: &RunSpec,
    config: &SessionConfig,
    observer: Option<Box<dyn Write + Send>>,
) -> Result<(EngineHost, Arc<dyn Session>), Exit> {
    let host = EngineHost::new(HostSettings {
        unicorn_library: spec.unicorn_library.clone(),
        shim_dir: spec.shim_dir.clone(),
        unicorn_worker: spec.unicorn_worker.clone(),
    });
    if let Some(dir) = &spec.storage {
        std::fs::create_dir_all(dir).map_err(|e| config_error(format!("{}: {e}", dir.display())))?;
    }
    let session: Arc<dyn Session> = host
        .create_observed(SessionRole::Independent, CreateSession::Config(config.clone()), observer)
        .map_err(|error| with_options(error, spec))?;
    Ok((host, session))
}

/// A refusal for an empty slot, with the options that fill it.
fn with_options(error: SessionError, spec: &RunSpec) -> Exit {
    let missing = matches!(error, SessionError::Refused { code: "processor_missing", .. });
    let mut refused = admission(error);
    if missing {
        // The navigating processor's slot comes first.
        let value = spec.robot.clone().or_else(super::environment_robot);
        let value = value.or_else(|| robot_model(None).ok().map(|model| model.id)).unwrap_or_default();
        let whole = spec.processors.values().filter(|given| !given.registers).find(|given| {
            offered_firmware(&value, &read_firmware(std::slice::from_ref(&given.file))).contains_key("all")
        });
        if let Some(given) = whole {
            let file = given.file.display();
            refused.message += &format!("; {file} is for the whole robot: give it as --processor all=library:{file}");
            return refused;
        }
        let filled = robot_facts(&value)
            .is_ok_and(|facts| facts.slots.first().is_some_and(|slot| spec.processors.contains_key(slot)));
        refused.message += if !filled && spec.root.is_none() && spec.flash.is_none() {
            "; give --processor, --root or --flash"
        } else {
            "; give --processor or --firmware"
        };
    }
    refused
}

/// The first output record: what the session is.
fn header_line(config: &SessionConfig, info: &SessionInfo, end: Option<VirtualTime>) -> String {
    let key = info.key;
    json::Object::new()
        .str("record", "session")
        .int("id", key.id.serial())
        .int("generation", key.generation.0)
        .str("mode", json::mode(info.mode))
        .str("robot", &config.robot.id)
        .str("scene", &config.scene.asset.to_string_lossy())
        .opt("end_ns", end.map(|t| t.0.to_string()))
        .raw("pace", &json::pace(config.pace))
        .str("coupling", if config.coupling == Coupling::Serial { "serial" } else { "parallel" })
        .int("seed", config.seed)
        .raw("capabilities", &json::capabilities(&info.capabilities))
        .finish()
}

/// What a finished run left for its last record.
struct Ended<'a> {
    key: SessionKey,
    info: Option<&'a SessionInfo>,
    report: Option<&'a StopReport>,
    whole: Option<&'a MetricsInterval>,
    last: Option<&'a MetricsInterval>,
    output: &'a Output,
    code: i32,
    message: &'a str,
}

/// The last output record.
fn summary_line(ended: &Ended) -> String {
    let &Ended { key, info: final_info, report, whole, last, output, code, message } = ended;
    let wall = whole.map_or(0.0, |m| m.wall_ns as f64 / 1e9);
    let virtual_s = final_info.map_or(0.0, |i| i.clock.committed.0 as f64 / 1e9);
    let ratio = whole.and_then(|m| m.real_time_ratio);
    json::Object::new()
        .str("record", "summary")
        .int("id", key.id.serial())
        .str("state", final_info.map_or("unknown", |i| json::state(i.state)))
        .opt("stop", report.map(json::stop))
        .num("virtual_s", virtual_s)
        .num("wall_s", wall)
        .opt("real_time_ratio", ratio.map(json::number))
        .opt("run", whole.map(json::metrics))
        .opt("last_interval", last.map(json::metrics))
        .int("events_written", output.written)
        .int("events_skipped", output.skipped)
        .int("exit_code", code)
        .str("exit", message)
        .finish()
}

fn classify(report: &StopReport, end: Option<VirtualTime>, skipped: u64) -> (i32, String, Option<StopReport>) {
    let reached = matches!(report.reason, StopReason::End | StopReason::Deadline)
        && end.is_none_or(|end| report.clock.committed >= end);
    let (code, message) = match &report.reason {
        StopReason::Failed(error) => (3, format!("run failure: {error}")),
        _ if skipped > 0 => (3, format!("run failure: {skipped} events were evicted before they were written")),
        _ if reached => (0, "success".into()),
        reason => (1, format!("deadline not reached: {}", json::stop_reason(reason))),
    };
    (code, message, Some(report.clone()))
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
        let trace = TraceConfig { filter: EventFilter::default(), enabled: true };
        session.configure_trace(key, trace).map_err(admission)?;
    }
    let press = spec.press_start_at.map(|at| {
        let hold = spec.press_hold.unwrap_or(VirtualDuration(250_000_000));
        Injection { when: Landing::At(at), input: Input::Button { id: "start".into(), hold } }
    });
    let mut pending_press = None;
    if let Some(press) = press.clone() {
        pending_press = Some(session.inject(key, press).map_err(admission)?);
    }
    let started = session.start(key).map_err(|e| exit(3, format!("run failure: the backend did not load: {e}")))?;
    debug_assert_eq!(started.state, SessionState::Paused);
    let request = RunUntil { deadline: end, ..RunUntil::default() };
    let mut ticket = session.run_until(key, request.clone()).map_err(admission)?;
    let began = Instant::now();
    let mut paused_once = false;
    loop {
        output.drain(session, key)?;
        let progress = session.poll_run(ticket).map_err(|e| exit(3, format!("run failure: {e}")))?;
        let clock = match progress {
            RunProgress::Complete(report) => {
                if let Some(ticket) = pending_press {
                    let status = session.poll_injection(ticket).map_err(admission)?;
                    if let InjectionStatus::Rejected(error) = status {
                        return Err(config_error(format!("the Start/Clean press was rejected: {error}")));
                    }
                }
                return Ok(report);
            }
            RunProgress::Running(clock) => clock,
        };
        if spec.wall_limit.is_some_and(|limit| began.elapsed() >= limit) {
            let report = session.pause(key, PauseCause::WallLimit).map_err(|e| exit(3, format!("run failure: {e}")))?;
            return Ok(report);
        }
        // Diagnostic: pause once at a virtual time, hold, and carry on. The
        // run's results must not change.
        if let (Some(at), false) = (spec.pause_at, paused_once) {
            if clock.committed >= at {
                paused_once = true;
                let report = session.pause(key, PauseCause::Requested).map_err(|e| exit(3, format!("run failure: {e}")))?;
                if !matches!(report.reason, StopReason::Paused(_)) {
                    return Ok(report);
                }
                eprintln!("sweepersim: paused at {:.3} s virtual (lower bound), holding", report.clock.committed.0 as f64 / 1e9);
                std::thread::sleep(spec.pause_hold.unwrap_or(Duration::from_secs(2)));
                output.drain(session, key)?;
                ticket = session.run_until(key, request.clone()).map_err(admission)?;
                continue;
            }
        }
        if let Some(ticket) = pending_press {
            if let InjectionStatus::Rejected(error) = session.poll_injection(ticket).map_err(admission)? {
                let _ = session.stop(key);
                return Err(config_error(format!("the Start/Clean press was rejected: {error}")));
            }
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
                .map(|(slot, file)| (slot.into(), crate::options::Filled { registers: false, file: file.into() }))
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
        let file = session_config(&spec(Some(S50_FILE))).map_err(|e| e.message).unwrap();
        assert_eq!(file.robot.sdf.to_str(), Some(S50_FILE));
        assert_eq!(robot_model(None).unwrap().id, "roborock_s50");
    }

    #[test]
    fn native_model_errors_are_reported() {
        let e = session_config(&spec(Some("nonsense"))).unwrap_err();
        assert!(e.message.contains("not a built-in model") && e.message.contains("not an existing file"), "{}", e.message);
    }

    #[test]
    fn the_usage_states_the_rule_of_the_option() {
        let words = |t: &str| t.split_whitespace().collect::<Vec<_>>().join(" ");
        assert!(words(crate::RUN_USAGE).contains(&words(sweepersim_engine::host::ROBOT_RULE)));
    }
}
