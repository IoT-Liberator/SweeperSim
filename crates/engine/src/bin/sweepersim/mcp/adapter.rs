// SPDX-License-Identifier: Apache-2.0
//! The tools: registrations, sessions, runs and what can be read back from
//! them. Simulation happens in the worker process (see `worker`), through the
//! same Session contract as `sweepersim run`.

use super::super::options::duration_ns;
use super::artifact::{self, valid_id, Artifact, KINDS};
use super::assert::{self, EVENT_KINDS};
use super::fail::{invalid, Answer, Fail};
use super::process::{path_text, Process, Scrub};
use super::render;
use super::resources::{RESOURCES, TEMPLATE};
use super::worker::CHUNK_MS;
use super::workspace::{TempDir, Workspace};
use crate::run_evaluation::{self, Record, Sample, COLUMNS};
use crate::scene::Scene;
use serde_json::{json, Map, Value};
use std::{collections::BTreeMap, path::PathBuf, sync::Arc, time::Duration};
use sweepersim_engine::host::{check, robot_facts, ImageKind, RobotFacts};
use sweepersim_engine::session::Removable;

mod artifacts;
mod batch;
mod conditions;
mod reading;
mod replay_child;
mod sessions;
mod stepping;
use conditions::*;
use replay_child::*;

/// The way on from a session whose firmware is gone or whose run is over.
const ENDED: &str = "The session has ended; session_reset starts it again.";
const LAYERS: [&str; 5] = ["truth", "sensors", "actuators", "board", "link"];
/// The example firmware beside the server, which is any robot.
const DEMO: &str = "minimal_universal";
/// The cleaning demo, each for the robot it says it is made for.
const SWEEPS: [&str; 2] = ["sweep_s50", "sweep_k10plus"];
const MAX_INPUTS: usize = 64;
/// Characters of one console line a reply carries.
const CONSOLE_LINE: usize = 16_000;
const MAX_SESSION_MS: u64 = 4 * 3_600_000;
const MAX_CALL_MS: u64 = 3_600_000;
const MAX_RUNS: usize = 32;
const MAX_ARTIFACTS: usize = 32;
const MAX_SCENES: usize = 32;
const MAX_SCENARIOS: usize = 32;
const BUTTONS: [&str; 4] = ["start", "dock", "spot", "cap"];

#[derive(Clone, Default)]
struct Options {
    /// `--processor SLOT=library:FILE`: the owner's firmware libraries.
    libraries: Vec<(String, String)>,
    workspace: Option<String>,
    allow_code: bool,
    unicorn: Option<String>,
    shim: Option<String>,
    worker: Option<String>,
    hang: u64,
    /// MCU images the owner declares to be their own: the only ones whose
    /// processor may be read back.
    own_mcu_images: Vec<PathBuf>,
}

/// What a session was made from; enough to make it again.
#[derive(Clone)]
struct Recipe {
    model: String,
    /// The link of a session in link mode, as given.
    link: Option<Value>,
    /// Where and how to record inputs, the path already resolved.
    record: Option<Value>,
    /// The libraries' persistent storage at time 0, by slot.
    storage: Stored,
    scene: Arc<Scene>,
    slots: BTreeMap<String, String>,
    start: Option<[f64; 3]>,
    duration_ms: Option<u64>,
    serial: bool,
    seed: u64,
    battery_soc: Option<f64>,
}

struct Live {
    token: String,
    generation: u64,
    state: &'static str,
    recipe: Recipe,
    record: Record,
    process: Option<Process>,
    board: bool,
    /// Virtual time at which the run in progress began.
    running_from: Option<u64>,
    last_stop: Value,
    last_error: Option<Value>,
    tickets: Vec<Value>,
    journal: Vec<Value>,
    /// The persistent storage as the session left it.
    stored: Stored,
    /// Host time and virtual time of the last run started with wait=false.
    started: Option<std::time::Instant>,
    last_wall: Option<(u64, u64)>,
}

#[derive(Clone)]
struct Run {
    recipe: Recipe,
    record: Record,
    journal: Vec<Value>,
}

type Stored = BTreeMap<String, Arc<Vec<u8>>>;

/// The file the engine keeps a slot's persistent storage in.
fn stored_file(slot: &str) -> String {
    format!("{slot}.bin")
}

/// A robot the owner allowed at launch.
#[derive(Clone)]
struct Model {
    facts: RobotFacts,
    /// What the worker is given: an id, or the owner's file.
    source: String,
    builtin: bool,
}

pub struct Adapter {
    options: Options,
    models: Vec<Model>,
    workspace: Workspace,
    artifacts: BTreeMap<String, Artifact>,
    scenes: BTreeMap<String, Arc<Scene>>,
    current: Option<Live>,
    runs: Vec<(String, Run)>,
    sessions_made: u64,
    runs_made: u64,
    tickets_made: u64,
}

/// Runs while a command executes: progress and cancellation belong to the
/// wire layer. Returns true to ask for a pause.
pub type Tick<'a> = dyn FnMut(u64, u64) -> bool + 'a;

fn envelope(live: &Live) -> Value {
    json!({"session":live.token,"generation":live.generation.to_string(),"state":live.state,
        "clock":{"committed_ns":live.record.t_ns.to_string()}})
}

fn state_of(name: &str) -> &'static str {
    ["created", "paused", "running", "stopped"]
        .into_iter()
        .find(|s| *s == name)
        .unwrap_or("failed")
}

fn error_fail(error: &Value, scrub: &Scrub) -> Fail {
    const CODES: [&str; 6] = [
        "invalid_state",
        "invalid_argument",
        "unsupported",
        "firmware_error",
        "limit_exceeded",
        "backend_failure",
    ];
    let code = CODES
        .into_iter()
        .find(|c| error["code"] == *c)
        .unwrap_or("backend_failure");
    let fail = Fail::new(
        code,
        scrub.error(
            error["message"]
                .as_str()
                .unwrap_or("Backend operation failed."),
        ),
    );
    match code {
        _ if error["hint"].is_string() => {
            fail.hint(scrub.error(error["hint"].as_str().unwrap_or_default()))
        }
        "firmware_error" => fail.hint(
            "The library was rejected or returned an error. A firmware library exports sweepersim_firmware (sweepersim://abi/sweepersim_firmware.h), a register library sweepersim_register_library_v1_* (sweepersim://abi/sweepersim_registers.h). The message says what went wrong.",
        ),
        _ => fail,
    }
}

impl Adapter {
    pub fn launch(args: &[String]) -> Result<Self, &'static str> {
        const USAGE: &str = "mcp --robot ID|FILE.sdf [--robot ID|FILE.sdf]... [--processor SLOT=library:FILE]... [--workspace DIR [--allow-code]] [--unicorn-library FILE --shim-dir DIR [--unicorn-worker FILE]] [--hang-timeout-s N] [--own-mcu-image FILE]...";
        let mut options = Options {
            hang: 10,
            ..Options::default()
        };
        let mut robots = Vec::new();
        let mut args = args.iter();
        while let Some(key) = args.next() {
            if key == "--allow-code" {
                options.allow_code = true;
                continue;
            }
            let value = args.next().filter(|v| !v.is_empty()).ok_or(USAGE)?.clone();
            if key == "--own-mcu-image" {
                let path = PathBuf::from(value)
                    .canonicalize()
                    .ok()
                    .filter(|p| p.is_file())
                    .ok_or("--own-mcu-image is not a file")?;
                options.own_mcu_images.push(path);
                continue;
            }
            if key == "--robot" {
                robots.push(value);
                continue;
            }
            if key == "--processor" {
                let (slot, file) = value
                    .split_once("=library:")
                    .filter(|(slot, _)| valid_id(slot))
                    .ok_or(USAGE)?;
                if options.libraries.iter().any(|(given, _)| given == slot) {
                    return Err("a processor is given twice");
                }
                options.libraries.push((slot.to_owned(), file.to_owned()));
                continue;
            }
            let target = match key.as_str() {
                "--workspace" => &mut options.workspace,
                "--unicorn-library" => &mut options.unicorn,
                "--shim-dir" => &mut options.shim,
                "--unicorn-worker" => &mut options.worker,
                "--hang-timeout-s" => {
                    options.hang = value
                        .parse()
                        .ok()
                        .filter(|v| (1..=600).contains(v))
                        .ok_or(USAGE)?;
                    continue;
                }
                _ => return Err(USAGE),
            };
            if target.replace(value).is_some() {
                return Err(USAGE);
            }
        }
        // The owner names the robots; a bare `sweepersim mcp` stays an error.
        // A built-in id is that robot; any other value is a description file
        // of the owner's.
        if robots.is_empty() {
            return Err(USAGE);
        }
        let mut models: Vec<Model> = Vec::new();
        for value in robots {
            let model = if sweepersim_robot_catalog::by_name(&value).is_some() {
                let facts = robot_facts(&value).map_err(|_| "a built-in robot failed to load")?;
                Model {
                    facts,
                    source: value,
                    builtin: true,
                }
            } else {
                let path = PathBuf::from(&value)
                    .canonicalize()
                    .ok()
                    .filter(|p| p.is_file())
                    .ok_or(concat!(
                        "--robot takes ",
                        sweepersim_robot_catalog::id_list!(),
                        " or a robot description file"
                    ))?;
                let source = path_text(&path);
                let facts =
                    robot_facts(&source).map_err(|_| "the robot description file does not load")?;
                if sweepersim_robot_catalog::by_name(&facts.id).is_some() {
                    return Err("a robot file must not carry the name of a built-in model");
                }
                Model {
                    facts,
                    source,
                    builtin: false,
                }
            };
            if models.iter().any(|m| m.facts.id == model.facts.id) {
                return Err("the same robot is named twice");
            }
            models.push(model);
        }
        let workspace = Workspace::new(options.workspace.as_deref())?;
        let mut artifacts = BTreeMap::new();
        let beside = |name: &str| {
            let file = format!(
                "{}{name}{}",
                std::env::consts::DLL_PREFIX,
                std::env::consts::DLL_SUFFIX
            );
            std::env::current_exe()
                .ok()
                .map(|e| e.with_file_name(file))
                .filter(|p| p.is_file())
        };
        for id in SWEEPS.into_iter().chain([DEMO]) {
            if let Some(path) = beside(id) {
                let artifact = Artifact {
                    kind: "firmware_library",
                    path,
                    kernel: None,
                    tree: None,
                    initrd: None,
                    origin: "builtin",
                };
                artifacts.insert(id.to_owned(), artifact);
            }
        }
        for (slot, value) in &options.libraries {
            let path = PathBuf::from(value)
                .canonicalize()
                .ok()
                .filter(|p| p.is_file())
                .ok_or("registered assets unavailable. Check the trusted libraries")?;
            let artifact = Artifact {
                kind: "firmware_library",
                path,
                kernel: None,
                tree: None,
                initrd: None,
                origin: "owner",
            };
            artifacts.insert(format!("owner_{slot}"), artifact);
        }
        for (i, path) in options.own_mcu_images.iter().enumerate() {
            let id = if i == 0 {
                "owner_mcu_image".to_owned()
            } else {
                format!("owner_mcu_image{}", i + 1)
            };
            artifacts.insert(
                id,
                Artifact {
                    kind: "mcu_image",
                    path: path.clone(),
                    kernel: None,
                    tree: None,
                    initrd: None,
                    origin: "owner",
                },
            );
        }
        let scenes = Scene::builtins()
            .into_iter()
            .map(|s| (s.id.clone(), Arc::new(s)))
            .collect();
        Ok(Self {
            models,
            options,
            workspace,
            artifacts,
            scenes,
            current: None,
            runs: Vec::new(),
            sessions_made: 0,
            runs_made: 0,
            tickets_made: 0,
        })
    }

    pub fn call(&mut self, name: &str, args: &Value, tick: &mut Tick) -> Answer<Value> {
        self.pump();
        match name {
            "sim_catalog" => self.catalog(args),
            "session_create" => self.create(args),
            "session_status" => self.status(args),
            "session_start" => self.session_start(args, tick),
            "sim_step" => self.sim_step(args, tick),
            "sim_run" => self.sim_run(args, tick),
            "sim_pause" => self.sim_pause(args),
            "input_send" => self.input_send(args),
            "robot_state" => self.robot_state(args),
            "session_reset" => self.session_reset(args),
            "session_close" => self.session_close(args),
            "session_replay" => self.replay(args, tick),
            "batch_run" => self.batch(args, tick),
            "events_read" => self.events(args),
            "console_read" => self.console(args),
            "telemetry_query" => self.telemetry(args),
            "render" => self.render(args),
            "run_evaluate" => self.evaluate(args),
            "run_compare" => self.compare(args),
            "run_export" if args["what"] == "steps" => self.export_steps(args, tick),
            "run_export" => self.export(args),
            "firmware_register" => self.register(args),
            "firmware_replay" => self.firmware_replay(args),
            "mcu_inspect" => self.inspect(args, tick),
            "firmware_template" => self.template(args),
            "scene_register" => self.register_scene(args),
            "resource_read" => self.resource_read(args),
            _ => Err(Fail::new(
                "unsupported",
                "Operation is unsupported by this profile.",
            )),
        }
    }

    fn session_start(&mut self, args: &Value, tick: &mut Tick) -> Answer<Value> {
        let live = self.idle(args)?;
        if live.state != "created" {
            return Err(
                Fail::new("invalid_state", "Operation is unavailable in this state.")
                    .hint("The session has already started."),
            );
        }
        self.exchange(json!({"op":"start"}), tick)?;
        Ok(envelope(self.current.as_ref().expect("open")))
    }

    fn sim_pause(&mut self, args: &Value) -> Answer<Value> {
        let live = self.live(args)?;
        if let (Some(_), Some(process)) = (live.running_from, live.process.as_mut()) {
            process.send(&json!({"op":"pause"}));
            let done = process.wait(&mut live.record, &mut |_| false);
            let from = live.running_from.take().unwrap_or(0);
            match done {
                Ok(done) => Self::land_run(live, from, done)?,
                Err(fail) => {
                    live.state = "failed";
                    live.process = None;
                    live.last_error = Some(fail.json());
                    return Err(fail);
                }
            }
        }
        let mut reply = envelope(live);
        reply["stop"] = live.last_stop.clone();
        if let Some((spent, advanced)) = live.last_wall {
            stamp(&mut reply, spent, advanced);
        }
        Ok(reply)
    }

    fn input_send(&mut self, args: &Value) -> Answer<Value> {
        let live = self.idle(args)?;
        let (board, scene) = (live.board, live.recipe.scene.clone());
        let now = self
            .current
            .as_ref()
            .map_or(0, |l| l.record.t_ns / 1_000_000);
        let at = args["at_ms"].as_u64();
        if at.is_some_and(|at| at < now) {
            return Err(invalid(format!(
                "at_ms is in the past: virtual time is {now} ms."
            )));
        }
        let input = build_input(
            args,
            &["session", "generation", "kind"],
            board,
            &scene,
            &self.facts(),
        )?;
        let ticket = self.send_input(input)?;
        let mut reply = envelope(self.current.as_ref().expect("open"));
        reply["ticket"] = json!(ticket);
        // When it will act: the start of that step.
        reply["at_ms"] = json!(at.unwrap_or(now));
        Ok(reply)
    }

    fn robot_state(&mut self, args: &Value) -> Answer<Value> {
        let live = self.live(args)?;
        if live.state == "created" {
            return Err(
                Fail::new("invalid_state", "Operation is unavailable in this state.")
                    .hint("Call session_start first."),
            );
        }
        let mut reply = envelope(live);
        let truth = &live.record.observation["truth"];
        let pose = [
            truth["position_m"][0].as_f64(),
            truth["position_m"][1].as_f64(),
            truth["rpy_rad"][2].as_f64(),
        ];
        if let [Some(x), Some(y), Some(yaw)] = pose {
            let asked = args["layers"]
                .as_array()
                .is_none_or(|l| l.iter().any(|v| v == "truth"));
            if let Some(dock) = live.record.dock_error([x, y, yaw]).filter(|_| asked) {
                reply["dock"] = dock;
            }
        }
        for layer in LAYERS {
            let wanted = args["layers"]
                .as_array()
                .is_none_or(|l| l.iter().any(|v| v == layer));
            // Only a session with a link has that layer at all.
            if wanted && (layer != "link" || !live.record.observation[layer].is_null()) {
                reply[layer] = live.record.observation[layer].clone();
            }
        }
        Ok(reply)
    }

    fn session_reset(&mut self, args: &Value) -> Answer<Value> {
        let live = self.live(args)?;
        let (token, generation, recipe, started) = (
            live.token.clone(),
            live.generation + 1,
            live.recipe.clone(),
            live.state != "created",
        );
        let mut recipe = recipe;
        let previous = self.retire().map(|(old, id)| {
            // Flash survives a reset; a session that crashed keeps what it began with.
            recipe.storage.extend(old.stored);
            id
        });
        self.open(recipe, started, generation, token)?;
        let live = self.current.as_ref().expect("open");
        let mut reply = envelope(live);
        reply["artifacts"] = live.record.artifacts.clone();
        reply["previous_run"] = json!(previous);
        Ok(reply)
    }

    fn session_close(&mut self, args: &Value) -> Answer<Value> {
        self.live(args)?;
        let (live, run) = self.retire().expect("checked");
        let mut reply = envelope(&live);
        reply["run"] = json!(run);
        Ok(reply)
    }

    fn resource_read(&mut self, args: &Value) -> Answer<Value> {
        let (mime, text) = self.resource(args["uri"].as_str().unwrap_or(""))?;
        let offset = args["offset"].as_u64().unwrap_or(0) as usize;
        let limit = args["limit"].as_u64().unwrap_or(24_000) as usize;
        let part: String = text.chars().skip(offset).take(limit).collect();
        let total = text.chars().count();
        let next = offset + part.chars().count();
        let mut reply = json!({"uri":args["uri"],"mime":mime,"text":part,"total_chars":total});
        if next < total {
            reply["next_offset"] = json!(next);
        }
        Ok(reply)
    }
}

/// One entry of the catalog's robot list. An owner's description file is not
/// given out; only what is said here about it.
fn describe(model: &Model) -> Value {
    let f = &model.facts;
    let lidar = f
        .lidar
        .map(|(bins, range, hz)| json!({"bins":bins,"range_m":range,"turns_per_s":hz}));
    let mut entry = json!({"id":f.id,"firmware_libraries":true,"board_sessions":f.board,
        "processors":if f.direct { 1 } else { 2 },
        "body_radius_m":f.radius_m,"lidar":lidar,"floor_sensors":f.floor_sensors.len(),"charging":f.charging});
    if !f.commands.is_empty() {
        let commands = f
            .commands
            .iter()
            .map(|c| json!({"id":c.id,"title":c.title.text()}));
        entry["commands"] = commands.collect();
    }
    if model.builtin {
        entry["model"] = json!(format!("sweepersim://robot/{}.sdf", f.id));
    } else {
        entry["origin"] = json!("owner");
    }
    if f.direct {
        entry["not_modelled"] = json!(not_modelled(f));
    }
    entry
}

/// What a direct-AP robot's session does not provide.
fn not_modelled(f: &RobotFacts) -> Vec<&'static str> {
    let mut list = vec![
        "floor receiver ADC codes",
        "wall sensor ADC code",
        "scanner motor control",
        "brushes and fan in the physics",
        "processor link (one processor)",
        "board sessions",
        "magnetometer",
        "breakpoints",
    ];
    for (missing, what) in [
        (!f.battery, "battery"),
        (!f.charging, "charger and charging station"),
        (!f.dock_ir, "dock infrared"),
        (!f.wheel_currents, "wheel motor currents"),
        (!f.fan_tach, "fan tachometer"),
        (
            !f.removable_parts.contains(&Removable::DustBin),
            "dust bin switch",
        ),
        (!f.cap_switch, "turret cap switch in the physics"),
        (f.lidar.is_none(), "lidar"),
    ] {
        if missing {
            list.push(what);
        }
    }
    list
}

fn no_code() -> Fail {
    Fail::new("permission_denied", "Running client code is disabled on this server.")
        .hint("The owner starts it with --workspace DIR --allow-code. Until then only the built-in artifacts run.")
}

fn dead(error: Option<&Value>) -> Fail {
    let mut fail = Fail::new(
        "invalid_state",
        "The session's firmware has failed; it cannot run further.",
    )
    .hint("Its recording is still readable. session_reset loads the current build again.");
    if let Some(error) = error {
        fail = fail.details(json!({"failure":error}));
    }
    fail
}

fn wall_ms(began: std::time::Instant) -> u64 {
    u64::try_from(began.elapsed().as_millis()).unwrap_or(u64::MAX)
}

/// Host time and virtual seconds per host second.
fn stamp(reply: &mut Value, spent_ms: u64, virtual_ms: u64) {
    reply["wall_ms"] = json!(spent_ms);
    reply["wall_rate"] = json!(run_evaluation::round(
        virtual_ms as f64 / spent_ms.max(1) as f64
    ));
}

/// Equal runs have equal digests: samples, events and console, no wall time.
fn digest_of(record: &Record) -> String {
    let mut text = String::new();
    for s in &record.samples {
        for v in s.values() {
            text.push_str(&v.to_bits().to_string());
            text.push(',');
        }
        text.push('\n');
    }
    for e in &record.events {
        // Ticket names count across the server's life, not the run's.
        if e["kind"] == "input_applied" {
            text.push_str(&e["t_ns"].to_string());
        } else {
            text.push_str(&e.to_string());
        }
    }
    for (_, line) in &record.lines {
        text.push_str(line);
        text.push('\n');
    }
    artifact::digest(text.as_bytes())
}

#[cfg(test)]
mod tests {
    use super::{DEMO, SWEEPS};

    #[test]
    fn the_examples_offered_are_those_the_packages_bring() {
        let packaged: Vec<&str> = include_str!("../../../../../../examples/packaged-libraries.txt")
            .lines()
            .filter(|line| !line.is_empty() && !line.starts_with('#'))
            .collect();
        assert_eq!(
            packaged,
            SWEEPS.into_iter().chain([DEMO]).collect::<Vec<_>>()
        );
    }
}
