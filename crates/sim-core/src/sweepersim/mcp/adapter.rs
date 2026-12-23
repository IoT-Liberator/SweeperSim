//! The tools: registrations, sessions, runs and what can be read back from
//! them. Simulation happens in the worker process (see `worker`), through the
//! same Session contract as `sweepersim run`.

use super::super::options::duration_ns;
use s50_runtime::host::{robot_facts, RobotFacts};
use super::library::{
    invalid, valid_id, Answer, Artifact, Fail, Scene, TempDir, Workspace, DOCK_TEMPLATE, KINDS, RESOURCES, TEMPLATE, V2_TEMPLATE,
};
use super::process::{path_text, Process, Scrub};
use super::assert;
use super::record::{self, Record, COLUMNS};
use super::render;
use super::worker::CHUNK_MS;
use serde_json::{json, Map, Value};
use std::{collections::BTreeMap, path::PathBuf, sync::Arc, time::Duration};

#[path = "adapter/batch.rs"]
mod batch;

const MODEL: &str = "roborock_s50";
const LAYERS: [&str; 5] = ["truth", "sensors", "actuators", "board", "link"];
/// Public built-in models software in the loop can drive. Boards, the demo
/// libraries and the dock belong to the S50.
const MODELS: [&str; 3] = [MODEL, "roborock_s6_pure", "xiaomi_mijia_g1_mjstg1"];
const DEMO: &str = "sweepersim_fw_s50";
const MAX_INPUTS: usize = 64;
/// Characters of one console line a reply carries.
const CONSOLE_LINE: usize = 16_000;
const MAX_SESSION_MS: u64 = 4 * 3_600_000;
const MAX_CALL_MS: u64 = 3_600_000;
const MAX_RUNS: usize = 32;
const MAX_ARTIFACTS: usize = 32;
const MAX_SCENES: usize = 32;
const MAX_SCENARIOS: usize = 32;
const BUTTONS: [&str; 4] = ["start", "dock", "spot", "lds_bumper"];

#[derive(Clone, Default)]
struct Options {
    ap: Option<String>,
    mcu: Option<String>,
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
    strict: bool,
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

type Stored = BTreeMap<&'static str, Arc<Vec<u8>>>;
const STORED: [(&str, &str); 2] = [("ap", "ap.bin"), ("mcu", "mcu.bin")];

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
    ["created", "paused", "running", "stopped"].into_iter().find(|s| *s == name).unwrap_or("failed")
}

fn error_fail(error: &Value, scrub: &Scrub) -> Fail {
    const CODES: [&str; 6] = ["invalid_state", "invalid_argument", "unsupported", "firmware_error", "limit_exceeded", "backend_failure"];
    let code = CODES.into_iter().find(|c| error["code"] == *c).unwrap_or("backend_failure");
    let fail = Fail::new(code, scrub.error(error["message"].as_str().unwrap_or("Backend operation failed.")));
    match code {
        "firmware_error" => fail.hint(
            "The library was rejected or returned an error. It must export s50_sil_v1_create/step/destroy (or sweepersim_node_v1_*), create must return non-null for its role, step must return 0, and Actuation must keep abi and size, use only flags 1 and 2, and hold finite values with duty in -1..1. See resource sweepersim://abi/sil.h.",
        ),
        _ => fail,
    }
}

impl Adapter {
    pub fn launch(args: &[String]) -> Result<Self, &'static str> {
        const USAGE: &str = "mcp --robot roborock_s50|FILE.sdf [--robot FILE.sdf]... [--navigation-library FILE --mcu-library FILE] [--workspace DIR [--allow-code]] [--unicorn-library FILE --shim-dir DIR [--unicorn-worker FILE]] [--hang-timeout-s N] [--own-mcu-image FILE]...";
        let mut options = Options { hang: 10, ..Options::default() };
        let mut robots = Vec::new();
        let mut args = args.iter();
        while let Some(key) = args.next() {
            if key == "--allow-code" {
                options.allow_code = true;
                continue;
            }
            let value = args.next().filter(|v| !v.is_empty()).ok_or(USAGE)?.clone();
            if key == "--own-mcu-image" {
                let path = PathBuf::from(value).canonicalize().ok().filter(|p| p.is_file()).ok_or("--own-mcu-image is not a file")?;
                options.own_mcu_images.push(path);
                continue;
            }
            if key == "--robot" {
                robots.push(value);
                continue;
            }
            let target = match key.as_str() {
                "--navigation-library" => &mut options.ap,
                "--mcu-library" => &mut options.mcu,
                "--workspace" => &mut options.workspace,
                "--unicorn-library" => &mut options.unicorn,
                "--shim-dir" => &mut options.shim,
                "--unicorn-worker" => &mut options.worker,
                "--hang-timeout-s" => {
                    options.hang = value.parse().ok().filter(|v| (1..=600).contains(v)).ok_or(USAGE)?;
                    continue;
                }
                _ => return Err(USAGE),
            };
            if target.replace(value).is_some() {
                return Err(USAGE);
            }
        }
        // The owner names the robots; a bare `sweepersim mcp` stays an error.
        // `roborock_s50` stands for the public built-ins; any other robot is a
        // description file of the owner's.
        if robots.is_empty() {
            return Err(USAGE);
        }
        let mut models: Vec<Model> = Vec::new();
        for value in robots {
            let new: Vec<Model> = if value == MODEL {
                MODELS
                    .into_iter()
                    .map(|id| Ok(Model { facts: robot_facts(id)?, source: id.into(), builtin: true }))
                    .collect::<Result<_, String>>()
                    .map_err(|_| "a built-in robot failed to load")?
            } else {
                let path = PathBuf::from(&value)
                    .canonicalize()
                    .ok()
                    .filter(|p| p.is_file())
                    .ok_or("--robot takes roborock_s50 or a robot description file")?;
                let source = path_text(&path);
                let facts = robot_facts(&source).map_err(|_| "the robot description file does not load")?;
                if MODELS.contains(&facts.id.as_str()) {
                    return Err("a robot file must not carry the name of a built-in model");
                }
                vec![Model { facts, source, builtin: false }]
            };
            for model in new {
                if models.iter().any(|m| m.facts.id == model.facts.id) {
                    return Err("the same robot is named twice");
                }
                models.push(model);
            }
        }
        let workspace = Workspace::new(options.workspace.as_deref())?;
        let mut artifacts = BTreeMap::new();
        let beside = |name: &str| {
            let file = format!("{}{name}{}", std::env::consts::DLL_PREFIX, std::env::consts::DLL_SUFFIX);
            std::env::current_exe().ok().map(|e| e.with_file_name(file)).filter(|p| p.is_file())
        };
        for (id, file, kind) in [
            (DEMO, DEMO, "sil_library"),
            ("native_firmware_example", "native_firmware_example", "sil_library"),
            ("sweepersim_fw_s50_node", DEMO, "node_library"),
            ("sweepersim_node_s50_ap", "sweepersim_node_s50_ap", "node_library"),
        ] {
            if let Some(path) = beside(file) {
                artifacts.insert(id.to_owned(), Artifact { kind, path, kernel: None, origin: "builtin" });
            }
        }
        if options.ap.is_some() != options.mcu.is_some() {
            return Err("supply AP and MCU libraries for S50");
        }
        for (id, value) in [("owner_ap", &options.ap), ("owner_mcu", &options.mcu)] {
            if let Some(value) = value {
                let path = PathBuf::from(value)
                    .canonicalize()
                    .ok()
                    .filter(|p| p.is_file())
                    .ok_or("registered assets unavailable. Check the trusted libraries")?;
                artifacts.insert(id.into(), Artifact { kind: "sil_library", path, kernel: None, origin: "owner" });
            }
        }
        for (i, path) in options.own_mcu_images.iter().enumerate() {
            let id = if i == 0 { "owner_mcu_image".to_owned() } else { format!("owner_mcu_image{}", i + 1) };
            artifacts.insert(id, Artifact { kind: "mcu_image", path: path.clone(), kernel: None, origin: "owner" });
        }
        let scenes = Scene::builtins().into_iter().map(|s| (s.id.clone(), Arc::new(s))).collect();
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

    fn model(&self, id: &Value) -> Answer<&Model> {
        self.models.iter().find(|m| *id == m.facts.id.as_str()).ok_or_else(|| {
            let known: Vec<&str> = self.models.iter().map(|m| m.facts.id.as_str()).collect();
            invalid("Unknown model.").hint(format!("Models: {}.", known.join(", ")))
        })
    }

    fn default_slots(&self, model: &Model) -> Value {
        // The demo and owner libraries are the S50's.
        if model.facts.direct {
            json!({})
        } else if self.artifacts.contains_key("owner_ap") {
            json!({"ap":"owner_ap","mcu":"owner_mcu"})
        } else {
            json!({"ap":DEMO,"mcu":DEMO})
        }
    }

    fn scrub(&self, dir: &std::path::Path, copies: &[(PathBuf, &'static str)]) -> Scrub {
        let mut list: Vec<(String, &'static str)> = copies.iter().map(|(p, name)| (path_text(p), *name)).collect();
        list.push((path_text(dir), "<session>"));
        for model in self.models.iter().filter(|m| !m.builtin) {
            list.push((model.source.clone(), "<robot>"));
        }
        for artifact in self.artifacts.values() {
            list.push((path_text(&artifact.path), "<artifact>"));
        }
        if let Ok(root) = self.workspace.root() {
            list.push((path_text(root), "<workspace>"));
        }
        if let Some(exe) = std::env::current_exe().ok().and_then(|e| e.parent().map(path_text)) {
            list.push((exe, "<server>"));
        }
        if let Ok(home) = std::env::var("HOME") {
            list.push((home, "<home>"));
        }
        Scrub(list)
    }

    fn artifact(&self, id: &str) -> Answer<&Artifact> {
        self.artifacts.get(id).ok_or_else(|| {
            let known: Vec<&str> = self.artifacts.keys().map(String::as_str).collect();
            invalid("A slot names no registered artifact.")
                .hint(format!("Registered ids: {}. Add your own with firmware_register.", known.join(", ")))
        })
    }

    /// Start a worker for a recipe; the session is left in Created.
    fn spawn(&mut self, recipe: &Recipe) -> Answer<(Process, Record, bool)> {
        let dir = TempDir::new().map_err(|_| Fail::new("backend_failure", "Cannot create the session directory."))?;
        let scene_file = recipe.scene.materialize(&dir.0).map_err(|_| Fail::new("backend_failure", "Cannot write the scene."))?;
        let mut slots = Map::new();
        let mut described = Map::new();
        let mut copies = Vec::new();
        let mut kinds = Vec::new();
        for (slot, id) in &recipe.slots {
            let artifact = self.artifact(id)?;
            if artifact.origin == "client" && !self.options.allow_code {
                return Err(no_code());
            }
            let (spec, digest) = artifact.snapshot(&dir.0, slot)?;
            if let Some(path) = spec["path"].as_str() {
                copies.push((PathBuf::from(path), if slot == "ap" { "<ap artifact>" } else { "<mcu artifact>" }));
            }
            kinds.push((slot.as_str(), artifact.kind));
            described.insert(slot.clone(), json!({"id":id,"kind":artifact.kind,"digest":digest}));
            slots.insert(slot.clone(), spec);
        }
        let model = self.model(&json!(recipe.model))?;
        let direct = model.facts.direct;
        let sil = kinds.iter().filter(|(_, k)| *k == "sil_library").count();
        let fits = |slot: &str, kind: &str| match slot {
            "ap" => matches!(kind, "sil_library" | "node_library" | "linux_boot"),
            _ => matches!(kind, "sil_library" | "node_library" | "mcu_image"),
        };
        if direct {
            if recipe.slots.len() != 1 || !recipe.slots.contains_key("ap") || sil != 1 {
                return Err(invalid("This robot has one processor.")
                    .hint("Give slots {\"ap\": <sil_library>}; there is no mcu slot, board session or link."));
            }
        } else if kinds.len() != 2 || !kinds.iter().all(|(s, k)| fits(s, k)) || sil == 1 {
            return Err(invalid("These artifacts cannot share a robot.").hint(
                "Give both slots. Either two sil_library artifacts (the same one may serve both), or a board: ap = node_library or linux_boot, mcu = node_library or mcu_image.",
            ));
        }
        let board = sil == 0;
        if !board && recipe.serial {
            return Err(invalid("sync belongs to board sessions; software-in-the-loop sessions run step by step."));
        }
        if board && (recipe.link.is_some() || recipe.record.is_some()) {
            return Err(Fail::new("unsupported", "The link and recordings belong to software-in-the-loop sessions.")
                .hint("A board session's processors talk over the emulated UART."));
        }
        if recipe.link.is_some() && direct {
            return Err(Fail::new("unsupported", "A one-processor robot has no processor link."));
        }
        if board && recipe.model != MODEL {
            return Err(Fail::new("unsupported", "Board sessions are wired for roborock_s50 only."));
        }
        let linux = kinds.iter().any(|(_, k)| *k == "linux_boot");
        if linux && (self.options.unicorn.is_none() || self.options.shim.is_none()) {
            return Err(Fail::new("unsupported", "Emulated Linux is not available on this server.")
                .hint("The owner starts it with --unicorn-library FILE --shim-dir DIR (and unicorn-worker beside sweepersim)."));
        }
        if !board && recipe.duration_ms.is_some() {
            return Err(invalid("duration_ms belongs to board sessions; software-in-the-loop sessions run step by step."));
        }
        let duration_ns = board.then(|| recipe.duration_ms.unwrap_or(60_000) * 1_000_000);
        let storage = dir.0.join("storage");
        std::fs::create_dir(&storage).map_err(|_| Fail::new("backend_failure", "Cannot create the session directory."))?;
        for (slot, file) in STORED {
            if let Some(bytes) = recipe.storage.get(slot) {
                std::fs::write(storage.join(file), bytes.as_slice())
                    .map_err(|_| Fail::new("backend_failure", "Cannot write the persistent storage."))?;
            }
        }
        if board && recipe.strict {
            return Err(Fail::new("unsupported", "strict belongs to software-in-the-loop sessions; a board already is."));
        }
        let storage = (!board).then_some(storage);
        let init = json!({"robot":model.source,"link":recipe.link,"record":recipe.record,"strict":recipe.strict,"storage":storage,"scene":scene_file,"slots":slots,"start":recipe.start,"seed":recipe.seed,
            "serial":recipe.serial,"duration_ns":duration_ns,"battery_soc":recipe.battery_soc,
            "host":{"unicorn":self.options.unicorn,"shim":self.options.shim,"worker":self.options.worker}});
        let scrub = self.scrub(&dir.0, &copies);
        // A board may be silent while it loads; give it more time.
        let limit = Duration::from_secs(if board { self.options.hang * 6 } else { self.options.hang });
        let start = recipe.start.unwrap_or(recipe.scene.start);
        let mut record = Record::new(recipe.scene.clone(), start, Value::Object(described));
        if !model.builtin {
            record.radius = model.facts.radius_m;
        }
        let mut process = Process::spawn(dir, init, scrub, limit)?;
        let done = process.wait(&mut record, &mut |_| false)?;
        if let Some(error) = done.get("error") {
            return Err(error_fail(error, process.scrub()));
        }
        Ok((process, record, board))
    }

    /// Run one command to completion on the current session.
    fn exchange(&mut self, command: Value, tick: &mut Tick) -> Answer<Value> {
        let live = self.current.as_mut().expect("checked by the caller");
        let process = live.process.as_mut().ok_or_else(|| dead(live.last_error.as_ref()))?;
        process.send(&command);
        let from = live.record.t_ns;
        match process.wait(&mut live.record, &mut |r| tick(from, r.t_ns)) {
            Ok(done) => Self::landed(live, done),
            Err(fail) => {
                live.state = "failed";
                live.process = None;
                live.last_error = Some(fail.json());
                Err(fail)
            }
        }
    }

    fn landed(live: &mut Live, mut done: Value) -> Answer<Value> {
        live.state = state_of(done["state"].as_str().unwrap_or("failed"));
        live.record.t_ns = done["t"].as_u64().unwrap_or(live.record.t_ns);
        if let Some(observation) = done.get_mut("observation") {
            live.record.observation = observation.take();
        }
        for input in done["inputs"].as_array().into_iter().flatten() {
            match live.tickets.iter_mut().find(|t| t["ticket"] == input["ticket"]) {
                Some(t) => *t = input.clone(),
                None => live.tickets.push(input.clone()),
            }
        }
        if let (Some(error), Some(process)) = (done.get("error"), &live.process) {
            let fail = error_fail(error, process.scrub());
            if live.state == "failed" || matches!(fail.code, "firmware_error" | "limit_exceeded") {
                let at = live.record.t_ns as f64 / 1e9;
                let fail = Fail::new(fail.code, format!("{} (at {at:.3} s)", fail.message)).hint(fail.hint.unwrap_or_default());
                live.state = "failed";
                live.record.crash = Some(json!({"code":fail.code,"message":fail.message}));
                live.last_error = Some(fail.json());
                return Err(fail);
            }
            return Err(fail);
        }
        Ok(done)
    }

    /// Collect what an asynchronous run has produced.
    fn pump(&mut self) {
        let Some(live) = &mut self.current else { return };
        let (Some(from), Some(process)) = (live.running_from, &mut live.process) else { return };
        let outcome = process.poll(&mut live.record);
        match outcome {
            Ok(None) => {}
            Ok(Some(done)) => {
                live.running_from = None;
                match Self::landed(live, done.clone()) {
                    Ok(_) => live.last_stop = stop_of(&done, &[]),
                    Err(fail) => live.last_error = Some(fail.json()),
                }
                let advanced = (live.record.t_ns - from) / 1_000_000;
                live.journal.push(json!({"op":"run","ms":advanced}));
                live.last_wall = live.started.take().map(|began| (wall_ms(began), advanced));
            }
            Err(fail) => {
                live.running_from = None;
                live.state = "failed";
                live.process = None;
                live.last_error = Some(fail.json());
            }
        }
    }

    fn live(&mut self, args: &Value) -> Answer<&mut Live> {
        let live = self
            .current
            .as_mut()
            .filter(|l| args["session"] == l.token.as_str())
            .ok_or_else(|| Fail::new("unknown_session", "Session is absent or closed.").hint("session_status without arguments lists the open session."))?;
        if let Some(g) = args.get("generation") {
            if g.as_str() != Some(live.generation.to_string().as_str()) {
                return Err(Fail::new("stale", "Generation does not match.").hint(format!("The current generation is {}.", live.generation)));
            }
        }
        Ok(live)
    }

    fn idle(&mut self, args: &Value) -> Answer<&mut Live> {
        let live = self.live(args)?;
        if live.running_from.is_some() {
            return Err(Fail::new("invalid_state", "A run is in progress.").hint("Wait with session_status {wait_ms} or stop it with sim_pause."));
        }
        if live.process.is_none() {
            return Err(dead(live.last_error.as_ref()));
        }
        Ok(live)
    }

    /// The record a read refers to: the open session or a finished run.
    fn record(&self, args: &Value) -> Answer<&Record> {
        match (args.get("session"), args.get("run")) {
            (Some(s), None) => self
                .current
                .as_ref()
                .filter(|l| *s == l.token.as_str())
                .map(|l| &l.record)
                .ok_or_else(|| Fail::new("unknown_session", "Session is absent or closed.").hint("A closed session is read by the run id session_close returned.")),
            (None, Some(r)) => self.run(r.as_str().unwrap_or("")).map(|r| &r.record),
            _ => Err(invalid("Give exactly one of session or run.")),
        }
    }

    fn run(&self, id: &str) -> Answer<&Run> {
        self.runs.iter().find(|(name, _)| name == id).map(|(_, r)| r).ok_or_else(|| {
            let known: Vec<&str> = self.runs.iter().map(|(n, _)| n.as_str()).collect();
            Fail::new("unknown_run", "No such run.").hint(format!("Kept runs: {}.", known.join(", ")))
        })
    }

    fn keep(&mut self, run: Run) -> String {
        self.runs_made += 1;
        let id = format!("run{}", self.runs_made);
        self.runs.push((id.clone(), run));
        if self.runs.len() > MAX_RUNS {
            self.runs.remove(0);
        }
        id
    }

    /// Stop the worker and keep what the session recorded.
    fn retire(&mut self) -> Option<(Live, String)> {
        self.pump();
        let mut live = self.current.take()?;
        if let Some(mut process) = live.process.take() {
            if live.running_from.take().is_some() {
                process.send(&json!({"op":"pause"}));
                match process.wait(&mut live.record, &mut |_| false) {
                    Ok(done) => {
                        let _ = Self::landed(&mut live, done);
                    }
                    Err(_) => live.state = "failed",
                }
            }
            process.send(&json!({"op":"close"}));
            // The reply to close, then the console's last words.
            for _ in 0..2 {
                match process.wait(&mut live.record, &mut |_| false) {
                    Ok(done) if done.get("l").is_some() => break,
                    Ok(_) => {}
                    Err(_) => break,
                }
            }
            // Closing unloaded the libraries, which wrote their storage back.
            for (slot, file) in STORED {
                if let Ok(bytes) = std::fs::read(process.dir().join("storage").join(file)) {
                    live.stored.insert(slot, Arc::new(bytes));
                }
            }
        }
        if live.state != "failed" {
            live.state = "stopped";
        }
        let run = Run { recipe: live.recipe.clone(), record: live.record.clone(), journal: live.journal.clone() };
        let id = self.keep(run);
        Some((live, id))
    }

    fn recipe(&self, args: &Value) -> Answer<Recipe> {
        let model = self.model(&args["model"])?.facts.id.clone();
        let record = match args.get("record_inputs") {
            Some(spec) => {
                let path = self.workspace.target(spec["path"].as_str().unwrap_or(""))?;
                let (from, to) = (spec["from_ms"].as_u64().unwrap_or(0), spec["to_ms"].as_u64());
                if to.is_some_and(|to| to <= from) {
                    return Err(invalid("record_inputs: to_ms must be after from_ms."));
                }
                let mut record = spec.clone();
                record["path"] = json!(path);
                Some(record)
            }
            None => None,
        };
        if args.get("battery_soc").is_some() && !self.model(&args["model"])?.facts.charging {
            return Err(invalid("This robot models no battery: battery_soc would have no effect."));
        }
        let scene_id = args["scene"].as_str().unwrap_or("");
        let scene = self.scenes.get(scene_id).cloned().ok_or_else(|| {
            let known: Vec<&str> = self.scenes.keys().map(String::as_str).collect();
            invalid("No such scene.").hint(format!("Scenes: {}. Add one with scene_register.", known.join(", ")))
        })?;
        let mut slots = BTreeMap::new();
        for slot in ["ap", "mcu"] {
            if let Some(id) = args["slots"][slot].as_str() {
                self.artifact(id)?;
                slots.insert(slot.to_owned(), id.to_owned());
            }
        }
        if args.get("sync").is_some()
            && slots.values().all(|id| self.artifacts.get(id).is_some_and(|a| a.kind == "sil_library"))
        {
            return Err(invalid("sync belongs to board sessions; software-in-the-loop sessions run step by step."));
        }
        if let Some(faults) = args["link"]["faults"].as_array() {
            if faults.iter().any(|f| f.get("delay_ms").is_some() && f["kind"] != "delay" && f["kind"] != "reorder") {
                return Err(invalid("A link fault takes delay_ms only for kinds delay and reorder."));
            }
        }
        Ok(Recipe {
            model,
            link: args.get("link").cloned(),
            record,
            strict: args["strict"] == true,
            storage: Stored::new(),
            scene,
            slots,
            start: args.get("start_pose").map(triple).transpose()?,
            duration_ms: args["duration_ms"].as_u64(),
            serial: args["sync"] == "serial",
            seed: args["seed"].as_u64().unwrap_or(0),
            battery_soc: args["battery_soc"].as_f64(),
        })
    }

    fn open(&mut self, recipe: Recipe, start: bool, generation: u64, token: String) -> Answer<()> {
        let (process, record, board) = self.spawn(&recipe)?;
        self.current = Some(Live {
            token,
            generation,
            state: "created",
            recipe,
            record,
            process: Some(process),
            board,
            running_from: None,
            last_stop: Value::Null,
            last_error: None,
            tickets: Vec::new(),
            journal: Vec::new(),
            stored: Stored::new(),
            started: None,
            last_wall: None,
        });
        if start {
            if let Err(fail) = self.exchange(json!({"op":"start"}), &mut |_, _| false) {
                self.current = None;
                return Err(fail);
            }
        }
        Ok(())
    }

    fn create(&mut self, args: &Value) -> Answer<Value> {
        let recipe = self.recipe(args)?;
        if let Some(live) = &self.current {
            return Err(Fail::new("limit_exceeded", "One session, one robot at a time.")
                .hint(format!("Close session {} first; its recording stays readable as a run.", live.token)));
        }
        let token = format!("s{}", self.sessions_made + 1);
        self.open(recipe, args["start_now"] != false, 0, token)?;
        self.sessions_made += 1;
        let live = self.current.as_ref().expect("just opened");
        let mut reply = envelope(live);
        reply["artifacts"] = live.record.artifacts.clone();
        reply["mode"] = json!(if live.board { "board" } else { "sil" });
        reply["start_pose"] = json!(live.record.start);
        Ok(reply)
    }

    /// Advance the open session; `command` carries ms and conditions.
    fn advance(&mut self, ms: Option<u64>, until: Vec<Value>, tick: &mut Tick) -> Answer<Value> {
        let live = self.current.as_mut().expect("checked by the caller");
        if live.state != "paused" {
            return Err(Fail::new("invalid_state", "Operation is unavailable in this state.")
                .hint(if live.state == "created" { "Call session_start first." } else { "The session has ended; session_reset starts it again." }));
        }
        let from = live.record.t_ns;
        if ms.is_some_and(|ms| from / 1_000_000 + ms > MAX_SESSION_MS) {
            return Err(Fail::new("limit_exceeded", "A session covers at most 4 hours of virtual time."));
        }
        let done = self.exchange(json!({"op":"run","ms":ms,"until":until}), tick);
        let live = self.current.as_mut().expect("still open");
        let advanced = (live.record.t_ns - from) / 1_000_000;
        live.journal.push(json!({"op":"run","ms":advanced}));
        let done = done?;
        live.last_stop = stop_of(&done, &until);
        Ok(done)
    }

    /// The room a placed robot needs: the S50's nominal 0.17 m, else the
    /// shell of the owner's robot.
    fn clearance(&self) -> f64 {
        let model = self.current.as_ref().and_then(|l| self.models.iter().find(|m| m.facts.id == l.recipe.model));
        model.filter(|m| !m.builtin).map_or(0.17, |m| m.facts.radius_m)
    }

    fn send_input(&mut self, input: Value) -> Answer<String> {
        let live = self.current.as_mut().expect("checked by the caller");
        if live.tickets.len() >= MAX_INPUTS {
            return Err(Fail::new("limit_exceeded", "A session takes at most 64 inputs.").hint("session_reset starts over."));
        }
        let linked = live.recipe.link.is_some()
            || (live.recipe.strict && self.models.iter().any(|m| m.facts.id == live.recipe.model && !m.facts.direct));
        if input["fault"] == "processor_halt" && input["target"] == "mcu"
            && self.models.iter().any(|m| m.facts.id == live.recipe.model && m.facts.direct)
        {
            return Err(invalid("This robot has one processor: halt target ap."));
        }
        if input["fault"].as_str().is_some_and(|f| f.starts_with("link_")) && !linked {
            return Err(Fail::new("unsupported", "This session has no processor link.")
                .hint("Create it with a link argument (two processors, software in the loop)."));
        }
        self.tickets_made += 1;
        let ticket = format!("i{}", self.tickets_made);
        let mut command = input.clone();
        command["op"] = json!("input");
        command["ticket"] = json!(ticket);
        self.exchange(command, &mut |_, _| false)?;
        self.current.as_mut().expect("still open").journal.push(input);
        Ok(ticket)
    }

    fn status(&mut self, args: &Value) -> Answer<Value> {
        if args.get("session").is_none() {
            if args.get("wait_ms").is_some() {
                return Err(invalid("wait_ms needs session."));
            }
            let sessions: Vec<Value> = self.current.iter().map(envelope).collect();
            let runs: Vec<&str> = self.runs.iter().map(|(n, _)| n.as_str()).collect();
            let mut reply = json!({"sessions":sessions});
            if !runs.is_empty() {
                reply["runs"] = json!(runs);
            }
            return Ok(reply);
        }
        self.live(args)?;
        if let Some(wait) = args["wait_ms"].as_u64() {
            let until = std::time::Instant::now() + Duration::from_millis(wait.min(60_000));
            while self.current.as_ref().is_some_and(|l| l.running_from.is_some()) && std::time::Instant::now() < until {
                std::thread::sleep(Duration::from_millis(20));
                self.pump();
            }
        }
        let live = self.live(args)?;
        let mut reply = envelope(live);
        if let Some(ids) = args["input_tickets"].as_array() {
            let mut inputs = Vec::new();
            for id in ids {
                let ticket = live.tickets.iter().find(|t| t["ticket"] == *id);
                inputs.push(ticket.ok_or_else(|| Fail::new("unknown_ticket", "Input ticket does not belong to this session."))?.clone());
            }
            reply["inputs"] = Value::Array(inputs);
        }
        reply["digest"] = json!(digest_of(&live.record));
        reply["artifacts"] = live.record.artifacts.clone();
        if !live.last_stop.is_null() {
            reply["stop"] = live.last_stop.clone();
        }
        if let Some(error) = &live.last_error {
            reply["failure"] = error.clone();
        }
        if let Some((spent, advanced)) = live.last_wall {
            stamp(&mut reply, spent, advanced);
        }
        Ok(reply)
    }

    fn catalog(&self, args: &Value) -> Answer<Value> {
        let model = match args.get("model") {
            Some(id) => self.model(id)?,
            None => &self.models[0],
        };
        let chosen = model.facts.id.as_str();
        let artifacts: Vec<Value> = self
            .artifacts
            .iter()
            .map(|(id, a)| json!({"id":id,"kind":a.kind,"origin":a.origin}))
            .collect();
        let scenes: Vec<Value> = self.scenes.values().map(|s| s.summary()).collect();
        let mut reply = json!({
            "model":chosen,"profile":"native","slots":self.default_slots(model),"scene":"room","class":"synthetic",
            "buttons":BUTTONS,"step_ns":"1000000",
            "limits":{"sessions":1,"input_tickets":MAX_INPUTS,"ticks_per_step":10000,"ms_per_run":MAX_CALL_MS,
                "ms_per_session":MAX_SESSION_MS,"condition_resolution_ms":CHUNK_MS,"runs_kept":MAX_RUNS,
                "hang_timeout_s":self.options.hang,"batch_scenarios":MAX_SCENARIOS},
            "robots":self.models.iter().map(describe).collect::<Vec<_>>(),
            "slot_roles":{"ap":"application processor: navigation (SIL role 2)","mcu":"microcontroller: motors and sensors (SIL role 1)"},
            "docks":["sweepersim://dock/roborock_s50.sdf"],
            "sensors":["encoder pulses and rim speeds","IMU (gyro, accelerometer)","bumper left/right","4 floor (cliff) sensors","lidar rays","panel keys","lidar turret cap",
                "with the board I/O extension: dock infrared, wall-follow and cliff ADC codes, dock contact and pilot, battery and adapter, wheel currents, wheel drop, dust bin, fan tachometer"],
            "actuators":["left and right wheel duty","with the board I/O extension: main brush, side brush, fan, scanner motor, charging, 4 panel LEDs"],
            "faults":s50_runtime::host::fault_kinds().iter().map(|(kind, targets, values)| json!({"fault":kind,"targets":targets,"values":values})).collect::<Vec<_>>(),
            "not_modeled":["magnetometer in software in the loop","breakpoints","dust collection","communication faults between emulated processors on a board"],
            "link":{"modes":["direct (default)","framed serial link with faults, two-processor software-in-the-loop, v2 libraries"],"payload_max_bytes":240},
            "interfaces":{"v1":"s50_sil_v1_* and s50_sil_io_v1_step","v2":"sweepersim_sil_v2_*: robot config at create, link, storage","strict":"session_create strict: each processor gets only what it has on the real board"},
            "scenes":scenes,"artifacts":artifacts,
            "permissions":{"workspace":self.workspace.enabled(),"client_code":self.workspace.enabled() && self.options.allow_code,
                "emulated_linux":self.options.unicorn.is_some() && self.options.shim.is_some()},
            "next":"Read resource sweepersim://guide, sweepersim://firmware-interface and sweepersim://robot/roborock_s50/io (resource_read works too). firmware_template writes a starter crate; build it, firmware_register it, session_create, input_send start, sim_run, run_evaluate."
        });
        if model.facts.direct {
            reply["slot_roles"] = json!({"ap":"the one processor, SIL role 3: it commands the wheel duties itself"});
            reply["sensors"] = json!(["encoder pulses and rim speeds","IMU (gyro, accelerometer)","bumper left/right",
                format!("{} floor (cliff) sensors", model.facts.floor_sensors),"lidar rays, if the robot has a scanner","panel keys","lidar turret cap",
                "with the board I/O extension: wheel drop and the turret cap switch; everything else is flagged not modelled"]);
            reply["actuators"] = json!(["left and right wheel duty"]);
            reply["not_modeled"] = json!(not_modelled(&model.facts));
            reply["link"] = json!({"modes":[]});
            reply["docks"] = json!([]);
            reply["next"] = json!("Read sweepersim://guide and sweepersim://firmware-interface. Your library must accept role 3 (direct AP); register it and session_create with slots {\"ap\": id}.");
        }
        Ok(reply)
    }

    pub fn resources(&self) -> Vec<Value> {
        let mut list: Vec<Value> = RESOURCES
            .iter()
            .map(|r| json!({"uri":r.uri,"name":r.name,"description":r.description,"mimeType":r.mime}))
            .collect();
        for scene in self.scenes.values() {
            list.push(json!({"uri":format!("sweepersim://scene/{}", scene.id),"name":format!("Scene {}", scene.id),
                "description":scene.description,"mimeType":"text/plain"}));
            list.push(json!({"uri":format!("sweepersim://scene/{}.json", scene.id),"name":format!("Scene {} as data", scene.id),
                "description":"Walls, floor materials, thresholds, legs, overhangs, drops, soft furniture, dock and start, with a legend; the form scene_register takes.",
                "mimeType":"application/json"}));
        }
        list
    }

    pub fn resource(&self, uri: &str) -> Answer<(&'static str, String)> {
        if let Some(r) = RESOURCES.iter().find(|r| r.uri == uri) {
            return Ok((r.mime, r.text.to_owned()));
        }
        uri.strip_prefix("sweepersim://scene/")
            .and_then(|id| match id.strip_suffix(".json") {
                Some(id) => self.scenes.get(id).map(|s| ("application/json", s.json())),
                None => self.scenes.get(id).map(|s| ("text/plain", s.ascii())),
            })
            .ok_or_else(|| Fail::new("not_found", "No such resource.").hint("resources/list or sim_catalog name what exists."))
    }

    fn inspect(&mut self, args: &Value, tick: &mut Tick) -> Answer<Value> {
        let what = args["what"].as_str().unwrap_or("registers");
        if what == "registers" {
            only_without(args, &["address", "bytes"], "registers are read whole")?;
        }
        let own = self.options.own_mcu_images.clone();
        let live = self.idle(args)?;
        if !live.board {
            return Err(Fail::new("unsupported", "No processor is emulated in software in the loop."));
        }
        let image = live.recipe.slots.get("mcu").cloned().unwrap_or_default();
        let owned = self.artifacts.get(&image).is_some_and(|a| a.kind == "mcu_image" && own.contains(&a.path));
        if !owned {
            return Err(Fail::new("permission_denied", "This image may not be read back.").hint(
                "Only an MCU image the owner declared as their own at launch (--own-mcu-image FILE) can be inspected; vendor images never.",
            ));
        }
        let done = self.exchange(json!({"op":"inspect","what":what,"address":args["address"],"bytes":args["bytes"]}), tick)?;
        let mut reply = envelope(self.current.as_ref().expect("open"));
        for (key, value) in done["inspected"].as_object().into_iter().flatten() {
            reply[key] = value.clone();
        }
        Ok(reply)
    }

    fn register(&mut self, args: &Value) -> Answer<Value> {
        if !self.options.allow_code {
            return Err(no_code());
        }
        let id = args["id"].as_str().unwrap_or("");
        if !valid_id(id) {
            return Err(invalid("id must be 1-48 characters of a-z, 0-9, _ and -."));
        }
        if self.artifacts.get(id).is_some_and(|a| a.origin != "client") {
            return Err(invalid("This id belongs to the server or its owner; choose another."));
        }
        let kind = KINDS.into_iter().find(|k| args["kind"] == *k).expect("schema enum");
        let path = self.workspace.existing(args["path"].as_str().unwrap_or(""))?;
        let mut kernel = None;
        if kind == "linux_boot" {
            if !path.is_dir() {
                return Err(invalid("A linux_boot artifact is a directory with params, fex.bin, flat.cpio and app/start."));
            }
            let root = self.workspace.root()?;
            for name in ["params", "fex.bin", "flat.cpio", "app/start"] {
                let ok = path.join(name).canonicalize().is_ok_and(|p| p.starts_with(root) && p.is_file());
                if !ok {
                    return Err(invalid(format!("The boot directory lacks {name} (or it links outside the workspace).")));
                }
            }
            if std::fs::symlink_metadata(path.join("sid16.bin")).is_ok() {
                return Err(Fail::new("permission_denied", "Device identity files are not accepted; remove sid16.bin."));
            }
            let image = args["kernel"].as_str().ok_or_else(|| invalid("A linux_boot artifact needs kernel: your own ARM zImage or Image."))?;
            kernel = Some(self.workspace.existing(image)?);
        } else {
            if args.get("kernel").is_some() {
                return Err(invalid("kernel applies to linux_boot only."));
            }
            if !path.is_file() {
                return Err(invalid("The artifact path must be a file."));
            }
        }
        if self.artifacts.len() >= MAX_ARTIFACTS && !self.artifacts.contains_key(id) {
            return Err(Fail::new("limit_exceeded", "Too many artifacts; reuse an id."));
        }
        let artifact = Artifact { kind, path, kernel, origin: "client" };
        let dir = TempDir::new().map_err(|_| Fail::new("backend_failure", "Cannot create a temporary directory."))?;
        let (_, digest) = artifact.snapshot(&dir.0, "check")?;
        self.artifacts.insert(id.to_owned(), artifact);
        Ok(json!({"artifact":{"id":id,"kind":kind,"digest":digest},
            "note":"The file is read again at every session_create, session_reset, session_replay and batch scenario, so a rebuild needs no new registration."}))
    }

    /// `sweepersim replay` in its own process: the server never loads client code.
    fn firmware_replay(&mut self, args: &Value) -> Answer<Value> {
        let recording = self.workspace.existing(args["recording"].as_str().unwrap_or(""))?;
        let dir = TempDir::new().map_err(|_| Fail::new("backend_failure", "Cannot create a temporary directory."))?;
        let mut command = std::process::Command::new(
            std::env::current_exe().map_err(|_| Fail::new("backend_failure", "Cannot find the server's program."))?,
        );
        command.arg("replay").arg(&recording).arg("--json");
        let mut copies = vec![(recording.clone(), "<recording>")];
        for (slot, flag) in [("ap", "--navigation-library"), ("mcu", "--mcu-library")] {
            let Some(id) = args["slots"][slot].as_str() else { continue };
            let artifact = self.artifact(id)?;
            if artifact.kind != "sil_library" {
                return Err(invalid("A replay takes sil_library artifacts."));
            }
            if artifact.origin == "client" && !self.options.allow_code {
                return Err(no_code());
            }
            let (spec, _) = artifact.snapshot(&dir.0, slot)?;
            let path = PathBuf::from(spec["path"].as_str().unwrap_or(""));
            command.arg(flag).arg(&path);
            copies.push((path, "<artifact>"));
        }
        let scrub = self.scrub(&dir.0, &copies);
        let limit = Duration::from_secs(self.options.hang * 30);
        let began = std::time::Instant::now();
        let mut report = replay_child(command, &dir.0, limit, &scrub)?;
        // Steps are 1 ms each.
        let steps = report["compared"].as_u64().unwrap_or(0);
        stamp(&mut report, wall_ms(began), steps);
        Ok(report)
    }

    fn template(&mut self, args: &Value) -> Answer<Value> {
        let dir = args["directory"].as_str().unwrap_or("").trim_end_matches('/');
        let mut targets = Vec::new();
        let template = match args["variant"].as_str() {
            Some("dock") => DOCK_TEMPLATE,
            Some("v2") => V2_TEMPLATE,
            _ => TEMPLATE,
        };
        for (name, text) in template {
            let target = self.workspace.target(&format!("{dir}/{name}"))?;
            if target.exists() {
                return Err(invalid("The directory already holds these files; choose another."));
            }
            targets.push((target, format!("{dir}/{name}"), *text));
        }
        let mut written = Vec::new();
        for (target, name, text) in targets {
            std::fs::write(target, text).map_err(|_| Fail::new("io_error", "Cannot write the file."))?;
            written.push(name);
        }
        let file = format!("{}my_firmware{}", std::env::consts::DLL_PREFIX, std::env::consts::DLL_SUFFIX);
        Ok(json!({"files":written,
            "build":format!("cargo build --release   (in {dir}; no dependencies outside the directory)"),
            "register":{"id":"mine","kind":"sil_library","path":format!("{dir}/target/release/{file}")},
            "note":"One library serves both slots: slots {\"ap\":\"mine\",\"mcu\":\"mine\"}."}))
    }

    fn register_scene(&mut self, args: &Value) -> Answer<Value> {
        let id = args["id"].as_str().unwrap_or("");
        if !valid_id(id) {
            return Err(invalid("id must be 1-48 characters of a-z, 0-9, _ and -."));
        }
        if self.scenes.get(id).is_some_and(|s| s.class != "client") {
            return Err(invalid("This id belongs to a built-in scene."));
        }
        if self.scenes.len() >= MAX_SCENES && !self.scenes.contains_key(id) {
            return Err(Fail::new("limit_exceeded", "Too many scenes; reuse an id."));
        }
        let doc = match (args.get("scene"), args["path"].as_str()) {
            (Some(doc), None) => doc.clone(),
            (None, Some(name)) => {
                let path = self.workspace.existing(name)?;
                let text = std::fs::metadata(&path)
                    .ok()
                    .filter(|m| m.is_file() && m.len() < 4 << 20)
                    .and_then(|_| std::fs::read_to_string(&path).ok())
                    .ok_or_else(|| invalid("The scene file is not readable JSON of at most 4 MiB."))?;
                serde_json::from_str(&text).map_err(|_| invalid("The scene file is not JSON."))?
            }
            _ => return Err(invalid("Give exactly one of scene or path.")),
        };
        let scene = Scene::client(id, &doc)?;
        if !Scene::open(scene.at(scene.start[0], scene.start[1])) {
            return Err(invalid("The start pose is on a wall or outside the floor."));
        }
        let summary = scene.summary();
        let map = scene.ascii();
        self.scenes.insert(id.to_owned(), Arc::new(scene));
        Ok(json!({"scene_info":summary,"map":map}))
    }

    fn events(&self, args: &Value) -> Answer<Value> {
        let record = self.record(args)?;
        let after = args["after"].as_u64().unwrap_or(0) as usize;
        let limit = args["limit"].as_u64().unwrap_or(100) as usize;
        let kinds: Vec<&str> = args["kinds"].as_array().into_iter().flatten().filter_map(Value::as_str).collect();
        if kinds.iter().any(|k| !EVENT_KINDS.contains(k)) {
            return Err(invalid("No such event kind.").hint(format!("Kinds: {}.", EVENT_KINDS.join(", "))));
        }
        let mut items = Vec::new();
        let mut next = after;
        let mut more = false;
        for (i, event) in record.events.iter().enumerate().skip(after) {
            if !kinds.is_empty() && !kinds.iter().any(|k| event["kind"] == *k) {
                next = i + 1;
                continue;
            }
            if items.len() >= limit {
                more = true;
                break;
            }
            items.push(event.clone());
            next = i + 1;
        }
        Ok(json!({"events":items,"next":next,"more":more,"total":record.events.len(),"dropped":record.events_dropped}))
    }

    fn console(&self, args: &Value) -> Answer<Value> {
        let record = self.record(args)?;
        let total = record.lines.len();
        let limit = args["limit"].as_u64().unwrap_or(50) as usize;
        let needle = args["contains"].as_str();
        // Line numbers count every line ever printed.
        let base = record.lines_dropped as usize;
        let matching = |(_, (_, l)): &(usize, &(f64, String))| needle.is_none_or(|n| l.contains(n));
        let lines: Vec<(usize, &(f64, String))> = match args["after"].as_u64() {
            Some(after) => record.lines.iter().enumerate().skip((after as usize).saturating_sub(base)).filter(matching).take(limit).collect(),
            None => {
                let mut tail: Vec<_> = record.lines.iter().enumerate().rev().filter(matching).take(limit).collect();
                tail.reverse();
                tail
            }
        };
        let next = lines.last().map_or(args["after"].as_u64().unwrap_or(0) as usize, |(i, _)| i + base + 1);
        let shown: Vec<Value> = lines
            .iter()
            .map(|(i, (t, line))| {
                let mut cut: String = line.chars().take(CONSOLE_LINE).collect();
                let rest = line.chars().count().saturating_sub(CONSOLE_LINE);
                if rest > 0 {
                    cut.push_str(&format!(" [cut: {rest} more characters]"));
                }
                json!({"line":i + base,"t_ms":t,"text":cut})
            })
            .collect();
        Ok(json!({"lines":shown,"next":next,"total":total + base,"dropped":base}))
    }

    fn telemetry(&self, args: &Value) -> Answer<Value> {
        let record = self.record(args)?;
        let names: Vec<&str> = match args["fields"].as_array() {
            Some(list) => list.iter().filter_map(Value::as_str).collect(),
            None => vec!["x", "y", "yaw", "wheel_left", "wheel_right", "bumper"],
        };
        let columns: Vec<usize> = names
            .iter()
            .map(|n| COLUMNS.iter().position(|c| c == n))
            .collect::<Option<_>>()
            .ok_or_else(|| invalid("Unknown field.").hint(format!("Fields: {}.", COLUMNS.join(", "))))?;
        let from = args["from_ms"].as_f64().unwrap_or(0.0);
        let to = args["to_ms"].as_f64().unwrap_or(f64::MAX);
        let selected: Vec<&Vec<f64>> = record.samples.iter().filter(|s| s[0] >= from && s[0] <= to).collect();
        let max = args["max_points"].as_u64().unwrap_or(100) as usize;
        let stride = selected.len().div_ceil(max).max(1);
        let rows: Vec<Value> = selected
            .iter()
            .enumerate()
            // Keep the last sample so that the end state is always visible.
            .filter(|(i, _)| i % stride == 0 || i + 1 == selected.len())
            .map(|(_, s)| {
                let mut row = vec![json!(s[0])];
                row.extend(columns.iter().filter(|c| **c != 0).map(|c| s.get(*c).map_or(Value::Null, |v| json!(record::round(*v)))));
                Value::Array(row)
            })
            .collect();
        let mut header = vec!["t_ms"];
        header.extend(names.iter().filter(|n| **n != "t_ms"));
        Ok(json!({"columns":header,"rows":rows,"samples":selected.len(),"stride":stride,
            "layers":"x, y, yaw are ground truth; wheel_*, pulses_*, gyro_z, accel_*, bumper, cliff are what the firmware was given; duty_* is what it commanded"}))
    }

    fn render(&self, args: &Value) -> Answer<Value> {
        let record = self.record(args)?;
        let view = args["view"].as_str().unwrap_or("top");
        if view == "map" && record.map.is_none() {
            return Err(Fail::new("not_found", "The firmware has reported no map.").hint("Print an `@map W H CELL X0 Y0 CELLS` line to standard error; see sweepersim://robot/roborock_s50/io."));
        }
        let format = args["format"].as_str().unwrap_or("png");
        if format == "svg" && args.get("max_px").is_some() {
            return Err(invalid("max_px applies to png; an svg has no pixel size."));
        }
        let max_px = args["max_px"].as_u64().unwrap_or(640) as usize;
        let (bytes, mime, width, height) = if format == "svg" {
            let text = render::svg(record, view);
            (text.into_bytes(), "image/svg+xml", 0, 0)
        } else {
            let (w, h, bytes) = render::png(record, view, max_px);
            (bytes, "image/png", w, h)
        };
        let legend = "white floor, black wall, grey outside; blue path or scan, red bump, green start, orange robot, purple dock or firmware walls, light blue swept or firmware floor";
        let mut reply = json!({"view":view,"mime":mime,"bytes":bytes.len(),"legend":legend,"t_ns":record.t_ns.to_string()});
        if width > 0 {
            reply["size_px"] = json!([width, height]);
        }
        if let Some(name) = args["save_as"].as_str() {
            let target = self.workspace.target(name)?;
            std::fs::write(target, &bytes).map_err(|_| Fail::new("io_error", "Cannot write the file."))?;
            reply["saved"] = json!(name);
        } else if format == "svg" {
            if bytes.len() > 200_000 {
                return Err(Fail::new("limit_exceeded", "The SVG is too large to return.").hint("Give save_as, or use format png."));
            }
            reply["svg"] = json!(String::from_utf8_lossy(&bytes));
        } else {
            // Picked up by the wire layer as an image content block.
            reply["_image"] = json!(render::base64(&bytes));
        }
        Ok(reply)
    }

    fn evaluate(&self, args: &Value) -> Answer<Value> {
        let record = self.record(args)?;
        let radius = args["radius_m"].as_f64().unwrap_or(record.radius);
        if !(0.02..=1.0).contains(&radius) {
            return Err(invalid("radius_m must be 0.02..1.0"));
        }
        let mut metrics = record.evaluate(radius);
        if !record.observation["link"].is_null() {
            metrics["link"] = record.observation["link"].clone();
        }
        let mut reply = json!({"metrics":metrics,"digest":digest_of(record),"artifacts":record.artifacts});
        if let Some(asserts) = args["assert"].as_array() {
            let (passed, results) = assert::assertions(record, &reply["metrics"], asserts)?;
            reply["passed"] = json!(passed);
            reply["assertions"] = Value::Array(results);
        }
        Ok(reply)
    }

    fn compare(&self, args: &Value) -> Answer<Value> {
        let pick = |key: &str| -> Answer<&Record> {
            let id = args[key].as_str().unwrap_or("");
            match &self.current {
                Some(l) if l.token == id => Ok(&l.record),
                _ => self.run(id).map(|r| &r.record),
            }
        };
        let (a, b) = (pick("a")?, pick("b")?);
        let (mut diverged, mut apart) = (None, 0.0f64);
        for (x, y) in a.samples.iter().zip(&b.samples) {
            let d = (x[1] - y[1]).hypot(x[2] - y[2]);
            apart = apart.max(d);
            if diverged.is_none() && (d > 0.001 || x[0] != y[0]) {
                diverged = Some(x[0]);
            }
        }
        let (ma, mb) = (a.evaluate(a.radius), b.evaluate(b.radius));
        let mut table = Map::new();
        for name in ["duration_s", "distance_m", "collisions.count", "cliff_events", "coverage.fraction", "from_start_m",
            "stationary_s", "odometry.final_m", "map.occupied_precision", "map.wall_recall", "dock.distance_m", "crashed"]
        {
            let get = |m: &Value| name.split('.').try_fold(m, |v, k| v.get(k)).cloned().unwrap_or(Value::Null);
            table.insert(name.into(), json!({"a":get(&ma),"b":get(&mb)}));
        }
        Ok(json!({"comparison":table,"identical":digest_of(a) == digest_of(b),"first_divergence_ms":diverged,
            "max_separation_m":record::round(apart),"artifacts":{"a":a.artifacts,"b":b.artifacts},
            "scenes":[a.scene.id, b.scene.id]}))
    }

    fn export(&self, args: &Value) -> Answer<Value> {
        only_without(args, &["slot", "from_ms", "to_ms"], "what=record writes the whole run")?;
        let record = self.record(args)?;
        let name = args["path"].as_str().unwrap_or("");
        let target = self.workspace.target(name)?;
        let mut out = String::new();
        let mut line = |v: Value| {
            out.push_str(&v.to_string());
            out.push('\n');
        };
        line(json!({"record":"run","scene":record.scene.id,"start_pose":record.start,"artifacts":record.artifacts,
            "t_ns":record.t_ns,"columns":COLUMNS}));
        for s in &record.samples {
            line(json!({"record":"sample","v":s}));
        }
        for e in &record.events {
            line(json!({"record":"event","v":e}));
        }
        for (t, text) in &record.lines {
            line(json!({"record":"console","t_ms":t,"text":text}));
        }
        line(json!({"record":"summary","metrics":record.evaluate(record.radius),"digest":digest_of(record),"failure":record.crash}));
        std::fs::write(target, &out).map_err(|_| Fail::new("io_error", "Cannot write the file."))?;
        Ok(json!({"saved":name,"bytes":out.len(),"lines":out.lines().count()}))
    }

    fn replay(&mut self, args: &Value, tick: &mut Tick) -> Answer<Value> {
        let source = match (args["session"].as_str(), args["run"].as_str()) {
            (Some(_), None) => {
                self.idle(args)?;
                self.retire().map(|(_, id)| id).expect("an open session")
            }
            (None, Some(id)) => {
                if self.current.is_some() {
                    return Err(Fail::new("limit_exceeded", "Close the open session first: one robot at a time."));
                }
                id.to_owned()
            }
            _ => return Err(invalid("Give exactly one of session or run.")),
        };
        let mut run = self.run(&source)?.clone();
        // A replay must not overwrite the recording of its source.
        run.recipe.record = None;
        let upto = args["upto_ms"].as_u64();
        let began = std::time::Instant::now();
        self.rerun(&run, upto, tick)?;
        let spent = wall_ms(began);
        let live = self.current.as_ref().expect("open");
        let mut reply = envelope(live);
        reply["source_run"] = json!(source);
        stamp(&mut reply, spent, live.record.t_ns / 1_000_000);
        reply["digest"] = json!(digest_of(&live.record));
        reply["artifacts"] = live.record.artifacts.clone();
        if upto.is_none() && !live.board {
            reply["identical_to_source"] = json!(digest_of(&live.record) == digest_of(&run.record));
        }
        Ok(reply)
    }

    /// Open a session from a run's recipe and give it the run's inputs again.
    fn rerun(&mut self, run: &Run, upto: Option<u64>, tick: &mut Tick) -> Answer<()> {
        let token = format!("s{}", self.sessions_made + 1);
        self.open(run.recipe.clone(), true, 0, token)?;
        self.sessions_made += 1;
        for op in &run.journal {
            let now = self.current.as_ref().map_or(0, |l| l.record.t_ns / 1_000_000);
            if upto.is_some_and(|u| now >= u) {
                break;
            }
            if let Some(ms) = op["ms"].as_u64() {
                let ms = upto.map_or(ms, |u| ms.min(u - now));
                if ms > 0 {
                    self.advance(Some(ms), Vec::new(), tick)?;
                }
            } else {
                self.send_input(op.clone())?;
            }
        }
        Ok(())
    }

    /// The exact inputs and outputs of every step of a kept run, made by
    /// running it again with recording on.
    fn export_steps(&mut self, args: &Value, tick: &mut Tick) -> Answer<Value> {
        only_without(args, &["session"], "steps are exported from a kept run")?;
        if self.current.is_some() {
            return Err(Fail::new("limit_exceeded", "Close the open session first: the run is made again."));
        }
        let source = args["run"].as_str().ok_or_else(|| invalid("Steps are exported from a kept run; give run."))?;
        let mut run = self.run(source)?.clone();
        let name = args["path"].as_str().unwrap_or("");
        let target = self.workspace.target(name)?;
        let mut record = json!({"path":target});
        for key in ["from_ms", "to_ms", "slot"] {
            if let Some(value) = args.get(key) {
                record[key] = value.clone();
            }
        }
        run.recipe.record = Some(record);
        let began = std::time::Instant::now();
        self.rerun(&run, None, tick)?;
        let same = digest_of(&self.current.as_ref().expect("open").record) == digest_of(&run.record);
        // The session made for the export is not a run of the client's.
        if let Some((_, id)) = self.retire() {
            self.runs.retain(|(name, _)| *name != id);
        }
        if !same {
            let _ = std::fs::remove_file(&target);
            return Err(Fail::new("invalid_state", "The run no longer reproduces: a library or scene changed since.")
                .hint("Record while the run is made: session_create record_inputs."));
        }
        let bytes = std::fs::metadata(&target).map_err(|_| Fail::new("io_error", "The recording was not written."))?.len();
        let mut reply = json!({"saved":name,"bytes":bytes,"what":"steps"});
        stamp(&mut reply, wall_ms(began), run.record.t_ns / 1_000_000);
        Ok(reply)
    }

    fn sim_run(&mut self, args: &Value, tick: &mut Tick) -> Answer<Value> {
        let live = self.idle(args)?;
        let board = live.board;
        let from = live.record.t_ns;
        let until = args["until"].as_array().cloned().unwrap_or_default();
        check_conditions(&until, board)?;
        // A board without for_ms runs to its configured end.
        let ms = if board { args["for_ms"].as_u64() } else { Some(args["for_ms"].as_u64().unwrap_or(10_000)) };
        if args["wait"] == false {
            if live.state != "paused" {
                return Err(Fail::new("invalid_state", "Operation is unavailable in this state."));
            }
            if ms.is_some_and(|ms| from / 1_000_000 + ms > MAX_SESSION_MS) {
                return Err(Fail::new("limit_exceeded", "A session covers at most 4 hours of virtual time."));
            }
            live.process.as_mut().expect("idle").send(&json!({"op":"run","ms":ms,"until":until}));
            live.running_from = Some(from);
            live.started = Some(std::time::Instant::now());
            live.last_wall = None;
            live.state = "running";
            live.last_stop = Value::Null;
            return Ok(envelope(live));
        }
        let before = (live.record.events.len(), live.record.lines.len() + live.record.lines_dropped as usize);
        let began = std::time::Instant::now();
        self.advance(ms, until, tick)?;
        let spent = wall_ms(began);
        let live = self.current.as_ref().expect("open");
        let record = &live.record;
        let new = &record.events[before.0.min(record.events.len())..];
        let count = |kind: &str| new.iter().filter(|e| e["kind"] == kind && e["active"] == true).count();
        let mut reply = envelope(live);
        reply["stop"] = live.last_stop.clone();
        reply["advanced_ms"] = json!((record.t_ns - from) / 1_000_000);
        // Host time, the one figure here that differs between equal runs.
        stamp(&mut reply, spent, (record.t_ns - from) / 1_000_000);
        let pose = record.observation["truth"]["position_m"].clone();
        let printed = (record.lines.len() + record.lines_dropped as usize).saturating_sub(before.1);
        let tail: Vec<String> = record.lines.iter().rev().take(printed.min(5)).rev().map(|(_, l)| l.chars().take(200).collect()).collect();
        reply["summary"] = json!({"position_m":pose,"yaw_rad":record.observation["truth"]["rpy_rad"][2],
            "bumps":count("bumper"),"cliffs":count("cliff"),"console_lines":printed,"console_tail":tail});
        Ok(reply)
    }

    pub fn call(&mut self, name: &str, args: &Value, tick: &mut Tick) -> Answer<Value> {
        self.pump();
        match name {
            "sim_catalog" => self.catalog(args),
            "session_create" => self.create(args),
            "session_status" => self.status(args),
            "session_start" => {
                let live = self.idle(args)?;
                if live.state != "created" {
                    return Err(Fail::new("invalid_state", "Operation is unavailable in this state.").hint("The session has already started."));
                }
                self.exchange(json!({"op":"start"}), tick)?;
                Ok(envelope(self.current.as_ref().expect("open")))
            }
            "sim_step" => {
                self.idle(args)?;
                let count = args["count"].as_u64().unwrap_or(1);
                let began = std::time::Instant::now();
                self.advance(Some(count), Vec::new(), tick)?;
                let spent = wall_ms(began);
                let mut reply = envelope(self.current.as_ref().expect("open"));
                reply["completed_steps"] = json!(count);
                stamp(&mut reply, spent, count);
                Ok(reply)
            }
            "sim_run" => self.sim_run(args, tick),
            "sim_pause" => {
                let live = self.live(args)?;
                if let (Some(_), Some(process)) = (live.running_from, live.process.as_mut()) {
                    process.send(&json!({"op":"pause"}));
                    let done = process.wait(&mut live.record, &mut |_| false);
                    let from = live.running_from.take().unwrap_or(0);
                    match done {
                        Ok(done) => {
                            live.last_stop = stop_of(&done, &[]);
                            let outcome = Self::landed(live, done);
                            let advanced = (live.record.t_ns - from) / 1_000_000;
                            live.journal.push(json!({"op":"run","ms":advanced}));
                            live.last_wall = live.started.take().map(|began| (wall_ms(began), advanced));
                            outcome?;
                        }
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
            "input_send" => {
                let live = self.idle(args)?;
                let (board, scene) = (live.board, live.recipe.scene.clone());
                let radius = self.clearance();
                let now = self.current.as_ref().map_or(0, |l| l.record.t_ns / 1_000_000);
                let at = args["at_ms"].as_u64();
                if at.is_some_and(|at| at < now) {
                    return Err(invalid(format!("at_ms is in the past: virtual time is {now} ms.")));
                }
                let input = build_input(args, &["session", "generation", "kind"], board, &scene, radius)?;
                let ticket = self.send_input(input)?;
                let mut reply = envelope(self.current.as_ref().expect("open"));
                reply["ticket"] = json!(ticket);
                // When it will act: the start of that step.
                reply["at_ms"] = json!(at.unwrap_or(now));
                Ok(reply)
            }
            "robot_state" => {
                let live = self.live(args)?;
                if live.state == "created" {
                    return Err(Fail::new("invalid_state", "Operation is unavailable in this state.").hint("Call session_start first."));
                }
                let mut reply = envelope(live);
                let truth = &live.record.observation["truth"];
                let pose = [truth["position_m"][0].as_f64(), truth["position_m"][1].as_f64(), truth["rpy_rad"][2].as_f64()];
                if let [Some(x), Some(y), Some(yaw)] = pose {
                    let asked = args["layers"].as_array().is_none_or(|l| l.iter().any(|v| v == "truth"));
                    if let Some(dock) = live.record.dock_error([x, y, yaw]).filter(|_| asked) {
                        reply["dock"] = dock;
                    }
                }
                for layer in LAYERS {
                    let wanted = args["layers"].as_array().is_none_or(|l| l.iter().any(|v| v == layer));
                    // Only a session with a link has that layer at all.
                    if wanted && (layer != "link" || !live.record.observation[layer].is_null()) {
                        reply[layer] = live.record.observation[layer].clone();
                    }
                }
                Ok(reply)
            }
            "session_reset" => {
                let live = self.live(args)?;
                let (token, generation, recipe, started) = (live.token.clone(), live.generation + 1, live.recipe.clone(), live.state != "created");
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
            "session_close" => {
                self.live(args)?;
                let (live, run) = self.retire().expect("checked");
                let mut reply = envelope(&live);
                reply["run"] = json!(run);
                Ok(reply)
            }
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
            "resource_read" => {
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
            _ => Err(Fail::new("unsupported", "Operation is unsupported by this profile.")),
        }
    }
}

/// One entry of the catalog's robot list. An owner's description file is not
/// given out; only what is said here about it.
fn describe(model: &Model) -> Value {
    let f = &model.facts;
    let lidar = f.lidar.map(|(bins, range, hz)| json!({"bins":bins,"range_m":range,"turns_per_s":hz}));
    let mut entry = json!({"id":f.id,"software_in_the_loop":true,"board_sessions":f.id == MODEL,
        "builtin_demo_libraries":f.id == MODEL,"processors":if f.direct { 1 } else { 2 },
        "body_radius_m":f.radius_m,"lidar":lidar,"floor_sensors":f.floor_sensors,"charging":f.charging});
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
    let mut list = vec!["floor receiver ADC codes", "wall sensor ADC code", "scanner motor control", "brushes and fan in the physics",
        "processor link (one processor)", "board sessions", "magnetometer", "breakpoints"];
    for (missing, what) in [
        (!f.charging, "battery, charger and charging station"),
        (!f.charging, "dock infrared"),
        (!f.wheel_currents, "wheel motor currents"),
        (!f.fan_tach, "fan tachometer"),
        (!f.bin_switch, "dust bin switch"),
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
    let mut fail = Fail::new("invalid_state", "The session's firmware has failed; it cannot run further.")
        .hint("Its recording is still readable. session_reset loads the current build again.");
    if let Some(error) = error {
        fail = fail.details(json!({"failure":error}));
    }
    fail
}

fn stop_of(done: &Value, until: &[Value]) -> Value {
    let mut stop = json!({"reason":done["stop"]});
    if let Some(i) = done["matched"].as_u64() {
        stop["matched"] = json!(i);
        if let Some(c) = until.get(i as usize) {
            stop["condition"] = c.clone();
        }
    }
    stop
}

fn triple(value: &Value) -> Answer<[f64; 3]> {
    let v: Vec<f64> = value.as_array().into_iter().flatten().filter_map(Value::as_f64).filter(|v| v.is_finite()).collect();
    <[f64; 3]>::try_from(v).map_err(|_| invalid("start_pose is [x, y, yaw] in metres and radians"))
}

/// Event kinds `events_read` can filter by.
const EVENT_KINDS: [&str; 14] = [
    "bumper", "cliff", "key", "board", "disturbance", "input_applied", "console", "uart", "bus", "fault", "estimate", "log", "link",
    "loss",
];

/// Arguments another mode of the same tool uses.
fn only_without(args: &Value, names: &[&str], why: &str) -> Answer<()> {
    match names.iter().find(|n| args.get(**n).is_some()) {
        Some(name) => Err(invalid(format!("{name} is not used here: {why}."))),
        None => Ok(()),
    }
}

/// Host time and virtual seconds per host second.
fn stamp(reply: &mut Value, spent_ms: u64, virtual_ms: u64) {
    reply["wall_ms"] = json!(spent_ms);
    reply["wall_rate"] = json!(record::round(virtual_ms as f64 / spent_ms.max(1) as f64));
}

/// The worker's form of an input, from `input_send` arguments or a batch
/// scenario's input. `common` names the members every kind shares.
fn build_input(args: &Value, common: &[&str], board: bool, scene: &Scene, radius: f64) -> Answer<Value> {
    // No argument is dropped without a word.
    let takes: &[&str] = match args["kind"].as_str() {
        Some("fault") => &["fault", "target", "values", "active", "at_ms", "for_ms"],
        Some("uart") => &["text", "bytes_hex", "at_ms"],
        _ => &["button", "hold", "at_ms"],
    };
    let unused = args.as_object().into_iter().flatten().map(|(k, _)| k.as_str())
        .find(|k| !common.contains(k) && !takes.contains(k));
    if let Some(name) = unused {
        return Err(invalid(format!("This kind of input does not take {name}."))
            .hint(format!("It takes: {}.", takes.join(", "))));
    }
    let mut input = if args["kind"] == "fault" {
        fault_input(args, scene, radius)?
    } else if args["kind"] == "uart" {
        if !board {
            return Err(Fail::new("unsupported", "Software-in-the-loop libraries have no UART input.")
                .hint("UART bytes reach the application processor of board sessions only."));
        }
        let bytes = uart_bytes(args)?;
        json!({"bytes":bytes})
    } else {
        let button = args["button"].as_str().ok_or_else(|| invalid("A button input needs button."))?;
        let hold = args["hold"].as_str().ok_or_else(|| invalid("A button input needs hold, such as \"200ms\"."))?;
        let ns = hold.parse::<u64>().or_else(|_| duration_ns(hold)).ok().filter(|n| (1..=3_600_000_000_000).contains(n));
        let ns = ns.ok_or_else(|| invalid("hold must be a positive duration with a unit, such as 200ms, at most 1h."))?;
        if board && button == "lds_bumper" {
            // The cap switch of a board is a contact held for a time.
            json!({"fault":"cap_pressed","target":"lidar_cap","for_ms":ns.div_ceil(1_000_000)})
        } else {
            json!({"button":button,"hold_ns":ns})
        }
    };
    if let Some(at) = args["at_ms"].as_u64() {
        input["at_ms"] = json!(at);
    }
    Ok(input)
}

fn check_conditions(until: &[Value], board: bool) -> Answer<()> {
    for c in until {
        let needs: &[&str] = match c["type"].as_str().unwrap_or("") {
            "position" => &["x", "y", "radius_m"],
            "distance" => &["meters"],
            "stationary" => &["for_ms"],
            "console" => &["text"],
            _ => &[],
        };
        let optional: &[&str] = if c["type"] == "battery_soc" { &["at_least", "at_most"] } else { &[] };
        if c.as_object().into_iter().flatten().any(|(k, _)| k != "type" && !needs.contains(&k.as_str()) && !optional.contains(&k.as_str())) {
            return Err(invalid(format!("condition {} does not take all of these members", c["type"])));
        }
        if needs.iter().any(|k| c.get(*k).is_none()) {
            return Err(invalid(format!("condition {} needs {}", c["type"], needs.join(", "))));
        }
        if c["type"] == "battery_soc" && c.get("at_least").is_none() && c.get("at_most").is_none() {
            return Err(invalid("condition battery_soc needs at_least or at_most"));
        }
        if board && !["console", "charging", "docked", "battery_soc"].contains(&c["type"].as_str().unwrap_or("")) {
            return Err(Fail::new("unsupported", "Board sessions stop on console text, charging, docked or battery_soc."));
        }
    }
    Ok(())
}

/// The worker's form of a fault input, checked against the floor plan.
fn fault_input(args: &Value, scene: &Scene, radius: f64) -> Answer<Value> {
    let fault = args["fault"].as_str().ok_or_else(|| invalid("A fault input needs fault and target; sim_catalog lists them."))?;
    let target = args["target"].as_str().ok_or_else(|| invalid("A fault input needs target."))?;
    let kinds = s50_runtime::host::fault_kinds();
    let (_, targets, names) = kinds.iter().find(|k| k.0 == fault).ok_or_else(|| {
        let known: Vec<&str> = kinds.iter().map(|k| k.0).collect();
        invalid("Unknown fault.").hint(format!("Faults: {}.", known.join(", ")))
    })?;
    if !targets.contains(&target) {
        return Err(invalid("This fault has no such target.").hint(format!("Targets: {}.", targets.join(", "))));
    }
    if args["active"] == false && (args.get("for_ms").is_some() || args.get("values").is_some()) {
        return Err(invalid("active false ends a fault; it takes no values or for_ms."));
    }
    let values = args.get("values").cloned().unwrap_or_else(|| json!({}));
    if values.as_object().is_some_and(|v| v.keys().any(|k| !names.contains(&k.as_str()))) {
        return Err(invalid("This fault does not take these values.").hint(format!("Values: {}.", names.join(", "))));
    }
    if fault == "place" {
        let at = |k: &str| values[k].as_f64().ok_or_else(|| invalid("place needs values x, y and yaw."));
        let (x, y, _) = (at("x")?, at("y")?, at("yaw")?);
        // The body's disc must stand on open floor.
        let clear = (0..16).all(|i| {
            let a = f64::from(i) * std::f64::consts::TAU / 16.0;
            Scene::open(scene.at(x + radius * a.cos(), y + radius * a.sin()))
        });
        if !clear || !Scene::open(scene.at(x, y)) {
            return Err(invalid(format!("The robot does not fit there: a wall or unknown space is within {radius} m.")));
        }
    }
    let mut input = json!({"fault":fault,"target":target,"active":args["active"] != false,"values":values});
    for key in ["at_ms", "for_ms"] {
        if let Some(v) = args.get(key) {
            input[key] = v.clone();
        }
    }
    Ok(input)
}

fn uart_bytes(args: &Value) -> Answer<Vec<u8>> {
    let bytes = match (args["text"].as_str(), args["bytes_hex"].as_str()) {
        (Some(text), None) => text.as_bytes().to_vec(),
        (None, Some(hex)) if hex.len() % 2 == 0 && hex.is_ascii() => (0..hex.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&hex[i..i + 2], 16))
            .collect::<Result<_, _>>()
            .map_err(|_| invalid("bytes_hex must be hexadecimal."))?,
        _ => return Err(invalid("A uart input needs text or bytes_hex.")),
    };
    if bytes.is_empty() || bytes.len() > 512 {
        return Err(invalid("A uart input holds 1 to 512 bytes."));
    }
    Ok(bytes)
}

fn replay_child(mut command: std::process::Command, dir: &std::path::Path, limit: Duration, scrub: &Scrub) -> Answer<Value> {
    use std::process::Stdio;
    let failed = || Fail::new("backend_failure", "Cannot run the replay.");
    let (out, err) = (dir.join("replay.out"), dir.join("replay.err"));
    command
        .stdin(Stdio::null())
        .stdout(std::fs::File::create(&out).map_err(|_| failed())?)
        .stderr(std::fs::File::create(&err).map_err(|_| failed())?)
        .current_dir(dir);
    let mut child = command.spawn().map_err(|_| failed())?;
    let began = std::time::Instant::now();
    let status = loop {
        if let Some(status) = child.try_wait().map_err(|_| failed())? {
            break status;
        }
        if began.elapsed() > limit {
            let _ = child.kill();
            let _ = child.wait();
            return Err(Fail::new("firmware_hung", "The replay did not finish in time."));
        }
        std::thread::sleep(Duration::from_millis(10));
    };
    let text = std::fs::read(&out).map(|b| String::from_utf8_lossy(&b).into_owned()).unwrap_or_default();
    let report = text.lines().rev().find(|l| l.starts_with("{\"replay\"")).and_then(|l| serde_json::from_str::<Value>(l).ok());
    if let Some(report) = report {
        return Ok(report);
    }
    let errors = std::fs::read(&err).map(|b| String::from_utf8_lossy(&b).into_owned()).unwrap_or_default();
    let tail: Vec<&str> = errors.lines().rev().take(10).collect();
    let tail = tail.into_iter().rev().collect::<Vec<_>>().join("\n");
    let code = if status.code() == Some(3) { "firmware_error" } else { "firmware_crashed" };
    Err(Fail::new(code, "The replay could not be carried out.").details(json!({"console":scrub.known(&tail)})))
}

fn wall_ms(began: std::time::Instant) -> u64 {
    u64::try_from(began.elapsed().as_millis()).unwrap_or(u64::MAX)
}

/// Equal runs have equal digests: samples, events and console, no wall time.
fn digest_of(record: &Record) -> String {
    let mut text = String::new();
    for s in &record.samples {
        for v in s {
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
    super::library::digest(text.as_bytes())
}
