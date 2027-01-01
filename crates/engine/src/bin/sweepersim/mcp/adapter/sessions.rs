// SPDX-License-Identifier: Apache-2.0
//! Live sessions and finished runs: start a worker, talk to it, retire it.

use super::*;

impl Adapter {
    /// Start a worker for a recipe; the session is left in Created.
    pub(super) fn spawn(&mut self, recipe: &Recipe) -> Answer<(Process, Record, bool)> {
        let dir = TempDir::new()
            .map_err(|_| Fail::new("backend_failure", "Cannot create the session directory."))?;
        let scene_file = recipe
            .scene
            .materialize(&dir.0)
            .map_err(|_| Fail::new("backend_failure", "Cannot write the scene."))?;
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
                let motion = self.model(&json!(recipe.model))?.facts.slots.get(1) == Some(slot);
                copies.push((
                    PathBuf::from(path),
                    if motion {
                        "<mcu artifact>"
                    } else {
                        "<ap artifact>"
                    },
                ));
            }
            kinds.push((slot.as_str(), artifact.kind));
            described.insert(
                slot.clone(),
                json!({"id":id,"kind":artifact.kind,"digest":digest}),
            );
            slots.insert(slot.clone(), spec);
        }
        let model = self.model(&json!(recipe.model))?;
        let direct = model.facts.direct;
        let names = &model.facts.slots;
        // Each kind of image suits one processor only.
        let misplaced = |(slot, kind): &(&str, &str)| match *kind {
            "linux_boot" => names.first().is_none_or(|name| name != slot),
            "mcu_image" => names.get(1).is_none_or(|name| name != slot),
            _ => false,
        };
        let filled = kinds.iter().map(|(slot, kind)| {
            let kind = match *kind {
                "firmware_library" => ImageKind::FirmwareLibrary,
                "register_library" => ImageKind::RegisterLibrary,
                _ => ImageKind::Image,
            };
            (*slot, kind)
        });
        check(&model.source, &filled.collect()).map_err(|e| match e {
            sweepersim_engine::session::SessionError::Refused { code, detail } => {
                Fail::new(code, detail)
            }
            other => invalid(other.to_string()),
        })?;
        if kinds.iter().any(misplaced) {
            return Err(invalid("linux_boot fills the navigation processor's slot and mcu_image the motion processor's."));
        }
        let board = kinds.iter().all(|(_, kind)| *kind != "firmware_library");
        if !board && recipe.serial {
            return Err(invalid(
                "sync belongs to board sessions; sessions of firmware libraries run step by step.",
            ));
        }
        if board && (recipe.link.is_some() || recipe.record.is_some()) {
            return Err(Fail::new(
                "unsupported",
                "The link and recordings belong to sessions of firmware libraries.",
            )
            .hint("A board session's processors talk over the emulated UART."));
        }
        if recipe.link.is_some() && direct {
            return Err(Fail::new(
                "unsupported",
                "A one-processor robot has no processor link.",
            ));
        }
        let linux = kinds.iter().any(|(_, k)| *k == "linux_boot");
        // A processor that does both is virtualised where it can be, and has
        // its emulator beside the program otherwise.
        if linux && !direct && (self.options.unicorn.is_none() || self.options.shim.is_none()) {
            return Err(Fail::new("unsupported", "Emulated Linux is not available on this server.")
                .hint("The owner starts it with --unicorn-library FILE --shim-dir DIR (and sweepersim-unicorn-worker beside sweepersim)."));
        }
        if !board && recipe.duration_ms.is_some() {
            return Err(invalid("duration_ms belongs to board sessions; sessions of firmware libraries run step by step."));
        }
        let duration_ns = board.then(|| recipe.duration_ms.unwrap_or(60_000) * 1_000_000);
        let storage = dir.0.join("storage");
        std::fs::create_dir(&storage)
            .map_err(|_| Fail::new("backend_failure", "Cannot create the session directory."))?;
        for (slot, bytes) in &recipe.storage {
            std::fs::write(storage.join(stored_file(slot)), bytes.as_slice()).map_err(|_| {
                Fail::new("backend_failure", "Cannot write the persistent storage.")
            })?;
        }
        let storage = (!board).then_some(storage);
        // A board may be silent while it loads; give it more time.
        let limit = Duration::from_secs(if board {
            self.options.hang * 6
        } else {
            self.options.hang
        });
        let init = json!({"answer_within_s":limit.as_secs(),"robot":model.source,"link":recipe.link,"record":recipe.record,"storage":storage,"scene":scene_file,"slots":slots,"start":recipe.start,"seed":recipe.seed,
            "serial":recipe.serial,"duration_ns":duration_ns,"battery_soc":recipe.battery_soc,
            "host":{"unicorn":self.options.unicorn,"shim":self.options.shim,"worker":self.options.worker}});
        let scrub = self.scrub(&dir.0, &copies);
        let seated = model
            .facts
            .seated_start(recipe.scene.station_at())
            .map_err(|e| invalid(e.to_string()))?;
        let start = recipe.start.or(seated).unwrap_or(recipe.scene.start);
        let mut record = Record::new(
            recipe.scene.clone(),
            &model.facts,
            start,
            Value::Object(described),
        );
        let mut process = Process::spawn(dir, init, scrub, limit)?;
        let done = process.wait(&mut record, &mut |_| false)?;
        if let Some(error) = done.get("error") {
            return Err(error_fail(error, process.scrub()));
        }
        Ok((process, record, board))
    }

    /// Run one command to completion on the current session.
    pub(super) fn exchange(&mut self, command: Value, tick: &mut Tick) -> Answer<Value> {
        let live = self.current.as_mut().expect("checked by the caller");
        let process = live
            .process
            .as_mut()
            .ok_or_else(|| dead(live.last_error.as_ref()))?;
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

    pub(super) fn landed(live: &mut Live, mut done: Value) -> Answer<Value> {
        live.state = state_of(done["state"].as_str().unwrap_or("failed"));
        live.record.t_ns = done["t"].as_u64().unwrap_or(live.record.t_ns);
        if let Some(observation) = done.get_mut("observation") {
            live.record.observation = observation.take();
        }
        for input in done["inputs"].as_array().into_iter().flatten() {
            match live
                .tickets
                .iter_mut()
                .find(|t| t["ticket"] == input["ticket"])
            {
                Some(t) => *t = input.clone(),
                None => live.tickets.push(input.clone()),
            }
        }
        if let (Some(error), Some(process)) = (done.get("error"), &live.process) {
            let fail = error_fail(error, process.scrub());
            if live.state == "failed" || matches!(fail.code, "firmware_error" | "limit_exceeded") {
                let at = live.record.t_ns as f64 / 1e9;
                let fail = Fail::new(fail.code, format!("{} (at {at:.3} s)", fail.message))
                    .hint(fail.hint.unwrap_or_default());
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
    pub(super) fn pump(&mut self) {
        let Some(live) = &mut self.current else {
            return;
        };
        let (Some(from), Some(process)) = (live.running_from, &mut live.process) else {
            return;
        };
        let outcome = process.poll(&mut live.record);
        match outcome {
            Ok(None) => {}
            Ok(Some(done)) => {
                if let Err(fail) = Self::land_run(live, from, done) {
                    live.last_error = Some(fail.json());
                }
            }
            Err(fail) => {
                live.running_from = None;
                live.state = "failed";
                live.process = None;
                live.last_error = Some(fail.json());
            }
        }
    }

    /// The end of a run that was not waited for: it goes into the journal, so
    /// that a replay makes it again.
    pub(super) fn land_run(live: &mut Live, from: u64, done: Value) -> Answer<()> {
        live.running_from = None;
        let stop = stop_of(&done, &[]);
        let outcome = Self::landed(live, done);
        if outcome.is_ok() {
            live.last_stop = stop;
        }
        let advanced = (live.record.t_ns - from) / 1_000_000;
        Self::journal_run(live, advanced);
        live.last_wall = live.started.take().map(|began| (wall_ms(began), advanced));
        outcome.map(drop)
    }

    /// Note a run of `ms` that ran. A replay of one that crashed runs one more:
    /// the step that failed, which moved no time on.
    pub(super) fn journal_run(live: &mut Live, ms: u64) {
        let ms = ms + u64::from(live.record.crash.is_some());
        live.journal.push(json!({"op":"run","ms":ms}));
    }

    pub(super) fn live(&mut self, args: &Value) -> Answer<&mut Live> {
        let live = self
            .current
            .as_mut()
            .filter(|l| args["session"] == l.token.as_str())
            .ok_or_else(|| {
                Fail::new("unknown_session", "Session is absent or closed.")
                    .hint("session_status without arguments lists the open session.")
            })?;
        if let Some(g) = args.get("generation") {
            if g.as_str() != Some(live.generation.to_string().as_str()) {
                return Err(Fail::new("stale", "Generation does not match.")
                    .hint(format!("The current generation is {}.", live.generation)));
            }
        }
        Ok(live)
    }

    pub(super) fn idle(&mut self, args: &Value) -> Answer<&mut Live> {
        let live = self.live(args)?;
        if live.running_from.is_some() {
            return Err(Fail::new("invalid_state", "A run is in progress.")
                .hint("Wait with session_status {wait_ms} or stop it with sim_pause."));
        }
        if live.process.is_none() {
            return Err(dead(live.last_error.as_ref()));
        }
        Ok(live)
    }

    /// The record a read refers to: the open session or a finished run.
    pub(super) fn record(&self, args: &Value) -> Answer<&Record> {
        match (args.get("session"), args.get("run")) {
            (Some(s), None) => self
                .current
                .as_ref()
                .filter(|l| *s == l.token.as_str())
                .map(|l| &l.record)
                .ok_or_else(|| {
                    Fail::new("unknown_session", "Session is absent or closed.")
                        .hint("A closed session is read by the run id session_close returned.")
                }),
            (None, Some(r)) => self.run(r.as_str().unwrap_or("")).map(|r| &r.record),
            _ => Err(invalid("Give exactly one of session or run.")),
        }
    }

    pub(super) fn run(&self, id: &str) -> Answer<&Run> {
        self.runs
            .iter()
            .find(|(name, _)| name == id)
            .map(|(_, r)| r)
            .ok_or_else(|| {
                let known: Vec<&str> = self.runs.iter().map(|(n, _)| n.as_str()).collect();
                Fail::new("unknown_run", "No such run.")
                    .hint(format!("Kept runs: {}.", known.join(", ")))
            })
    }

    pub(super) fn keep(&mut self, run: Run) -> String {
        self.runs_made += 1;
        let id = format!("run{}", self.runs_made);
        self.runs.push((id.clone(), run));
        if self.runs.len() > MAX_RUNS {
            self.runs.remove(0);
        }
        id
    }

    /// Stop the worker and keep what the session recorded.
    pub(super) fn retire(&mut self) -> Option<(Live, String)> {
        self.pump();
        let mut live = self.current.take()?;
        if let Some(mut process) = live.process.take() {
            if let Some(from) = live.running_from {
                process.send(&json!({"op":"pause"}));
                match process.wait(&mut live.record, &mut |_| false) {
                    // What the run did wrong is in the record.
                    Ok(done) => drop(Self::land_run(&mut live, from, done)),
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
            for slot in live.recipe.slots.keys() {
                if let Ok(bytes) =
                    std::fs::read(process.dir().join("storage").join(stored_file(slot)))
                {
                    live.stored.insert(slot.clone(), Arc::new(bytes));
                }
            }
        }
        if live.state != "failed" {
            live.state = "stopped";
        }
        let run = Run {
            recipe: live.recipe.clone(),
            record: live.record.clone(),
            journal: live.journal.clone(),
        };
        let id = self.keep(run);
        Some((live, id))
    }

    /// A recording narrowed to one slot names one the robot has.
    pub(super) fn check_recorded_slot(&self, model: &str, spec: &Value) -> Answer<()> {
        let names = &self.model(&json!(model))?.facts.slots;
        if spec["slot"]
            .as_str()
            .is_some_and(|slot| !names.iter().any(|name| name == slot))
        {
            return Err(invalid(format!("slot is one of {}.", names.join(", "))));
        }
        Ok(())
    }

    pub(super) fn recipe(&self, args: &Value) -> Answer<Recipe> {
        let model = self.model(&args["model"])?.facts.id.clone();
        let record = match args.get("record_inputs") {
            Some(spec) => {
                let path = self.workspace.target(spec["path"].as_str().unwrap_or(""))?;
                let (from, to) = (
                    spec["from_ms"].as_u64().unwrap_or(0),
                    spec["to_ms"].as_u64(),
                );
                if to.is_some_and(|to| to <= from) {
                    return Err(invalid("record_inputs: to_ms must be after from_ms."));
                }
                self.check_recorded_slot(&model, spec)?;
                let mut record = spec.clone();
                record["path"] = json!(path);
                Some(record)
            }
            None => None,
        };
        if args.get("battery_soc").is_some() && !self.model(&args["model"])?.facts.battery {
            return Err(invalid(
                "This robot models no battery: battery_soc would have no effect.",
            ));
        }
        let scene_id = args["scene"].as_str().unwrap_or("");
        let scene = self.scenes.get(scene_id).cloned().ok_or_else(|| {
            let known: Vec<&str> = self.scenes.keys().map(String::as_str).collect();
            invalid("No such scene.").hint(format!(
                "Scenes: {}. Add one with scene_register.",
                known.join(", ")
            ))
        })?;
        let scene = Arc::new(scene.for_robot((&self.model(&args["model"])?.facts).into())?);
        let mut slots = BTreeMap::new();
        for (slot, id) in args["slots"].as_object().into_iter().flatten() {
            let id = id
                .as_str()
                .ok_or_else(|| invalid("slots takes an artifact id for each processor slot."))?;
            self.artifact(id)?;
            slots.insert(slot.clone(), id.to_owned());
        }
        if args.get("sync").is_some()
            && slots.values().all(|id| {
                self.artifacts
                    .get(id)
                    .is_some_and(|a| a.kind == "firmware_library")
            })
        {
            return Err(invalid(
                "sync belongs to board sessions; sessions of firmware libraries run step by step.",
            ));
        }
        if let Some(faults) = args["link"]["faults"].as_array() {
            if faults.iter().any(|f| {
                f.get("delay_ms").is_some() && f["kind"] != "delay" && f["kind"] != "reorder"
            }) {
                return Err(invalid(
                    "A link fault takes delay_ms only for kinds delay and reorder.",
                ));
            }
        }
        Ok(Recipe {
            model,
            link: args.get("link").cloned(),
            record,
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

    pub(super) fn open(
        &mut self,
        recipe: Recipe,
        start: bool,
        generation: u64,
        token: String,
    ) -> Answer<()> {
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

    pub(super) fn create(&mut self, args: &Value) -> Answer<Value> {
        let recipe = self.recipe(args)?;
        if let Some(live) = &self.current {
            return Err(
                Fail::new("limit_exceeded", "One session, one robot at a time.").hint(format!(
                    "Close session {} first; its recording stays readable as a run.",
                    live.token
                )),
            );
        }
        let token = format!("s{}", self.sessions_made + 1);
        self.open(recipe, args["start_now"] != false, 0, token)?;
        self.sessions_made += 1;
        let live = self.current.as_ref().expect("just opened");
        let mut reply = envelope(live);
        reply["artifacts"] = live.record.artifacts.clone();
        reply["mode"] = json!(if live.board { "board" } else { "firmware" });
        reply["start_pose"] = json!(live.record.start);
        Ok(reply)
    }
}
