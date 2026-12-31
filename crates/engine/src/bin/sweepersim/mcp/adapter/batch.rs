// SPDX-License-Identifier: Apache-2.0
//! `batch_run`: scenarios over the same pinned artifacts, each in a session of
//! its own, several at a time if asked. The table is in the order of the
//! scenarios and, but for host times, the same at any parallelism.

use super::*;
use crate::run_evaluation::Record;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::Mutex;

/// Scenarios run at once unless asked otherwise.
const PARALLEL: u64 = 1;

/// The most this host takes: half its cores, at least 2.
pub fn parallel_cap() -> u64 {
    let cores = std::thread::available_parallelism().map_or(1, std::num::NonZeroUsize::get);
    (cores as u64 / 2).max(2)
}

struct Job {
    recipe: Recipe,
    scenario: Value,
    name: String,
}

/// Turn a scenario's input into `input_send`'s form.
fn as_input(input: &Value) -> Answer<Value> {
    let mut args = input.clone();
    let object = args
        .as_object_mut()
        .ok_or_else(|| invalid("An input is an object."))?;
    let kind = object
        .entry("kind")
        .or_insert_with(|| json!("button"))
        .clone();
    if kind == "button" {
        if object.contains_key("hold") && object.contains_key("hold_ms") {
            return Err(invalid("Give hold_ms or hold, not both."));
        }
        if let Some(ms) = object.remove("hold_ms") {
            object.insert("hold".into(), json!(format!("{ms}ms")));
        }
        object.entry("hold").or_insert_with(|| json!("200ms"));
    }
    Ok(args)
}

impl Adapter {
    /// An adapter with the same robots, scenes and permissions and nothing
    /// open, numbering its handles from a place of its own.
    fn fork(&self, artifacts: BTreeMap<String, Artifact>, index: u64) -> Adapter {
        Adapter {
            options: self.options.clone(),
            models: self.models.clone(),
            workspace: self.workspace.clone(),
            artifacts,
            scenes: self.scenes.clone(),
            current: None,
            runs: Vec::new(),
            sessions_made: self.sessions_made + index,
            runs_made: 0,
            tickets_made: self.tickets_made + index * MAX_INPUTS as u64,
        }
    }

    /// Run a scenario to its end; the session stays open.
    fn scenario(&mut self, recipe: Recipe, scenario: &Value, tick: &mut Tick) -> Answer<()> {
        let token = format!("s{}", self.sessions_made + 1);
        self.open(recipe, true, 0, token)?;
        let total = scenario["duration_ms"].as_u64().unwrap_or(10_000);
        let until = scenario["until"].as_array().cloned().unwrap_or_default();
        let inputs = scenario["inputs"].as_array().cloned().unwrap_or_default();
        let board = self.current.as_ref().is_some_and(|l| l.board);
        let scene = self.current.as_ref().expect("open").recipe.scene.clone();
        let robot = self.facts();
        // Faults and bytes carry their own virtual time into the session;
        // buttons are pressed when the run gets there.
        for fault in scenario["faults"].as_array().into_iter().flatten() {
            self.send_input(fault_input(fault, &scene, &robot)?)?;
        }
        let mut buttons = Vec::new();
        for input in &inputs {
            let args = as_input(input)?;
            if args["kind"] == "button" {
                buttons.push(args);
            } else {
                self.send_input(build_input(&args, &["kind"], board, &scene, &robot)?)?;
            }
        }
        buttons.sort_by_key(|i| i["at_ms"].as_u64());
        if board && inputs.is_empty() {
            return self.advance(None, until, tick).map(|_| ());
        }
        let now = |a: &Self| a.current.as_ref().map_or(0, |l| l.record.t_ns / 1_000_000);
        for mut args in buttons {
            let at = args["at_ms"].as_u64().unwrap_or(0);
            if at > now(self) {
                self.advance(Some(at - now(self)), Vec::new(), tick)?;
            }
            args.as_object_mut().expect("checked").remove("at_ms");
            self.send_input(build_input(&args, &["kind"], board, &scene, &robot)?)?;
        }
        if total > now(self) {
            self.advance(Some(total - now(self)), until, tick)?;
        }
        Ok(())
    }

    /// One scenario's row, without its run id, and the run.
    fn row(mut self, job: &Job, tick: &mut Tick) -> (Value, Option<Run>) {
        let began = std::time::Instant::now();
        let outcome = self.scenario(job.recipe.clone(), &job.scenario, tick);
        let mut row = json!({"name":job.name});
        let mut passed = outcome.is_ok();
        if let Err(fail) = &outcome {
            row["error"] = json!({"code":fail.code,"message":fail.message});
        }
        let mut advanced = 0;
        if self.retire().is_some() {
            let (_, run) = self.runs.pop().expect("retired");
            let record: &Record = &run.record;
            let metrics = record.evaluate(record.radius);
            if let Some(asserts) = job.scenario["assert"].as_array() {
                match assert::assertions(record, &metrics, asserts) {
                    Ok((ok, results)) => {
                        passed &= ok;
                        row["failed_assertions"] =
                            results.into_iter().filter(|r| r["pass"] != true).collect();
                    }
                    Err(fail) => {
                        passed = false;
                        row["error"] = fail.json();
                    }
                }
            }
            row["coverage"] = metrics["coverage"]["fraction"].clone();
            row["collisions"] = metrics["collisions"]["count"].clone();
            row["distance_m"] = metrics["distance_m"].clone();
            row["duration_s"] = metrics["duration_s"].clone();
            advanced = record.t_ns / 1_000_000;
            row["passed"] = json!(passed);
            stamp(&mut row, wall_ms(began), advanced);
            return (row, Some(run));
        }
        row["passed"] = json!(passed);
        stamp(&mut row, wall_ms(began), advanced);
        (row, None)
    }

    /// Check everything a batch names before any of it runs.
    fn jobs(&self, args: &Value) -> Answer<Vec<Job>> {
        let scenarios = args["scenarios"].as_array().cloned().unwrap_or_default();
        let total: u64 = scenarios
            .iter()
            .map(|s| s["duration_ms"].as_u64().unwrap_or(10_000))
            .sum();
        if total > MAX_SESSION_MS {
            return Err(Fail::new(
                "limit_exceeded",
                "A batch covers at most 4 hours of virtual time.",
            ));
        }
        let mut jobs = Vec::new();
        for (i, scenario) in scenarios.into_iter().enumerate() {
            let mut create = Map::new();
            for key in ["scene", "start_pose", "seed", "battery_soc"] {
                if let Some(value) = scenario.get(key) {
                    create.insert(key.into(), value.clone());
                }
            }
            create.insert("slots".into(), args["slots"].clone());
            create.insert(
                "model".into(),
                args.get("model")
                    .cloned()
                    .unwrap_or_else(|| json!(self.models[0].facts.id)),
            );
            if let Some(link) = args.get("link") {
                create.insert("link".into(), link.clone());
            }
            let mut recipe = self.recipe(&Value::Object(create))?;
            let board = recipe.slots.values().any(|id| {
                self.artifacts
                    .get(id)
                    .is_some_and(|a| a.kind != "firmware_library")
            });
            if board {
                recipe.duration_ms = scenario["duration_ms"].as_u64();
            }
            let facts = &self.model(&json!(recipe.model))?.facts;
            for fault in scenario["faults"].as_array().into_iter().flatten() {
                fault_input(fault, &recipe.scene, facts)?;
            }
            let duration = scenario["duration_ms"].as_u64().unwrap_or(10_000);
            for input in scenario["inputs"].as_array().into_iter().flatten() {
                if input["at_ms"].as_u64().is_some_and(|at| at > duration) {
                    return Err(invalid(
                        "An input's at_ms lies after its scenario's duration_ms.",
                    ));
                }
                build_input(&as_input(input)?, &["kind"], board, &recipe.scene, facts)?;
            }
            check_conditions(
                scenario["until"].as_array().map_or(&[], Vec::as_slice),
                board,
            )?;
            assert::validate(scenario["assert"].as_array().map_or(&[], Vec::as_slice))?;
            let name = scenario["name"]
                .as_str()
                .map_or_else(|| format!("#{i}"), String::from);
            jobs.push(Job {
                recipe,
                scenario,
                name,
            });
        }
        Ok(jobs)
    }

    pub(super) fn batch(&mut self, args: &Value, tick: &mut Tick) -> Answer<Value> {
        if self.current.is_some() {
            return Err(Fail::new(
                "limit_exceeded",
                "Close the open session before a batch: one robot at a time.",
            ));
        }
        let asked = args["parallel"].as_u64();
        let cap = parallel_cap();
        if asked.is_some_and(|n| n > cap) {
            return Err(Fail::new(
                "limit_exceeded",
                format!("This host runs at most {cap} scenarios at once."),
            ));
        }
        let jobs = self.jobs(args)?;
        let parallel = asked.unwrap_or(PARALLEL).min(jobs.len().max(1) as u64);
        // Every scenario runs the builds as they are now.
        let pins = TempDir::new()
            .map_err(|_| Fail::new("backend_failure", "Cannot create a temporary directory."))?;
        let mut artifacts = self.artifacts.clone();
        let mut used = Map::new();
        let slots = jobs
            .first()
            .map(|j| j.recipe.slots.clone())
            .unwrap_or_default();
        for (slot, id) in &slots {
            let artifact = self.artifact(id)?;
            if artifact.origin == "client" && !self.options.allow_code {
                return Err(no_code());
            }
            if artifact.kind == "linux_boot" && parallel > 1 {
                return Err(invalid(
                    "One emulated Linux runs at a time: parallel must be 1.",
                ));
            }
            let pinned = artifact.pin(&pins.0, id)?;
            let (_, digest) = pinned.snapshot(&pins.0, &format!("check-{slot}"))?;
            used.insert(
                slot.clone(),
                json!({"id":id,"kind":pinned.kind,"digest":digest}),
            );
            artifacts.insert(id.clone(), pinned);
        }

        let began = std::time::Instant::now();
        let next = AtomicUsize::new(0);
        let cancelled = AtomicBool::new(false);
        // Virtual nanoseconds reached by each scenario, for progress.
        let reached: Vec<AtomicU64> = jobs.iter().map(|_| AtomicU64::new(0)).collect();
        let done: Vec<Mutex<Option<(Value, Option<Run>)>>> =
            jobs.iter().map(|_| Mutex::new(None)).collect();
        let forks: Vec<Mutex<Option<Adapter>>> = (0..jobs.len())
            .map(|i| Mutex::new(Some(self.fork(artifacts.clone(), i as u64))))
            .collect();
        std::thread::scope(|scope| {
            let workers: Vec<_> = (0..parallel)
                .map(|_| {
                    scope.spawn(|| loop {
                        let i = next.fetch_add(1, Ordering::Relaxed);
                        let Some(job) = jobs.get(i) else { break };
                        let fork = forks[i]
                            .lock()
                            .expect("unshared")
                            .take()
                            .expect("taken once");
                        let outcome = fork.row(job, &mut |_, now| {
                            reached[i].store(now, Ordering::Relaxed);
                            cancelled.load(Ordering::Relaxed)
                        });
                        *done[i].lock().expect("unshared") = Some(outcome);
                    })
                })
                .collect();
            while !workers.iter().all(|w| w.is_finished()) {
                std::thread::sleep(Duration::from_millis(20));
                let now = reached.iter().map(|r| r.load(Ordering::Relaxed)).sum();
                if tick(0, now) {
                    cancelled.store(true, Ordering::Relaxed);
                }
            }
        });
        self.sessions_made += jobs.len() as u64;
        self.tickets_made += (jobs.len() * MAX_INPUTS) as u64;

        let mut rows = Vec::new();
        let mut virtual_ms = 0;
        for slot in done {
            let (mut row, run) = slot.into_inner().expect("unshared").expect("every job ran");
            if let Some(run) = run {
                virtual_ms += run.record.t_ns / 1_000_000;
                row["run"] = json!(self.keep(run));
            }
            rows.push(row);
        }
        let failed = rows.iter().filter(|r| r["passed"] != true).count();
        let mut reply = json!({"results":rows,"passed":failed == 0,"failed":failed,"count":jobs.len(),
            "parallel":parallel,"artifacts":used});
        stamp(&mut reply, wall_ms(began), virtual_ms);
        Ok(reply)
    }
}
