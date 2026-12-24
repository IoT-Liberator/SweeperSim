// SPDX-License-Identifier: Apache-2.0
//! Tools that move virtual time or act on the running world.

use super::*;

impl Adapter {
    /// Advance the open session; `command` carries ms and conditions.
    pub(super) fn advance(&mut self, ms: Option<u64>, until: Vec<Value>, tick: &mut Tick) -> Answer<Value> {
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
    pub(super) fn clearance(&self) -> f64 {
        let model = self.current.as_ref().and_then(|l| self.models.iter().find(|m| m.facts.id == l.recipe.model));
        model.filter(|m| !m.builtin).map_or(0.17, |m| m.facts.radius_m)
    }

    /// The processor slots of the open session's robot.
    pub(super) fn processor_slots(&self) -> Vec<String> {
        let model = self.current.as_ref().and_then(|l| self.models.iter().find(|m| m.facts.id == l.recipe.model));
        model.map_or_else(Vec::new, |m| m.facts.slots.clone())
    }

    pub(super) fn floor_sensors(&self) -> Vec<String> {
        let model = self.current.as_ref().and_then(|l| self.models.iter().find(|m| m.facts.id == l.recipe.model));
        model.map_or_else(Vec::new, |m| m.facts.floor_sensors.clone())
    }

    pub(super) fn send_input(&mut self, input: Value) -> Answer<String> {
        let live = self.current.as_mut().expect("checked by the caller");
        if live.tickets.len() >= MAX_INPUTS {
            return Err(Fail::new("limit_exceeded", "A session takes at most 64 inputs.").hint("session_reset starts over."));
        }
        let linked = live.recipe.link.is_some()
            || self.models.iter().any(|m| m.facts.id == live.recipe.model && m.facts.slots.len() > 1);
        if input["fault"].as_str().is_some_and(|f| f.starts_with("link_")) && !linked {
            return Err(Fail::new("unsupported", "This session has no processor link.")
                .hint("Two processors with a firmware library each have one."));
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

    pub(super) fn status(&mut self, args: &Value) -> Answer<Value> {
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

    pub(super) fn replay(&mut self, args: &Value, tick: &mut Tick) -> Answer<Value> {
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
    pub(super) fn rerun(&mut self, run: &Run, upto: Option<u64>, tick: &mut Tick) -> Answer<()> {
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
    pub(super) fn export_steps(&mut self, args: &Value, tick: &mut Tick) -> Answer<Value> {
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

    pub(super) fn sim_run(&mut self, args: &Value, tick: &mut Tick) -> Answer<Value> {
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
}
