// SPDX-License-Identifier: Apache-2.0
//! Tools that move virtual time or act on the running world.

use super::*;

impl Adapter {
    /// Advance the open session; `command` carries ms and conditions.
    pub(super) fn advance(
        &mut self,
        ms: Option<u64>,
        until: Vec<Value>,
        tick: &mut Tick,
    ) -> Answer<Value> {
        let live = self.current.as_mut().expect("checked by the caller");
        if live.state != "paused" {
            return Err(
                Fail::new("invalid_state", "Operation is unavailable in this state.").hint(
                    if live.state == "created" {
                        "Call session_start first."
                    } else {
                        "The session has ended; session_reset starts it again."
                    },
                ),
            );
        }
        let from = live.record.t_ns;
        if ms.is_some_and(|ms| from / 1_000_000 + ms > MAX_SESSION_MS) {
            return Err(Fail::new(
                "limit_exceeded",
                "A session covers at most 4 hours of virtual time.",
            ));
        }
        let done = self.exchange(json!({"op":"run","ms":ms,"until":until}), tick);
        let live = self.current.as_mut().expect("still open");
        let advanced = (live.record.t_ns - from) / 1_000_000;
        Self::journal_run(live, advanced);
        let done = done?;
        live.last_stop = stop_of(&done, &until);
        Ok(done)
    }

    pub(super) fn sim_step(&mut self, args: &Value, tick: &mut Tick) -> Answer<Value> {
        self.idle(args)?;
        let count = args["count"].as_u64().unwrap_or(1);
        let began = std::time::Instant::now();
        let from = self.current.as_ref().expect("open").record.t_ns;
        self.advance(Some(count), Vec::new(), tick)?;
        let spent = wall_ms(began);
        let live = self.current.as_ref().expect("open");
        // A pause or the session's end stops it early.
        let steps = (live.record.t_ns - from) / 1_000_000;
        let mut reply = envelope(live);
        reply["completed_steps"] = json!(steps);
        stamp(&mut reply, spent, steps);
        Ok(reply)
    }

    /// The robot of the open session.
    fn open_robot(&self) -> Option<&RobotFacts> {
        let live = self.current.as_ref()?;
        self.models
            .iter()
            .find(|m| m.facts.id == live.recipe.model)
            .map(|m| &m.facts)
    }

    /// [`Self::open_robot`], where the caller has seen that a session is open.
    pub(super) fn facts(&self) -> RobotFacts {
        self.open_robot()
            .expect("a session's robot is one of the server's")
            .clone()
    }

    /// The processor slots of the open session's robot.
    pub(super) fn processor_slots(&self) -> Vec<String> {
        self.open_robot()
            .map_or_else(Vec::new, |robot| robot.slots.clone())
    }

    pub(super) fn send_input(&mut self, input: Value) -> Answer<String> {
        let live = self.current.as_mut().expect("checked by the caller");
        if live.tickets.len() >= MAX_INPUTS {
            return Err(
                Fail::new("limit_exceeded", "A session takes at most 64 inputs.")
                    .hint("session_reset starts over."),
            );
        }
        let linked = live.recipe.link.is_some()
            || self
                .models
                .iter()
                .any(|m| m.facts.id == live.recipe.model && m.facts.slots.len() > 1);
        if input["fault"]
            .as_str()
            .is_some_and(|f| f.starts_with("link_"))
            && !linked
        {
            return Err(
                Fail::new("unsupported", "This session has no processor link.")
                    .hint("Two processors with a firmware library each have one."),
            );
        }
        self.tickets_made += 1;
        let ticket = format!("i{}", self.tickets_made);
        let mut command = input.clone();
        command["op"] = json!("input");
        command["ticket"] = json!(ticket);
        self.exchange(command, &mut |_, _| false)?;
        self.current
            .as_mut()
            .expect("still open")
            .journal
            .push(input);
        Ok(ticket)
    }

    pub(super) fn replay(&mut self, args: &Value, tick: &mut Tick) -> Answer<Value> {
        let source = match (args["session"].as_str(), args["run"].as_str()) {
            (Some(_), None) => {
                self.idle(args)?;
                self.retire().map(|(_, id)| id).expect("an open session")
            }
            (None, Some(id)) => {
                if self.current.is_some() {
                    return Err(Fail::new(
                        "limit_exceeded",
                        "Close the open session first: one robot at a time.",
                    ));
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
        let token = format!("s{}", self.sessions_made + 1);
        if let Err(fail) = self.rerun(&run, upto, tick) {
            // The session the replay opened stays, for its records to be read.
            if self
                .current
                .as_ref()
                .is_some_and(|live| live.token == token)
            {
                let hint = fail.hint.clone().unwrap_or_default();
                return Err(
                    fail.hint(format!("The replay is open as session {token}. {hint}").trim_end())
                );
            }
            return Err(fail);
        }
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
            let now = self
                .current
                .as_ref()
                .map_or(0, |l| l.record.t_ns / 1_000_000);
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
            return Err(Fail::new(
                "limit_exceeded",
                "Close the open session first: the run is made again.",
            ));
        }
        let source = args["run"]
            .as_str()
            .ok_or_else(|| invalid("Steps are exported from a kept run; give run."))?;
        let mut run = self.run(source)?.clone();
        self.check_recorded_slot(&run.recipe.model, args)?;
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
        let outcome = self.rerun(&run, None, tick);
        // A run that crashed reproduces when it crashes the same way.
        let opened = self.current.is_some();
        let same = self
            .current
            .as_ref()
            .is_some_and(|live| digest_of(&live.record) == digest_of(&run.record));
        // The session made for the export is not a run of the client's.
        if let Some((_, id)) = self.retire() {
            self.runs.retain(|(name, _)| *name != id);
        }
        if !same {
            // Without a session nothing was written: what is there is not ours.
            if opened {
                let _ = std::fs::remove_file(&target);
            }
            outcome?;
            return Err(Fail::new(
                "invalid_state",
                "The run no longer reproduces: a library or scene changed since.",
            )
            .hint("Record while the run is made: session_create record_inputs."));
        }
        let bytes = std::fs::metadata(&target)
            .map_err(|_| Fail::new("io_error", "The recording was not written."))?
            .len();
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
        let ms = if board {
            args["for_ms"].as_u64()
        } else {
            Some(args["for_ms"].as_u64().unwrap_or(10_000))
        };
        if args["wait"] == false {
            if live.state != "paused" {
                return Err(Fail::new(
                    "invalid_state",
                    "Operation is unavailable in this state.",
                ));
            }
            if ms.is_some_and(|ms| from / 1_000_000 + ms > MAX_SESSION_MS) {
                return Err(Fail::new(
                    "limit_exceeded",
                    "A session covers at most 4 hours of virtual time.",
                ));
            }
            live.process
                .as_mut()
                .expect("idle")
                .send(&json!({"op":"run","ms":ms,"until":until}));
            live.running_from = Some(from);
            live.started = Some(std::time::Instant::now());
            live.last_wall = None;
            live.state = "running";
            live.last_stop = Value::Null;
            return Ok(envelope(live));
        }
        let before = (
            live.record.tally,
            live.record.lines.len() + live.record.lines_dropped as usize,
        );
        let began = std::time::Instant::now();
        self.advance(ms, until, tick)?;
        let spent = wall_ms(began);
        let live = self.current.as_ref().expect("open");
        let record = &live.record;
        let mut reply = envelope(live);
        reply["stop"] = live.last_stop.clone();
        reply["advanced_ms"] = json!((record.t_ns - from) / 1_000_000);
        // Host time, the one figure here that differs between equal runs.
        stamp(&mut reply, spent, (record.t_ns - from) / 1_000_000);
        let pose = record.observation["truth"]["position_m"].clone();
        let printed = (record.lines.len() + record.lines_dropped as usize).saturating_sub(before.1);
        let tail: Vec<String> = record
            .lines
            .iter()
            .rev()
            .take(printed.min(5))
            .rev()
            .map(|(_, l)| l.chars().take(200).collect())
            .collect();
        reply["summary"] = json!({"position_m":pose,"yaw_rad":record.observation["truth"]["rpy_rad"][2],
            "bumps":record.tally.bumps - before.0.bumps,"cliffs":record.tally.cliffs - before.0.cliffs,
            "console_lines":printed,"console_tail":tail});
        Ok(reply)
    }
}
