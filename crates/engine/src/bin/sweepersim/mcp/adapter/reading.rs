// SPDX-License-Identifier: Apache-2.0
//! Tools that only read: catalog, resources, events, telemetry, pictures, verdicts.

use super::*;

impl Adapter {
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
            while self
                .current
                .as_ref()
                .is_some_and(|l| l.running_from.is_some())
                && std::time::Instant::now() < until
            {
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
                inputs.push(
                    ticket
                        .ok_or_else(|| {
                            Fail::new(
                                "unknown_ticket",
                                "Input ticket does not belong to this session.",
                            )
                        })?
                        .clone(),
                );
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

    pub(super) fn catalog(&self, args: &Value) -> Answer<Value> {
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
        // The scene to try first is a small one, quick to run, not the default house.
        let mut reply = json!({
            "model":chosen,"profile":"native","slots":self.default_slots(model),"scene":"bathroom","class":"synthetic",
            "buttons":BUTTONS,"step_ns":"1000000",
            "limits":{"sessions":1,"input_tickets":MAX_INPUTS,"ticks_per_step":10000,"ms_per_run":MAX_CALL_MS,
                "ms_per_session":MAX_SESSION_MS,"condition_resolution_ms":CHUNK_MS,"runs_kept":MAX_RUNS,
                "hang_timeout_s":self.options.hang,"batch_scenarios":MAX_SCENARIOS},
            "robots":self.models.iter().map(|model| {
                let mut entry = describe(model);
                entry["slots"] = json!(model.facts.slots);
                entry["libraries"] = self.libraries_of(model);
                entry
            }).collect::<Vec<_>>(),
            "slot_roles":roles(&model.facts.slots, ["application processor: navigates, wired to the lidar", "microcontroller: the motors and everything else"]),
            "docks":["sweepersim://dock/roborock_s50.sdf"],
            "names":"sweepersim://firmware-names lists every figure, input and output; a processor is given those of its robot that are wired to it.",
            "faults":sweepersim_engine::host::fault_kinds().iter().filter_map(|(kind, targets, values)| {
                let targets = sweepersim_engine::host::fault_targets(kind, targets, &model.facts);
                (!targets.is_empty()).then(|| json!({"fault":kind,"targets":targets,"values":values}))
            }).collect::<Vec<_>>(),
            "not_modelled":["magnetometer for firmware libraries","breakpoints","dust collection","communication faults between emulated processors on a board"],
            "link":{"modes":["between two processors with a firmware library each: bytes at the port's speed, with faults"]},
            "scenes":scenes,"artifacts":artifacts,
            "permissions":{"workspace":self.workspace.enabled(),"client_code":self.workspace.enabled() && self.options.allow_code,
                "emulated_linux":self.options.unicorn.is_some() && self.options.shim.is_some()},
            "next":"Read resource sweepersim://guide, sweepersim://firmware-interface and sweepersim://firmware-names (resource_read works too). firmware_template writes a starter crate; build it, firmware_register it, session_create, input_send start, sim_run, run_evaluate."
        });
        if model.facts.direct {
            reply["slot_roles"] = roles(
                &model.facts.slots,
                ["the one processor: everything is wired to it", ""],
            );
            reply["not_modelled"] = json!(not_modelled(&model.facts));
            reply["link"] = json!({"modes":[]});
            // Its Linux needs neither of the owner's options.
            reply["permissions"]["emulated_linux"] = json!(true);
            let own = sweepersim_robot_catalog::ROBOTS
                .iter()
                .filter_map(|r| r.station)
                .find(|s| Some(s.sdf) == model.facts.station);
            reply["docks"] = json!(own.map(|s| s.resource_uri).into_iter().collect::<Vec<_>>());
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
            .ok_or_else(|| {
                Fail::new("not_found", "No such resource.")
                    .hint("resources/list or sim_catalog name what exists.")
            })
    }

    pub(super) fn inspect(&mut self, args: &Value, tick: &mut Tick) -> Answer<Value> {
        let what = args["what"].as_str().unwrap_or("registers");
        if what == "registers" {
            only_without(args, &["address", "bytes"], "registers are read whole")?;
        }
        let own = self.options.own_mcu_images.clone();
        let motion = self.processor_slots().get(1).cloned();
        let live = self.idle(args)?;
        if !live.board {
            return Err(Fail::new(
                "unsupported",
                "A session of firmware libraries emulates no processor.",
            ));
        }
        let image = motion
            .and_then(|slot| live.recipe.slots.get(&slot))
            .cloned()
            .unwrap_or_default();
        let owned = self
            .artifacts
            .get(&image)
            .is_some_and(|a| a.kind == "mcu_image" && own.contains(&a.path));
        if !owned {
            return Err(Fail::new("permission_denied", "This image may not be read back.").hint(
                "Only an MCU image the owner declared as their own at launch (--own-mcu-image FILE) can be inspected; vendor images never.",
            ));
        }
        let done = self.exchange(
            json!({"op":"inspect","what":what,"address":args["address"],"bytes":args["bytes"]}),
            tick,
        )?;
        let mut reply = envelope(self.current.as_ref().expect("open"));
        for (key, value) in done["inspected"].as_object().into_iter().flatten() {
            reply[key] = value.clone();
        }
        Ok(reply)
    }

    pub(super) fn events(&self, args: &Value) -> Answer<Value> {
        let record = self.record(args)?;
        let after = args["after"].as_u64().unwrap_or(0) as usize;
        let limit = args["limit"].as_u64().unwrap_or(100) as usize;
        let kinds: Vec<&str> = args["kinds"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(Value::as_str)
            .collect();
        if kinds.iter().any(|k| !EVENT_KINDS.contains(k)) {
            return Err(
                invalid("No such event kind.").hint(format!("Kinds: {}.", EVENT_KINDS.join(", ")))
            );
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
        Ok(
            json!({"events":items,"next":next,"more":more,"total":record.events.len(),"dropped":record.events_dropped}),
        )
    }

    pub(super) fn console(&self, args: &Value) -> Answer<Value> {
        let record = self.record(args)?;
        let total = record.lines.len();
        let limit = args["limit"].as_u64().unwrap_or(50) as usize;
        let needle = args["contains"].as_str();
        // Line numbers count every line ever printed.
        let base = record.lines_dropped as usize;
        let matching = |(_, (_, l)): &(usize, &(f64, String))| needle.is_none_or(|n| l.contains(n));
        let lines: Vec<(usize, &(f64, String))> = match args["after"].as_u64() {
            Some(after) => record
                .lines
                .iter()
                .enumerate()
                .skip((after as usize).saturating_sub(base))
                .filter(matching)
                .take(limit)
                .collect(),
            None => {
                let mut tail: Vec<_> = record
                    .lines
                    .iter()
                    .enumerate()
                    .rev()
                    .filter(matching)
                    .take(limit)
                    .collect();
                tail.reverse();
                tail
            }
        };
        let next = lines
            .last()
            .map_or(args["after"].as_u64().unwrap_or(0) as usize, |(i, _)| {
                i + base + 1
            });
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

    pub(super) fn telemetry(&self, args: &Value) -> Answer<Value> {
        let record = self.record(args)?;
        let names: Vec<&str> = match args["fields"].as_array() {
            Some(list) => list.iter().filter_map(Value::as_str).collect(),
            None => vec![
                "x",
                "y",
                "yaw",
                "wheel.left.speed",
                "wheel.right.speed",
                "bumper",
            ],
        };
        let columns: Vec<usize> = names
            .iter()
            .map(|n| COLUMNS.iter().position(|c| c == n))
            .collect::<Option<_>>()
            .ok_or_else(|| {
                invalid("Unknown field.").hint(format!("Fields: {}.", COLUMNS.join(", ")))
            })?;
        let from = args["from_ms"].as_f64().unwrap_or(0.0);
        let to = args["to_ms"].as_f64().unwrap_or(f64::MAX);
        let selected: Vec<&Sample> = record
            .samples
            .iter()
            .filter(|s| s.t_ms() >= from && s.t_ms() <= to)
            .collect();
        let max = args["max_points"].as_u64().unwrap_or(100) as usize;
        let stride = selected.len().div_ceil(max).max(1);
        let rows: Vec<Value> = selected
            .iter()
            .enumerate()
            // Keep the last sample so that the end state is always visible.
            .filter(|(i, _)| i % stride == 0 || i + 1 == selected.len())
            .map(|(_, s)| {
                let mut row = vec![json!(s.t_ms())];
                row.extend(columns.iter().filter(|c| **c != 0).map(|c| {
                    s.values()
                        .get(*c)
                        .map_or(Value::Null, |v| json!(run_evaluation::round(*v)))
                }));
                Value::Array(row)
            })
            .collect();
        let mut header = vec!["t_ms"];
        header.extend(names.iter().filter(|n| **n != "t_ms"));
        Ok(
            json!({"columns":header,"rows":rows,"samples":selected.len(),"stride":stride,
            "layers":"x, y, yaw are ground truth; wheel.*.speed, wheel.*.pulses, imu.*, bumper, cliff are what the firmware was given; wheel.*.duty is what it commanded"}),
        )
    }

    pub(super) fn render(&self, args: &Value) -> Answer<Value> {
        let record = self.record(args)?;
        let view = args["view"].as_str().unwrap_or("top");
        if view == "map" && record.map.is_none() {
            return Err(Fail::new("not_found", "The firmware has reported no map.").hint("Print an `@map W H CELL X0 Y0 CELLS` line on the console; see sweepersim://firmware-interface."));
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
            std::fs::write(target, &bytes)
                .map_err(|_| Fail::new("io_error", "Cannot write the file."))?;
            reply["saved"] = json!(name);
        } else if format == "svg" {
            if bytes.len() > 200_000 {
                return Err(
                    Fail::new("limit_exceeded", "The SVG is too large to return.")
                        .hint("Give save_as, or use format png."),
                );
            }
            reply["svg"] = json!(String::from_utf8_lossy(&bytes));
        } else {
            // Picked up by the wire layer as an image content block.
            reply["_image"] = json!(sweepersim_engine::encoding::base64(&bytes));
        }
        Ok(reply)
    }

    pub(super) fn evaluate(&self, args: &Value) -> Answer<Value> {
        let record = self.record(args)?;
        let radius = args["radius_m"].as_f64().unwrap_or(record.radius);
        if !(0.02..=1.0).contains(&radius) {
            return Err(invalid("radius_m must be 0.02..1.0"));
        }
        let mut metrics = record.evaluate(radius);
        if !record.observation["link"].is_null() {
            metrics["link"] = record.observation["link"].clone();
        }
        let mut reply =
            json!({"metrics":metrics,"digest":digest_of(record),"artifacts":record.artifacts});
        if let Some(asserts) = args["assert"].as_array() {
            let (passed, results) = assert::assertions(record, &reply["metrics"], asserts)?;
            reply["passed"] = json!(passed);
            reply["assertions"] = Value::Array(results);
        }
        Ok(reply)
    }

    pub(super) fn compare(&self, args: &Value) -> Answer<Value> {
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
            let ([ax, ay, _], [bx, by, _]) = (x.pose(), y.pose());
            let d = (ax - bx).hypot(ay - by);
            apart = apart.max(d);
            if diverged.is_none() && (d > 0.001 || x.t_ms() != y.t_ms()) {
                diverged = Some(x.t_ms());
            }
        }
        let (ma, mb) = (a.evaluate(a.radius), b.evaluate(b.radius));
        let mut table = Map::new();
        for name in [
            "duration_s",
            "distance_m",
            "collisions.count",
            "cliff_events",
            "coverage.fraction",
            "from_start_m",
            "stationary_s",
            "odometry.final_m",
            "map.occupied_precision",
            "map.wall_recall",
            "dock.distance_m",
            "crashed",
        ] {
            let get = |m: &Value| {
                name.split('.')
                    .try_fold(m, |v, k| v.get(k))
                    .cloned()
                    .unwrap_or(Value::Null)
            };
            table.insert(name.into(), json!({"a":get(&ma),"b":get(&mb)}));
        }
        Ok(
            json!({"comparison":table,"identical":digest_of(a) == digest_of(b),"first_divergence_ms":diverged,
            "max_separation_m":run_evaluation::round(apart),"artifacts":{"a":a.artifacts,"b":b.artifacts},
            "scenes":[a.scene.id, b.scene.id]}),
        )
    }

    pub(super) fn export(&self, args: &Value) -> Answer<Value> {
        only_without(
            args,
            &["slot", "from_ms", "to_ms"],
            "what=record writes the whole run",
        )?;
        let record = self.record(args)?;
        let name = args["path"].as_str().unwrap_or("");
        let target = self.workspace.target(name)?;
        let mut out = String::new();
        let mut line = |v: Value| {
            out.push_str(&v.to_string());
            out.push('\n');
        };
        line(
            json!({"record":"run","scene":record.scene.id,"start_pose":record.start,"artifacts":record.artifacts,
            "t_ns":record.t_ns,"columns":COLUMNS}),
        );
        for s in &record.samples {
            line(json!({"record":"sample","v":s.values()}));
        }
        for e in &record.events {
            line(json!({"record":"event","v":e}));
        }
        for (t, text) in &record.lines {
            line(json!({"record":"console","t_ms":t,"text":text}));
        }
        line(
            json!({"record":"summary","metrics":record.evaluate(record.radius),"digest":digest_of(record),"failure":record.crash}),
        );
        std::fs::write(target, &out)
            .map_err(|_| Fail::new("io_error", "Cannot write the file."))?;
        Ok(json!({"saved":name,"bytes":out.len(),"lines":out.lines().count()}))
    }
}

/// What each slot of a robot is, in the order of its slots.
fn roles(slots: &[String], texts: [&str; 2]) -> Value {
    Value::Object(
        slots
            .iter()
            .zip(texts)
            .map(|(slot, text)| (slot.clone(), json!(text)))
            .collect(),
    )
}
