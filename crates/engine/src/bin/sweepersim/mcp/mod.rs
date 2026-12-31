// SPDX-License-Identifier: Apache-2.0
//! `sweepersim mcp`: the simulator as a test bench for robot firmware, served
//! over standard input and output. This module is the wire layer; `adapter`
//! holds the tools and `worker` the process each session runs in.
use sweepersim_error::Error;
mod adapter;
mod artifact;
mod assert;
mod fail;
mod process;
mod render;
mod resources;
mod scene_features;
mod scenes;
pub mod worker;
mod workspace;

use super::{exit, Exit};
use adapter::Adapter;
use fail::{Answer, Fail};
use serde_json::{json, Value};
use std::{
    collections::VecDeque,
    io::{self, BufRead, Read, Write},
    sync::mpsc::{self, Receiver},
    time::{Duration, Instant},
};

const DISCOVERY_REVISION: &str = "2026-07-28";
const HANDSHAKE_REVISION: &str = "2025-11-25";
const VERSION: &str = "io.modelcontextprotocol/protocolVersion";
const CAPS: &str = "io.modelcontextprotocol/clientCapabilities";
const MAX_LINE: usize = 64 * 1024;
const INVALID: i32 = -32602;

const INSTRUCTIONS: &str = "SweeperSim is a test bench for robot vacuum firmware, on the robots its owner serves with --robot: the built-in Roborock S50 and S6 Pure, Xiaomi Mijia G1 and SwitchBot K10+, and descriptions of the owner's. Start with sim_catalog, then read resources sweepersim://guide and sweepersim://firmware-names (tool resource_read reads them too). sweepersim://firmware-interface is the full contract. Loop: firmware_template, build with cargo, firmware_register, session_create, input_send start, sim_run, run_evaluate, render; session_reset loads a rebuilt library.";

const PROMPTS: [(&str, &str, &str); 3] = [
    ("write_firmware", "Write a robot's firmware from nothing.",
     "Write vacuum robot firmware and test it on SweeperSim. 1. Call sim_catalog and resource_read sweepersim://guide, sweepersim://firmware-names and sweepersim://abi/sweepersim_firmware.h. 2. firmware_template, build it, firmware_register it. 3. Bring up in order, proving each with telemetry_query and render: wheels turn, odometry (print @pose), bumper reaction, cliff reaction, wall following, mapping (print @map), coverage, return to the dock (print @phase at each change). 4. Keep a batch_run suite with assertions over scenes bathroom, house, house_dock and your own; run it after every change. Never claim a behaviour you have not seen in a run."),
    ("debug_crash", "Find why a firmware crashed, hung or misbehaved.",
     "A SweeperSim session failed. Read session_status (failure.details.console_tail), console_read, events_read and telemetry_query around last_committed_ns, and render the top view. Form one hypothesis, add a console line that would disprove it, rebuild, session_replay the run, and compare with run_compare."),
    ("bringup_linux", "Package firmware for the emulated board and debug its boot.",
     "Read resources sweepersim://linux-boot (what your kernel must satisfy). sim_catalog shows whether emulated Linux is available. Register your own kernel and boot directory with firmware_register (kind linux_boot) and an MCU image (kind mcu_image), create a board session with duration_ms, then sim_run with a console condition for your boot banner and read events_read kinds [\"console\",\"uart\",\"fault\"]."),
];

pub fn serve(args: &[String]) -> Exit {
    let adapter = match Adapter::launch(args) {
        Ok(a) => a,
        Err(message) => return exit(2, message),
    };
    let mut server = Server {
        adapter,
        tools: tools(),
        handshake: Handshake::New,
        input: reader(),
        backlog: VecDeque::new(),
    };
    match server.run(io::stdout().lock()) {
        Ok(()) => exit(0, "success"),
        Err(_) => exit(3, "stdio transport closed"),
    }
}

enum Line {
    Data(Vec<u8>),
    TooLong,
}

/// Read on a thread so that a cancellation can arrive during a long run.
fn reader() -> Receiver<Line> {
    let (tx, rx) = mpsc::sync_channel(64);
    std::thread::spawn(move || {
        let mut input = io::stdin().lock();
        loop {
            let mut buf = Vec::new();
            match input
                .by_ref()
                .take((MAX_LINE + 1) as u64)
                .read_until(b'\n', &mut buf)
            {
                Ok(0) | Err(_) => break,
                Ok(_) => {}
            }
            let line = if buf.len() > MAX_LINE {
                if !buf.ends_with(b"\n") && input.skip_until(b'\n').is_err() {
                    break;
                }
                Line::TooLong
            } else {
                Line::Data(buf)
            };
            if tx.send(line).is_err() {
                break;
            }
        }
    });
    rx
}

#[derive(PartialEq)]
enum Handshake {
    New,
    Initialized,
    Ready,
}
struct Server {
    adapter: Adapter,
    tools: Vec<Value>,
    handshake: Handshake,
    input: Receiver<Line>,
    /// Lines read while a tool was executing, in order.
    backlog: VecDeque<Line>,
}

fn info() -> Value {
    json!({"name":"sweepersim","version":sweepersim_engine::VERSION})
}

fn capabilities() -> Value {
    json!({"tools":{},"resources":{},"prompts":{}})
}

fn tools() -> Vec<Value> {
    let mut list: Vec<Value> =
        serde_json::from_str(include_str!("tools.json")).expect("packaged tool schemas");
    for tool in &mut list {
        let out = tool
            .as_object_mut()
            .expect("tool object")
            .remove("out")
            .unwrap_or_default();
        let mut properties = json!({"session":{"type":"string"},"generation":{"type":"string"},
            "state":{"enum":["created","paused","running","stopped","failed"]},
            "clock":{"type":"object","required":["committed_ns"],"properties":{"committed_ns":{"type":"string"}}},
            "error":{"type":"object","required":["code","message"],"properties":{"code":{"type":"string"},"message":{"type":"string"},"hint":{"type":"string"},"details":{}}}});
        for key in out
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(Value::as_str)
        {
            properties[key] = json!({});
        }
        let read_only = tool["readOnly"] == true;
        let destructive = tool["destructive"] == true;
        let object = tool.as_object_mut().expect("tool object");
        object.remove("readOnly");
        object.remove("destructive");
        tool["annotations"] =
            json!({"readOnlyHint":read_only,"destructiveHint":destructive,"openWorldHint":false});
        tool["outputSchema"] =
            json!({"type":"object","properties":properties,"additionalProperties":false});
    }
    list
}

fn error(id: &Value, code: i32) -> Value {
    let message = match code {
        -32700 => "Parse error",
        -32600 => "Invalid Request",
        -32601 => "Method not found",
        -32022 => "Unsupported protocol version",
        _ => "Invalid params",
    };
    json!({"jsonrpc":"2.0","id":id,"error":{"code":code,"message":message}})
}

fn invalid_params(id: &Value, detail: &str) -> Value {
    let mut e = error(id, INVALID);
    e["error"]["message"] = json!(format!("Invalid params: {detail}"));
    e
}

/// The published schemas use only this subset of JSON Schema. Messages name
/// the schema's own words, never the client's values.
fn check(schema: &Value, value: &Value, at: &str) -> Result<(), Error> {
    let what = if at.is_empty() { "arguments" } else { at };
    if let Some(choices) = schema["enum"].as_array() {
        if !choices.contains(value) {
            let names: Vec<&str> = choices.iter().filter_map(Value::as_str).collect();
            return Err(Error::refused(format!(
                "{what} must be one of {}",
                names.join(", ")
            )));
        }
    }
    let Some(kind) = schema["type"].as_str() else {
        return Ok(());
    };
    let fits = match kind {
        "object" => value.is_object(),
        "array" => value.is_array(),
        "boolean" => value.is_boolean(),
        "string" => value.is_string(),
        "integer" => value.as_u64().is_some(),
        "number" => value.as_f64().is_some_and(f64::is_finite),
        _ => false,
    };
    if !fits {
        let kind = if kind == "integer" {
            "non-negative integer"
        } else {
            kind
        };
        return Err(Error::refused(format!("{what} must be of type {kind}")));
    }
    if let Some(n) = value.as_f64() {
        let low = schema["minimum"].as_f64();
        let high = schema["maximum"].as_f64();
        if low.is_some_and(|m| n < m) || high.is_some_and(|m| n > m) {
            return Err(Error::refused(format!(
                "{what} must lie in {}..{}",
                low.map_or(String::new(), |v| v.to_string()),
                high.map_or(String::new(), |v| v.to_string())
            )));
        }
    }
    if let (Some(text), Some(max)) = (value.as_str(), schema["maxLength"].as_u64()) {
        if text.len() as u64 > max {
            return Err(Error::refused(format!("{what} is longer than {max} bytes")));
        }
    }
    if let Some(object) = value.as_object() {
        for name in schema["required"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(Value::as_str)
        {
            if !object.contains_key(name) {
                return Err(Error::refused(format!("{what} lacks {name}")));
            }
        }
        for (name, inner) in object {
            match schema["properties"].get(name) {
                Some(property) => {
                    let path = if at.is_empty() {
                        name.clone()
                    } else {
                        format!("{at}.{name}")
                    };
                    check(property, inner, &path)?;
                }
                None if schema["additionalProperties"] == false => {
                    let known: Vec<&str> = schema["properties"]
                        .as_object()
                        .map_or(Vec::new(), |p| p.keys().map(String::as_str).collect());
                    return Err(Error::refused(format!(
                        "{what} has an unknown member; allowed: {}",
                        known.join(", ")
                    )));
                }
                None => {}
            }
        }
    }
    if let Some(items) = value.as_array() {
        let min = schema["minItems"].as_u64().unwrap_or(0);
        let max = schema["maxItems"].as_u64().unwrap_or(256);
        if (items.len() as u64) < min || items.len() as u64 > max {
            return Err(Error::refused(format!(
                "{what} must hold {min}..{max} items"
            )));
        }
        for (i, item) in items.iter().enumerate() {
            check(&schema["items"], item, &format!("{what}[{i}]"))?;
        }
    }
    Ok(())
}

impl Server {
    fn run(&mut self, mut output: impl Write) -> io::Result<()> {
        loop {
            let line = match self.backlog.pop_front() {
                Some(line) => line,
                None => match self.input.recv() {
                    Ok(line) => line,
                    Err(_) => return Ok(()),
                },
            };
            let response = match line {
                Line::TooLong => error(&Value::Null, -32600),
                Line::Data(buf) => match serde_json::from_slice(&buf) {
                    Ok(req) => match self.request(req, &mut output) {
                        Some(r) => r,
                        None => continue,
                    },
                    Err(_) => error(&Value::Null, -32700),
                },
            };
            write_line(&mut output, &response)?;
        }
    }

    fn request(&mut self, req: Value, output: &mut impl Write) -> Option<Value> {
        if req["jsonrpc"] != "2.0" || !req["method"].is_string() {
            return Some(error(&Value::Null, -32600));
        }
        let method = req["method"].as_str().unwrap();
        let Some(id) = req.get("id") else {
            if method == "notifications/initialized" && self.handshake == Handshake::Initialized {
                self.handshake = Handshake::Ready;
            }
            return None;
        };
        if !(id.is_string() || id.is_i64() || id.is_u64()) {
            return Some(error(&Value::Null, -32600));
        }
        let empty = json!({});
        let p = req.get("params").unwrap_or(&empty);
        if !p.is_object() || p.get("_meta").is_some_and(|v| !v.is_object()) {
            return Some(error(id, INVALID));
        }
        let meta = &p["_meta"];
        let uses_request_metadata = meta.get(VERSION).is_some();
        if uses_request_metadata {
            let Some(revision) = meta[VERSION].as_str() else {
                return Some(error(id, INVALID));
            };
            if revision != DISCOVERY_REVISION {
                // Only a date-shaped revision is echoed into a version error.
                if revision.len() != 10
                    || !revision.bytes().enumerate().all(|(i, b)| {
                        if matches!(i, 4 | 7) {
                            b == b'-'
                        } else {
                            b.is_ascii_digit()
                        }
                    })
                {
                    return Some(error(id, INVALID));
                }
                let mut e = error(id, -32022);
                e["error"]["data"] = json!({"supported":[DISCOVERY_REVISION,HANDSHAKE_REVISION],"requested":revision});
                return Some(e);
            }
            if !meta[CAPS].is_object() {
                return Some(error(id, INVALID));
            }
        } else if method != "initialize" && self.handshake != Handshake::Ready {
            return Some(invalid_params(id, "send initialize and notifications/initialized first, or the 2026-07-28 metadata in every request"));
        }
        let paged = p.get("cursor").is_some();
        let result = match method {
            "initialize" if !uses_request_metadata && self.handshake == Handshake::New => {
                if !p["protocolVersion"].is_string()
                    || !p["capabilities"].is_object()
                    || !p["clientInfo"]["name"].is_string()
                    || !p["clientInfo"]["version"].is_string()
                {
                    return Some(error(id, INVALID));
                }
                self.handshake = Handshake::Initialized;
                json!({"protocolVersion":HANDSHAKE_REVISION,"serverInfo":info(),"capabilities":capabilities(),"instructions":INSTRUCTIONS})
            }
            "server/discover" if uses_request_metadata => {
                json!({"supportedVersions":[DISCOVERY_REVISION,HANDSHAKE_REVISION],"capabilities":capabilities(),"instructions":INSTRUCTIONS,
                "_meta":{"io.modelcontextprotocol/serverInfo":info()}})
            }
            "ping" => json!({}),
            "tools/list" | "resources/list" | "prompts/list" | "resources/templates/list"
                if paged =>
            {
                return Some(invalid_params(id, "lists have a single page"))
            }
            "tools/list" => json!({"tools":self.tools}),
            "resources/list" => json!({"resources":self.adapter.resources()}),
            "resources/templates/list" => json!({"resourceTemplates":[]}),
            "resources/read" => {
                let uri = p["uri"].as_str().unwrap_or("");
                match self.adapter.resource(uri) {
                    Ok((mime, text)) => {
                        json!({"contents":[{"uri":uri,"mimeType":mime,"text":text}]})
                    }
                    Err(fail) => return Some(invalid_params(id, &fail.message)),
                }
            }
            "prompts/list" => {
                json!({"prompts":PROMPTS.iter().map(|(name, description, _)| json!({"name":name,"description":description})).collect::<Vec<_>>()})
            }
            "prompts/get" => match PROMPTS.iter().find(|(name, _, _)| p["name"] == *name) {
                Some((_, description, text)) => json!({"description":description,
                    "messages":[{"role":"user","content":{"type":"text","text":text}}]}),
                None => return Some(invalid_params(id, "no such prompt; see prompts/list")),
            },
            "tools/call" => match self.call(p, id, output) {
                Ok(v) => v,
                Err(detail) => return Some(invalid_params(id, &detail.to_string())),
            },
            _ => return Some(error(id, -32601)),
        };
        let mut reply = json!({"jsonrpc":"2.0","id":id,"result":result});
        if uses_request_metadata {
            reply["result"]["resultType"] = json!("complete")
        }
        Some(reply)
    }

    fn call(
        &mut self,
        params: &Value,
        id: &Value,
        output: &mut impl Write,
    ) -> Result<Value, Error> {
        let name = params["name"]
            .as_str()
            .ok_or_else(|| Error::refused("tools/call needs a tool name"))?;
        let tool = self
            .tools
            .iter()
            .find(|t| t["name"] == name)
            .ok_or_else(|| Error::refused("unknown tool; see tools/list"))?;
        let empty = json!({});
        let args = params.get("arguments").unwrap_or(&empty);
        check(&tool["inputSchema"], args, "")?;
        if name == "session_status"
            && args.get("input_tickets").is_some()
            && args.get("session").is_none()
        {
            return Err(Error::refused("input_tickets needs session"));
        }
        if args
            .get("generation")
            .is_some_and(|v| v.as_str().unwrap_or("").parse::<u64>().is_err())
        {
            return Err(Error::refused(
                "generation is the decimal string a session reply carries",
            ));
        }
        let token = params["_meta"].get("progressToken").cloned();
        let mut reported = Instant::now();
        let mut cancelled = false;
        let (input, backlog) = (&self.input, &mut self.backlog);
        let mut tick = |from: u64, now: u64| {
            while let Ok(line) = input.try_recv() {
                if let Line::Data(buf) = &line {
                    let message: Value = serde_json::from_slice(buf).unwrap_or_default();
                    if message["method"] == "notifications/cancelled"
                        && message["params"]["requestId"] == *id
                    {
                        cancelled = true;
                        continue;
                    }
                }
                backlog.push_back(line);
            }
            if let Some(token) = &token {
                if reported.elapsed() >= Duration::from_millis(500) {
                    reported = Instant::now();
                    let note = json!({"jsonrpc":"2.0","method":"notifications/progress","params":{"progressToken":token,
                        "progress":now,"message":format!("virtual time {:.1} s, {:.1} s into this call", now as f64 / 1e9, (now - from.min(now)) as f64 / 1e9)}});
                    let _ = write_line(output, &note);
                }
            }
            cancelled
        };
        let answer: Answer = self.adapter.call(name, args, &mut tick);
        let mut data = answer.unwrap_or_else(|fail: Fail| json!({"error":fail.json()}));
        let image = data.as_object_mut().and_then(|o| o.remove("_image"));
        let mut content = vec![json!({"type":"text","text":data.to_string()})];
        if let Some(image) = image {
            content.push(json!({"type":"image","mimeType":"image/png","data":image}));
        }
        Ok(
            json!({"isError":data.get("error").is_some(),"content":content,"structuredContent":data}),
        )
    }
}

fn write_line(output: &mut impl Write, value: &Value) -> io::Result<()> {
    serde_json::to_writer(&mut *output, value)?;
    output.write_all(b"\n")?;
    output.flush()
}
