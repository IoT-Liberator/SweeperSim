// SPDX-License-Identifier: Apache-2.0
//! `sweepersim mcp-worker`: one session in its own process.
//!
//! The MCP server never loads client code. It starts this process for each
//! session; the process owns an `EngineHost` and drives the same `Session`
//! contract as `sweepersim run`. A firmware that crashes takes down this
//! process only, and one that hangs is killed by the server.
//!
//! The protocol is private to the two halves: one JSON object per line, on
//! the process's original standard output. Anything the firmware prints goes
//! to the console file the server passed as standard error.

use super::super::{options::{RunSpec, START_PRESS_AT}, run::session_config};
use sweepersim_engine::{
    derived::Slip,
    derived::Travel,
    host::{
        json as host_json, request_board_features, robot_facts, EngineHost, HostSettings, LinkConfig, LinkFaultKind,
        LinkFaultRule, RecordInputs,
    },
    session::*,
};
use serde_json::{json, Value};
use std::{
    fs::File,
    io::{BufRead, Read, Seek, SeekFrom, Write},
    num::{NonZeroU32, NonZeroUsize},
    path::PathBuf,
    sync::{mpsc, Arc},
    time::Duration,
};

const MS: u64 = 1_000_000;
/// Virtual milliseconds between condition checks and published samples.
pub const CHUNK_MS: u64 = 10;
/// A firmware that writes more than this to its console is stopped.
const CONSOLE_LIMIT: u64 = 16 << 20;

/// The original standard output, kept for the protocol. Standard output
/// itself is redirected to the console so that a `printf` in the firmware
/// cannot corrupt the exchange with the server.
fn protocol_output() -> Box<dyn Write> {
    #[cfg(unix)]
    {
        use std::os::fd::FromRawFd;
        extern "C" {
            fn dup(fd: i32) -> i32;
            fn dup2(from: i32, to: i32) -> i32;
        }
        // SAFETY: descriptors 1 and 2 are open; the duplicate is owned here.
        unsafe {
            let copy = dup(1);
            if copy >= 0 && dup2(2, 1) >= 0 {
                return Box::new(File::from_raw_fd(copy));
            }
        }
    }
    Box::new(std::io::stdout())
}

struct Console {
    file: Option<File>,
    offset: u64,
}

impl Console {
    fn read_new(&mut self) -> Result<String, ()> {
        let Some(file) = &mut self.file else { return Ok(String::new()) };
        let end = file.seek(SeekFrom::End(0)).unwrap_or(self.offset);
        if end > CONSOLE_LIMIT {
            return Err(());
        }
        if end <= self.offset {
            return Ok(String::new());
        }
        let mut bytes = vec![0; (end - self.offset) as usize];
        if file.seek(SeekFrom::Start(self.offset)).is_err() || file.read_exact(&mut bytes).is_err() {
            return Ok(String::new());
        }
        // Keep a split UTF-8 character for the next read.
        let usable = match std::str::from_utf8(&bytes) {
            Ok(_) => bytes.len(),
            Err(e) if e.error_len().is_none() => e.valid_up_to(),
            Err(_) => bytes.len(),
        };
        self.offset += usable as u64;
        Ok(String::from_utf8_lossy(&bytes[..usable]).into_owned())
    }
}

/// What one chunk observed, for the stop conditions.
#[derive(Default)]
struct Chunk {
    bumper_rose: bool,
    cliff_rose: bool,
    console: String,
}

struct Worker {
    out: Box<dyn Write>,
    console: Console,
    host: EngineHost,
    session: Arc<dyn Session>,
    key: SessionKey,
    board: bool,
    /// The processor slots, the navigating one first.
    slots: [String; 2],
    end: Option<VirtualTime>,
    cursor: Option<Cursor>,
    tickets: Vec<(String, InjectionTicket)>,
    pose: [f64; 3],
    wheels: [f64; 2],
    last_ray_at: u64,
    truths: Vec<Value>,
    /// The board's sensor view, latest value of each name.
    sense: std::collections::BTreeMap<String, f64>,
    /// The processor link's counters, by `<direction>.<name>`.
    link: std::collections::BTreeMap<String, f64>,
    /// The wheel slip so far, and the physics row it has been counted to.
    slip: Slip,
    counted: (u32, u64),
}

/// Board values whose changes are events of their own.
const SWITCHES: [&str; 8] = [
    "bin.removed", "cap.pressed", "wheel.left.hanging", "wheel.right.hanging",
    "dock.present", "charger.gate", "charger.charging", "battery.cut",
];

fn reason_text(e: &SessionError) -> String {
    match e {
        SessionError::InvalidState { detail, .. } => detail.clone(),
        SessionError::InvalidArgument { detail } => detail.clone(),
        SessionError::Refused { detail, .. } => detail.clone(),
        SessionError::Unsupported { detail, .. } => detail.clone(),
        SessionError::BackendFailure { detail, .. } => detail.clone(),
    }
}

fn code_of(e: &SessionError) -> &'static str {
    match e {
        SessionError::InvalidState { .. } => "invalid_state",
        SessionError::InvalidArgument { .. } => "invalid_argument",
        SessionError::Refused { code, .. } => code,
        SessionError::Unsupported { .. } => "unsupported",
        SessionError::BackendFailure { .. } => "firmware_error",
    }
}

fn failure(e: &SessionError) -> Value {
    json!({"code":code_of(e),"message":reason_text(e)})
}

fn state_name(state: SessionState) -> &'static str {
    host_json::state(state)
}

/// Events worth keeping: contacts, keys, inputs, bytes on buses, console
/// lines and faults. Periodic samples travel in the chunk's sample row.
fn keep(entry: &EventEntry, tickets: &[(String, InjectionTicket)]) -> Option<Value> {
    let t = entry.stamp.time.0;
    let mut v = match &entry.event {
        Event::Sensor(s) => {
            let id = s.sensor.0.as_str();
            let Some(SensorValue::Bumper(active) | SensorValue::Cliff(active)) = s.value else { return None };
            // A floor sensor's signal is its name with `.drop`.
            let (kind, which) = match id.strip_suffix(".drop") {
                Some(sensor) => ("cliff", sensor),
                None => id.split_once('.')?,
            };
            json!({"kind":kind,"which":which,"active":active})
        }
        Event::Channel { id, value: ChannelValue::Digital(level) } if id.0.starts_with("panel.key.") => {
            json!({"kind":"key","which":id.0.trim_start_matches("panel.key."),"active":level})
        }
        Event::Channel { id, value: ChannelValue::Bytes(bytes) } => json!({"kind":"uart","channel":id.0,
            "hex":bytes.iter().map(|b| format!("{b:02x}")).collect::<String>()}),
        Event::Channel { .. } => {
            let mut all: Value = serde_json::from_str(&host_json::event(entry, entry.cursor.next)).ok()?;
            let object = all.as_object_mut()?;
            for k in ["record", "seq", "t_ns", "type"] {
                object.remove(k);
            }
            all["kind"] = json!("bus");
            all
        }
        Event::ConsoleLine { channel, bytes } => json!({"kind":"console","channel":channel.0,
            "text":String::from_utf8_lossy(bytes)}),
        Event::InjectionApplied(id) => {
            let name = tickets.iter().find(|(_, t)| t.id == *id).map(|(n, _)| n.as_str());
            json!({"kind":"input_applied","input":name})
        }
        Event::Fault { slot, detail, .. } => json!({"kind":"fault","slot":slot.as_ref().map(|s| &s.0),"text":detail}),
        // A board logs its rays and poses; the poses reach the samples instead.
        Event::Log(text) if text.starts_with("SCAN_RAYS") || text.starts_with("POSE ") => return None,
        Event::Log(text) if text.starts_with("LINK ") => {
            let mut frame: Value = serde_json::from_str(&text["LINK ".len()..]).ok()?;
            frame["kind"] = json!("link");
            frame
        }
        Event::Log(text) => match text.strip_prefix("DISTURBANCE ") {
            Some(what) => {
                let mut words = what.split(' ');
                let (kind, target, state) = (words.next(), words.next(), words.next());
                json!({"kind":"disturbance","fault":kind,"target":target,"active":state == Some("on"),"text":what})
            }
            None => json!({"kind":"log","text":text}),
        },
        Event::Loss { count, .. } => json!({"kind":"loss","count":count}),
        Event::Estimate(e) => {
            let map: Value = serde_json::from_str(&host_json::estimate(e)).ok()?;
            json!({"kind":"estimate","estimate":{"sampled_ns":map["sampled_ns"],"pose":map["pose"]}})
        }
        Event::Signal { .. } | Event::Contact(_) | Event::Truth(_) | Event::State(_) => return None,
        // An agent asks for these itself.
        Event::Tracing(_) | Event::Key { .. } => return None,
    };
    v["t_ns"] = json!(t);
    Some(v)
}

impl Worker {
    fn send(&mut self, value: &Value) {
        // A closed pipe means the server is gone; there is nobody to tell.
        if writeln!(self.out, "{value}").and_then(|()| self.out.flush()).is_err() {
            end(0);
        }
    }

    fn info(&self) -> Result<SessionInfo, SessionError> {
        self.session.info()
    }

    fn events(&mut self, chunk: &mut Chunk) -> Vec<Value> {
        let mut kept = Vec::new();
        loop {
            let query = EventQuery {
                since: self.cursor,
                from: None,
                before: None,
                filter: EventFilter::default(),
                limit: NonZeroUsize::new(4096).unwrap(),
                max_bytes: NonZeroUsize::new(16 << 20).unwrap(),
            };
            let Ok(page) = self.session.events(self.key, query) else { break };
            for entry in &page.items {
                if let Event::Truth(t) = &entry.event {
                    if self.board {
                        let p = t.pose;
                        self.truths.push(json!([entry.stamp.time.0 as f64 / MS as f64, p.position_m[0], p.position_m[1], p.rpy_rad[2]]));
                    }
                }
                if let Event::Signal { id, value } = &entry.event {
                    if let Some(name) = id.0.strip_prefix("link.") {
                        self.link.insert(name.to_owned(), *value);
                    }
                    if sweepersim_engine::is_board_signal(&id.0) {
                        let name = id.0.as_str();
                        let was = self.sense.insert(name.to_owned(), *value);
                        // The first sample reports only what is already on.
                        if SWITCHES.contains(&name) && was.unwrap_or(0.0) != *value {
                            kept.push(json!({"kind":"board","which":name,"active":*value != 0.0,"t_ns":entry.stamp.time.0}));
                        }
                    }
                }
                if let Some(v) = keep(entry, &self.tickets) {
                    if v["active"] == true {
                        chunk.bumper_rose |= v["kind"] == "bumper";
                        chunk.cliff_rose |= v["kind"] == "cliff";
                    }
                    kept.push(v);
                }
            }
            self.cursor = Some(page.next);
            if !page.more {
                break;
            }
        }
        kept
    }

    /// Publish everything new since the previous chunk.
    fn chunk(&mut self) -> Result<Chunk, Value> {
        let mut chunk = Chunk::default();
        let events = self.events(&mut chunk);
        let console = self.console.read_new().map_err(|()| {
            json!({"code":"limit_exceeded","message":"The firmware wrote more than 16 MiB to its console."})
        })?;
        chunk.console.clone_from(&console);
        // What an emulated processor prints arrives as events.
        for event in events.iter().filter(|e| e["kind"] == "console") {
            chunk.console.push_str(event["text"].as_str().unwrap_or(""));
            chunk.console.push('\n');
        }
        let info = self.info().map_err(|e| failure(&e))?;
        let mut row = Value::Null;
        let mut rays = Vec::new();
        if let Ok(obs) = self.session.observation(self.key) {
            let pose = obs.truth.pose;
            self.pose = [pose.position_m[0], pose.position_m[1], pose.rpy_rad[2]];
            if !self.board && !obs.actuators.is_empty() {
                let (mut duty, mut pulses, mut bumper, mut cliff) = ([0.0; 2], [0u64; 2], 0u32, 0u32);
                let mut floors = 0u32;
                let (mut gyro, mut accel) = ([0.0; 3], [0.0; 3]);
                for a in &obs.actuators {
                    match a.channel.0.as_str() {
                        "wheel.left.duty" => duty[0] = a.duty,
                        "wheel.right.duty" => duty[1] = a.duty,
                        _ => {}
                    }
                }
                for s in &obs.sensors {
                    let id = s.sensor.0.as_str();
                    match s.value.as_ref() {
                        Some(SensorValue::EncoderCount { pulses: p, rim_speed_m_s }) => {
                            let i = usize::from(id == "wheel.right.pulses");
                            pulses[i] = *p;
                            self.wheels[i] = *rim_speed_m_s;
                        }
                        Some(SensorValue::Imu { accel_m_s2, gyro_rad_s, .. }) => {
                            accel = *accel_m_s2;
                            gyro = *gyro_rad_s;
                        }
                        Some(SensorValue::Bumper(true)) => bumper |= if id == "bumper.left" { 1 } else { 2 },
                        // One bit for each floor sensor, in the order they come.
                        Some(SensorValue::Cliff(on)) => {
                            cliff |= u32::from(*on) << floors.min(31);
                            floors += 1;
                        }
                        Some(SensorValue::LidarFrame { rays: frame, .. }) => {
                            if frame.last().is_some_and(|r| r.at.0 > self.last_ray_at) {
                                for r in frame.iter().filter(|r| r.at.0 > self.last_ray_at) {
                                    rays.push(json!([r.angle_rad, r.range_m.unwrap_or(0.0)]));
                                }
                                self.last_ray_at = frame.last().map_or(0, |r| r.at.0);
                            }
                        }
                        _ => {}
                    }
                }
                row = json!([
                    info.clock.committed.0 as f64 / MS as f64, self.pose[0], self.pose[1], self.pose[2],
                    duty[0], duty[1], self.wheels[0], self.wheels[1], pulses[0], pulses[1], bumper, cliff,
                    gyro[2], accel[0], accel[1]
                ]);
            }
        }
        let mut body = json!({"t":info.clock.committed.0,"e":events});
        if !row.is_null() {
            body["s"] = json!([row]);
        } else if !self.truths.is_empty() {
            body["s"] = Value::Array(std::mem::take(&mut self.truths));
        }
        if !console.is_empty() {
            body["l"] = json!(console);
        }
        // How far the console file has been forwarded, for after a crash.
        body["o"] = json!(self.console.offset);
        if !rays.is_empty() {
            body["r"] = Value::Array(rays);
        }
        body["slip"] = json!(self.count_slip());
        self.send(&json!({ "chunk": body }));
        Ok(chunk)
    }

    /// Take in the physics rows since the last look.
    fn count_slip(&mut self) -> f64 {
        if let Ok(readouts) = self.session.readouts(self.key) {
            let (run, after) = self.counted;
            let (slip, counted) = (&mut self.slip, &mut self.counted);
            readouts.forces(run, after, usize::MAX, |_, row| {
                slip.row(&row);
                *counted = (row.run, row.sequence);
            });
        }
        self.slip.seconds()
    }

    /// The observation exactly as the libraries are given it, and truth.
    fn observation(&self) -> Value {
        let Ok(obs) = self.session.observation(self.key) else {
            return Value::Null;
        };
        let p = obs.truth.pose;
        let truth = json!({"frame":"world","at_ns":obs.truth.at.0.to_string(),"position_m":p.position_m,"rpy_rad":p.rpy_rad});
        let mut sensors = serde_json::Map::new();
        for s in &obs.sensors {
            let id = s.sensor.0.as_str();
            let mut fields = match s.value.as_ref() {
                Some(SensorValue::Imu { accel_m_s2, gyro_rad_s, .. }) => {
                    json!({"frame":"imu","accel_m_s2":accel_m_s2,"gyro_rad_s":gyro_rad_s})
                }
                Some(SensorValue::EncoderCount { pulses, rim_speed_m_s }) => {
                    json!({"pulses":pulses.to_string(),"rim_speed_m_s":rim_speed_m_s})
                }
                Some(SensorValue::Bumper(pressed)) => json!({"pressed":pressed}),
                Some(SensorValue::Cliff(active)) => json!({"no_floor":active}),
                Some(SensorValue::LidarFrame { rays, .. }) => json!({"frame":"lidar",
                    "rays_angle_rad_range_m":rays.iter().map(|r| json!([r.angle_rad, r.range_m.unwrap_or(0.0)])).collect::<Vec<_>>()}),
                _ => continue,
            };
            fields["delivered_ns"] = json!(s.delivered.time.0.to_string());
            sensors.insert(id.to_owned(), fields);
        }
        let mut actuators = serde_json::Map::new();
        for a in &obs.actuators {
            actuators.insert(a.channel.0.clone(), json!(a.duty));
        }
        let mut out = json!({"at_ns":obs.clock.committed.0.to_string(),"truth":truth,"sensors":sensors,"actuators":actuators});
        if !self.sense.is_empty() {
            out["board"] = json!(self.sense);
        }
        if !self.link.is_empty() {
            let mut link = json!({});
            for (name, value) in &self.link {
                if let Some((direction, counter)) = name.split_once('.') {
                    link[direction][counter] = json!(*value as u64);
                }
            }
            out["link"] = link;
        }
        out
    }

    fn inputs(&self) -> Value {
        let list: Vec<Value> = self
            .tickets
            .iter()
            .map(|(name, ticket)| {
                let mut v = match self.session.poll_injection(*ticket) {
                    Ok(InjectionStatus::Pending) => json!({"status":"pending"}),
                    Ok(InjectionStatus::Applied { at, effects }) => json!({"status":"applied","stage":"delivered",
                        "at_ns":at.time.0.to_string(),"release_ns":effects.first().map(|s| s.time.0.to_string())}),
                    Ok(InjectionStatus::Cancelled { at }) => json!({"status":"cancelled","at_ns":at.0.to_string()}),
                    Ok(InjectionStatus::Rejected(e)) => json!({"status":"rejected","code":code_of(&e)}),
                    Err(e) => json!({"status":"unknown","code":code_of(&e)}),
                };
                v["ticket"] = json!(name);
                v
            })
            .collect();
        Value::Array(list)
    }

    fn done(&mut self, extra: Value) {
        let info = self.info();
        let (state, t) = info.map_or(("failed", 0), |i| (state_name(i.state), i.clock.committed.0));
        let mut body = json!({"state":state,"t":t,"inputs":self.inputs(),"observation":self.observation()});
        if let (Some(body), Value::Object(extra)) = (body.as_object_mut(), extra) {
            body.extend(extra);
        }
        self.send(&json!({ "done": body }));
    }

    fn stop_failure(&self, report: &StopReport) -> Option<Value> {
        match &report.reason {
            StopReason::Failed(e) => Some(failure(e)),
            _ => None,
        }
    }

    fn run(&mut self, command: &Value, requests: &mpsc::Receiver<Value>) {
        let ms = command["ms"].as_u64();
        let conditions = command["until"].as_array().cloned().unwrap_or_default();
        let Ok(info) = self.info() else { return self.done(json!({"error":{"code":"firmware_error","message":"session lost"}})) };
        if info.state != SessionState::Paused {
            return self.done(json!({"error":{"code":"invalid_state","message":"a run needs a paused session"}}));
        }
        let start = info.clock.committed.0;
        let target = ms.map(|ms| start.saturating_add(ms.saturating_mul(MS)));
        let mut travel = Travel::from(self.pose);
        let mut still_ms = 0u64;
        if self.board {
            return self.run_board(start, target, &conditions, requests);
        }
        loop {
            let now = self.info().map_or(start, |i| i.clock.committed.0);
            if target.is_some_and(|t| now >= t) {
                return self.done(json!({"stop":"time"}));
            }
            if requests.try_recv().is_ok_and(|r| r["op"] == "pause") {
                return self.done(json!({"stop":"paused"}));
            }
            let remaining = target.map_or(CHUNK_MS, |t| (t - now).div_ceil(MS));
            let count = NonZeroU32::new(remaining.min(CHUNK_MS) as u32).unwrap_or(NonZeroU32::MIN);
            let report = match self.session.step(self.key, StepUnit::NativeTick, count) {
                Ok(report) => report,
                Err(e) => return self.done(json!({"error":failure(&e)})),
            };
            let failed = self.stop_failure(&report);
            let chunk = match self.chunk() {
                Ok(chunk) => chunk,
                Err(error) => return self.done(json!({"error":error})),
            };
            if let Some(error) = failed {
                return self.done(json!({"error":error}));
            }
            travel.to(now as f64 / MS as f64, self.pose[0], self.pose[1], None);
            let step_ms = u64::from(count.get());
            still_ms = if self.wheels.iter().all(|w| w.abs() < 0.002) { still_ms + step_ms } else { 0 };
            let hit = conditions.iter().position(|c| match c["type"].as_str().unwrap_or("") {
                "contact" => chunk.bumper_rose,
                "cliff" => chunk.cliff_rose,
                "console" => chunk.console.contains(c["text"].as_str().unwrap_or("\0")),
                "position" => {
                    let at = |k: &str| c[k].as_f64().unwrap_or(f64::NAN);
                    (self.pose[0] - at("x")).hypot(self.pose[1] - at("y")) <= at("radius_m")
                }
                "distance" => travel.distance_m >= c["meters"].as_f64().unwrap_or(f64::INFINITY),
                "stationary" => still_ms >= c["for_ms"].as_u64().unwrap_or(u64::MAX),
                _ => self.sense_holds(c),
            });
            if hit.is_some() {
                return self.done(json!({"stop":"condition","matched":hit}));
            }
        }
    }

    fn sense_holds(&self, c: &Value) -> bool {
        let on = |name: &str| self.sense.get(name).is_some_and(|v| *v != 0.0);
        match c["type"].as_str().unwrap_or("") {
            "charging" => on("charger.charging"),
            "docked" => on("dock.present"),
            "battery_soc" => self.sense.get("battery.soc").is_some_and(|soc| {
                c["at_least"].as_f64().is_none_or(|v| *soc >= v) && c["at_most"].as_f64().is_none_or(|v| *soc <= v)
            }),
            _ => false,
        }
    }

    /// A board runs to a deadline and pauses itself there. With conditions it
    /// runs in chunks, so that where it stops depends on virtual time only.
    fn run_board(&mut self, start: u64, target: Option<u64>, conditions: &[Value], requests: &mpsc::Receiver<Value>) {
        const BOARD_CHUNK_MS: u64 = 100;
        let end = self.end.map(|end| end.0);
        let target = match (target, end) {
            (Some(t), Some(e)) => Some(t.min(e)),
            (t, e) => t.or(e),
        };
        let mut now = start;
        loop {
            let mut deadline = target;
            if !conditions.is_empty() {
                let next = now.saturating_add(BOARD_CHUNK_MS * MS);
                deadline = Some(target.map_or(next, |t| t.min(next)));
            }
            let request = RunUntil { deadline: deadline.map(VirtualTime), ..RunUntil::default() };
            let ticket = match self.session.run_until(self.key, request) {
                Ok(ticket) => ticket,
                Err(e) => return self.done(json!({"error":failure(&e)})),
            };
            let mut console = String::new();
            let report = loop {
                let progress = self.session.poll_run(ticket);
                match self.chunk() {
                    Ok(chunk) => console.push_str(&chunk.console),
                    Err(error) => return self.done(json!({"error":error})),
                }
                match progress {
                    Ok(RunProgress::Complete(report)) => break report,
                    Ok(RunProgress::Running(_)) => {}
                    Err(e) => return self.done(json!({"error":failure(&e)})),
                }
                if requests.try_recv().is_ok_and(|r| r["op"] == "pause") {
                    let _ = self.session.pause(self.key, PauseCause::Requested);
                    let _ = self.chunk();
                    return self.done(json!({"stop":"paused"}));
                }
                std::thread::sleep(Duration::from_millis(5));
            };
            if let Some(error) = self.stop_failure(&report) {
                return self.done(json!({"error":error}));
            }
            let hit = conditions.iter().position(|c| match c["type"].as_str() {
                Some("console") => console.contains(c["text"].as_str().unwrap_or("\0")),
                _ => self.sense_holds(c),
            });
            if hit.is_some() {
                return self.done(json!({"stop":"condition","matched":hit}));
            }
            if !matches!(report.reason, StopReason::Deadline) {
                return self.done(json!({"stop":host_json::stop_reason(&report.reason)}));
            }
            now = deadline.unwrap_or(now);
            if target.is_some_and(|t| now >= t) {
                return self.done(json!({"stop":"time"}));
            }
        }
    }

    fn inspect(&mut self, command: &Value) {
        let slot = SlotId(self.slots[1].clone());
        let result = if command["what"] == "registers" {
            self.session.cpu_state(self.key, &slot).map(|state| {
                let registers: serde_json::Map<String, Value> =
                    state.registers.iter().map(|r| (r.name.clone(), json!(format!("{:#010x}", r.value)))).collect();
                json!({"registers":registers})
            })
        } else {
            let range = MemoryRange {
                address: Address { space: AddressSpace::Physical, value: command["address"].as_u64().unwrap_or(0) },
                bytes: NonZeroU32::new(command["bytes"].as_u64().unwrap_or(4) as u32).unwrap_or(NonZeroU32::MIN),
            };
            self.session.read_memory(self.key, &slot, range).map(|bytes| {
                json!({"address":range.address.value,"hex":bytes.iter().map(|b| format!("{b:02x}")).collect::<String>()})
            })
        };
        match result {
            Ok(answer) => self.done(json!({"inspected":answer})),
            Err(e) => self.done(json!({"error":failure(&e)})),
        }
    }

    fn input(&mut self, command: &Value) {
        let input = match command["bytes"].as_array() {
            Some(bytes) => Input::Bus {
                channel: ChannelId(command["port"].as_str().map_or_else(|| format!("{}.uart0.rx", self.slots[0]), str::to_owned)),
                bytes: bytes.iter().filter_map(Value::as_u64).map(|b| b as u8).collect(),
                spacing: None,
            },
            None => match command["forward_m_s"].as_f64() {
                Some(forward_m_s) => Input::Drive { forward_m_s, yaw_rad_s: command["yaw_rad_s"].as_f64().unwrap_or(0.0) },
                None => match command["command"].as_str() {
                    Some(id) => Input::Command { id: id.into() },
                    None => Input::Button {
                        id: command["button"].as_str().unwrap_or("").into(),
                        hold: VirtualDuration(command["hold_ns"].as_u64().unwrap_or(0)),
                    },
                },
            },
        };
        let input = match command["fault"].as_str() {
            Some(kind) => {
                let mut parameters = vec![("active".to_string(), FaultValue::Boolean(command["active"] != false))];
                for (name, value) in command["values"].as_object().into_iter().flatten() {
                    parameters.push((name.clone(), FaultValue::Number(value.as_f64().unwrap_or(f64::NAN))));
                }
                Input::Fault(FaultSpec {
                    kind: kind.into(),
                    target: FaultTarget::ModelPart(command["target"].as_str().unwrap_or("").into()),
                    parameters,
                    duration: command["for_ms"].as_u64().map(|ms| VirtualDuration(ms * MS)),
                })
            }
            None => input,
        };
        let when = command["at_ms"].as_u64().map_or(Landing::NextBoundary, |ms| Landing::At(VirtualTime(ms * MS)));
        match self.session.inject(self.key, Injection { when, input }) {
            Ok(ticket) => {
                self.tickets.push((command["ticket"].as_str().unwrap_or("").to_owned(), ticket));
                self.done(json!({}));
            }
            Err(e) => self.done(json!({"error":failure(&e)})),
        }
    }
}

/// The `link` argument of `session_create`; the schema has checked its types.
fn link_of(v: &Value) -> Option<LinkConfig> {
    v.as_object()?;
    let d = LinkConfig::default();
    let faults = v["faults"].as_array().into_iter().flatten().filter_map(|f| {
        let mut rule = LinkFaultRule::new(LinkFaultKind::parse(f["kind"].as_str()?)?);
        rule.direction = match f["direction"].as_str() {
            Some("ap_to_mcu") => Some(0),
            Some("mcu_to_ap") => Some(1),
            _ => None,
        };
        rule.probability = f["probability"].as_f64().unwrap_or(rule.probability);
        rule.from_ms = f["from_ms"].as_u64().unwrap_or(0);
        rule.to_ms = f["to_ms"].as_u64();
        rule.delay_ms = f["delay_ms"].as_f64().unwrap_or(rule.delay_ms);
        Some(rule)
    });
    Some(LinkConfig {
        baud: v["baud"].as_u64().map_or(d.baud, |b| b.min(u64::from(u32::MAX)) as u32),
        latency_us: v["latency_us"].as_u64().unwrap_or(0),
        jitter_us: v["jitter_us"].as_u64().unwrap_or(0),
        seed: v["seed"].as_u64().unwrap_or(0),
        faults: faults.collect(),
    })
}

fn record_of(v: &Value, slots: &[String; 2]) -> Option<RecordInputs> {
    Some(RecordInputs {
        path: path(&v["path"])?,
        from_ms: v["from_ms"].as_u64().unwrap_or(0),
        to_ms: v["to_ms"].as_u64(),
        max_bytes: v["max_mb"].as_u64().unwrap_or(256) << 20,
        slot: v["slot"].as_str().and_then(|given| slots.iter().position(|slot| slot == given)).map(|i| i as u8),
    })
}

fn path(v: &Value) -> Option<PathBuf> {
    v.as_str().map(PathBuf::from)
}

fn open(init: &Value, console: Console, mut out: Box<dyn Write>) -> Result<Worker, ()> {
    let mut report = |error: Value| {
        let _ = writeln!(out, "{}", json!({"done":{"state":"failed","t":0,"error":error}}));
        let _ = out.flush();
    };
    let mut spec = RunSpec {
        robot: init["robot"].as_str().map(String::from),
        scene: path(&init["scene"]),
        seed: init["seed"].as_u64().unwrap_or(0),
        serial: init["serial"].as_bool().unwrap_or(false),
        duration: init["duration_ns"].as_u64().map(VirtualDuration),
        start: init["start"].as_array().map(|a| {
            let n = |i: usize| a.get(i).and_then(Value::as_f64).unwrap_or(0.0);
            [n(0), n(1), n(2)]
        }),
        ..Default::default()
    };
    // The robot's processor slots, the navigating one first.
    let slots = match robot_facts(spec.robot.as_deref().unwrap_or_default()) {
        Ok(facts) => <[String; 2]>::try_from(facts.slots.clone())
            .unwrap_or_else(|_| [facts.slots.first().cloned().unwrap_or_default(), String::new()]),
        Err(message) => {
            report(json!({"code":"invalid_argument","message":message}));
            return Err(());
        }
    };
    for (index, slot) in slots.iter().map(String::as_str).chain(["all"]).enumerate() {
        let item = &init["slots"][slot];
        let file = path(&item["path"]);
        match (item["kind"].as_str(), index) {
            (Some(kind @ ("firmware_library" | "register_library")), _) => {
                let registers = kind == "register_library";
                spec.processors.extend(file.map(|file| (slot.to_string(), super::super::options::Filled { registers, file })));
            }
            (Some("mcu_image"), _) => spec.firmware = file.map(|f| (f, super::super::options::Origin::Custom)),
            (Some("linux_boot"), _) if item["tree"].is_string() => {
                spec.linux_image = file;
                spec.device_tree = path(&item["tree"]);
                spec.initrd = path(&item["initrd"]);
            }
            (Some("linux_boot"), _) if item["kernel"].is_null() => {
                spec.flash = file.map(|f| (f, super::super::options::Origin::Custom));
            }
            (Some("linux_boot"), _) => {
                spec.root = file.map(|f| (f, super::super::options::Origin::Custom));
                spec.linux_image = path(&item["kernel"]);
            }
            _ => {}
        }
    }
    // A session with an emulated chip or a register library runs to deadlines.
    let board = spec.processors.values().any(|p| p.registers)
        || spec.firmware.is_some()
        || spec.root.is_some()
        || spec.flash.is_some()
        || spec.device_tree.is_some();
    spec.link = link_of(&init["link"]);
    let mut config = match session_config(&spec) {
        Ok(config) => config,
        Err(e) => {
            report(json!({"code":"invalid_argument","message":e.message}));
            return Err(());
        }
    };
    config.battery_soc = init["battery_soc"].as_f64();
    config.libraries.record = record_of(&init["record"], &slots);
    config.libraries.storage = path(&init["storage"]);
    request_board_features(&mut config, true, START_PRESS_AT);
    let host = EngineHost::new(HostSettings {
        unicorn_library: path(&init["host"]["unicorn"]),
        shim_dir: path(&init["host"]["shim"]),
        unicorn_worker: path(&init["host"]["worker"]),
    });
    let end = config.end;
    let created = host
        .create(SessionRole::Independent, config)
        .and_then(|session| session.info().map(|info| (session, info)));
    match created {
        Ok((session, info)) => Ok(Worker {
            out,
            console,
            host,
            session,
            key: info.key,
            board,
            slots,
            end,
            cursor: None,
            tickets: Vec::new(),
            pose: [0.0; 3],
            wheels: [0.0; 2],
            last_ray_at: 0,
            truths: Vec::new(),
            sense: Default::default(),
            link: Default::default(),
            slip: Slip::default(),
            counted: (0, 0),
        }),
        Err(e) => {
            report(failure(&e));
            Err(())
        }
    }
}

/// End the worker's process, also where a stuck library would keep the exit
/// handlers waiting.
pub fn end(code: i32) -> ! {
    sweepersim_engine::host::leave_if_library_stuck(code);
    std::process::exit(code)
}

/// Serve the MCP server until it closes standard input.
pub fn serve() -> std::process::ExitCode {
    let out = protocol_output();
    let (tx, requests) = mpsc::channel::<Value>();
    std::thread::spawn(move || {
        for line in std::io::stdin().lock().lines() {
            let Ok(Ok(value)) = line.map(|l| serde_json::from_str(&l)) else { break };
            if tx.send(value).is_err() {
                break;
            }
        }
        // The server is gone: do not outlive it, even inside a firmware call.
        end(0);
    });
    let Ok(init) = requests.recv() else { return std::process::ExitCode::SUCCESS };
    let console = Console { file: init["console"].as_str().and_then(|p| File::open(p).ok()), offset: 0 };
    let Ok(mut worker) = open(&init, console, out) else { return std::process::ExitCode::SUCCESS };
    worker.done(json!({}));
    while let Ok(command) = requests.recv() {
        match command["op"].as_str() {
            Some("start") => match worker.session.start(worker.key) {
                Ok(_) => {
                    if let Err(error) = worker.chunk() {
                        worker.done(json!({"error":error}));
                    } else {
                        worker.done(json!({}));
                    }
                }
                Err(e) => {
                    let _ = worker.chunk();
                    worker.done(json!({"error":failure(&e)}));
                }
            },
            Some("run") => worker.run(&command, &requests),
            Some("input") => worker.input(&command),
            Some("inspect") => worker.inspect(&command),
            Some("close") => {
                let _ = worker.session.stop(worker.key);
                let _ = worker.chunk();
                worker.done(json!({}));
                if let Ok(info) = worker.info() {
                    let _ = worker.host.destroy(info.key);
                }
                // Destroying the session has unloaded the libraries.
                let tail = worker.console.read_new().unwrap_or_default();
                worker.send(&json!({"closed":{"l":tail}}));
                break;
            }
            // A pause that arrives after its run has landed is not an error.
            _ => {}
        }
    }
    std::process::ExitCode::SUCCESS
}
