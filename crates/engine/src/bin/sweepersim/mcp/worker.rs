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

use super::super::{
    options::{RunSpec, START_PRESS_AT},
    run::session_config,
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
use sweepersim_engine::{
    derived::Slip,
    derived::Travel,
    host::{
        json as host_json, read_firmware, request_board_features, robot_facts, EngineHost,
        HostSettings, LinkConfig, LinkFaultKind, LinkFaultRule, RecordInputs,
    },
    session::*,
};

mod run_loop;
mod session_setup;
mod wording;
use session_setup::open;
use wording::{code_of, failure, keep, state_name};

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
    #[cfg(windows)]
    {
        use std::os::windows::io::{FromRawHandle, RawHandle};
        // The C runtime's descriptors: a firmware's `printf` writes to 1, and
        // moving 1 moves the handle that Rust's `println!` looks up too.
        extern "C" {
            fn _dup(fd: i32) -> i32;
            fn _dup2(from: i32, to: i32) -> i32;
            fn _get_osfhandle(fd: i32) -> isize;
        }
        // SAFETY: descriptors 1 and 2 are open; the duplicate and its handle
        // are owned here.
        unsafe {
            let copy = _dup(1);
            if copy >= 0 && _dup2(2, 1) == 0 {
                return Box::new(File::from_raw_handle(_get_osfhandle(copy) as RawHandle));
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
        let Some(file) = &mut self.file else {
            return Ok(String::new());
        };
        let end = file.seek(SeekFrom::End(0)).unwrap_or(self.offset);
        if end > CONSOLE_LIMIT {
            return Err(());
        }
        if end <= self.offset {
            return Ok(String::new());
        }
        let mut bytes = vec![0; (end - self.offset) as usize];
        if file.seek(SeekFrom::Start(self.offset)).is_err() || file.read_exact(&mut bytes).is_err()
        {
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
    "bin.removed",
    "cap.pressed",
    "wheel.left.hanging",
    "wheel.right.hanging",
    "dock.present",
    "charger.gate",
    "charger.charging",
    "battery.cut",
];

impl Worker {
    fn send(&mut self, value: &Value) {
        // A closed pipe means the server is gone; there is nobody to tell.
        if writeln!(self.out, "{value}")
            .and_then(|()| self.out.flush())
            .is_err()
        {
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
            let Ok(page) = self.session.events(self.key, query) else {
                break;
            };
            for entry in &page.items {
                if let Event::Truth(t) = &entry.event {
                    if self.board {
                        let p = t.pose;
                        self.truths.push(json!([
                            entry.stamp.time.0 as f64 / MS as f64,
                            p.position_m[0],
                            p.position_m[1],
                            p.rpy_rad[2]
                        ]));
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
                let (mut duty, mut pulses, mut bumper, mut cliff) =
                    ([0.0; 2], [0u64; 2], 0u32, 0u32);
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
                    match &s.value {
                        SensorValue::EncoderCount {
                            pulses: p,
                            rim_speed_m_s,
                        } => {
                            let i = usize::from(id == "wheel.right.pulses");
                            pulses[i] = *p;
                            self.wheels[i] = *rim_speed_m_s;
                        }
                        SensorValue::Imu {
                            accel_m_s2,
                            gyro_rad_s,
                            ..
                        } => {
                            accel = *accel_m_s2;
                            gyro = *gyro_rad_s;
                        }
                        SensorValue::Bumper(true) => {
                            bumper |= if id == "bumper.left" { 1 } else { 2 }
                        }
                        // One bit for each floor sensor, in the order they come.
                        SensorValue::Cliff(on) => {
                            cliff |= u32::from(*on) << floors.min(31);
                            floors += 1;
                        }
                        SensorValue::LidarFrame { rays: frame, .. } => {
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
                    info.clock.committed.0 as f64 / MS as f64,
                    self.pose[0],
                    self.pose[1],
                    self.pose[2],
                    duty[0],
                    duty[1],
                    self.wheels[0],
                    self.wheels[1],
                    pulses[0],
                    pulses[1],
                    bumper,
                    cliff,
                    gyro[2],
                    accel[0],
                    accel[1]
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
            let mut fields = match &s.value {
                SensorValue::Imu {
                    accel_m_s2,
                    gyro_rad_s,
                    ..
                } => {
                    json!({"frame":"imu","accel_m_s2":accel_m_s2,"gyro_rad_s":gyro_rad_s})
                }
                SensorValue::EncoderCount {
                    pulses,
                    rim_speed_m_s,
                } => {
                    json!({"pulses":pulses.to_string(),"rim_speed_m_s":rim_speed_m_s})
                }
                SensorValue::Bumper(pressed) => json!({"pressed":pressed}),
                SensorValue::Cliff(active) => json!({"no_floor":active}),
                SensorValue::LidarFrame { rays, .. } => json!({"frame":"lidar",
                    "rays_angle_rad_range_m":rays.iter().map(|r| json!([r.angle_rad, r.range_m.unwrap_or(0.0)])).collect::<Vec<_>>()}),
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
        let (state, t) = info.map_or(("failed", 0), |i| {
            (state_name(i.state), i.clock.committed.0)
        });
        let mut body =
            json!({"state":state,"t":t,"inputs":self.inputs(),"observation":self.observation()});
        if let (Some(body), Value::Object(extra)) = (body.as_object_mut(), extra) {
            body.extend(extra);
        }
        self.send(&json!({ "done": body }));
    }

    fn inspect(&mut self, command: &Value) {
        let slot = SlotId(self.slots[1].clone());
        let result = if command["what"] == "registers" {
            self.session.cpu_state(self.key, &slot).map(|state| {
                let registers: serde_json::Map<String, Value> = state
                    .registers
                    .iter()
                    .map(|r| (r.name.clone(), json!(format!("{:#010x}", r.value))))
                    .collect();
                json!({"registers":registers})
            })
        } else {
            let range = MemoryRange {
                address: Address {
                    space: AddressSpace::Physical,
                    value: command["address"].as_u64().unwrap_or(0),
                },
                bytes: NonZeroU32::new(command["bytes"].as_u64().unwrap_or(4) as u32)
                    .unwrap_or(NonZeroU32::MIN),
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
                channel: ChannelId(
                    command["port"]
                        .as_str()
                        .map_or_else(|| format!("{}.uart0.rx", self.slots[0]), str::to_owned),
                ),
                bytes: bytes
                    .iter()
                    .filter_map(Value::as_u64)
                    .map(|b| b as u8)
                    .collect(),
                spacing: None,
            },
            None => match command["forward_m_s"].as_f64() {
                Some(forward_m_s) => Input::Drive {
                    forward_m_s,
                    yaw_rad_s: command["yaw_rad_s"].as_f64().unwrap_or(0.0),
                },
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
                let mut parameters = vec![(
                    "active".to_string(),
                    FaultValue::Boolean(command["active"] != false),
                )];
                for (name, value) in command["values"].as_object().into_iter().flatten() {
                    parameters.push((
                        name.clone(),
                        FaultValue::Number(value.as_f64().unwrap_or(f64::NAN)),
                    ));
                }
                Input::Fault(FaultSpec {
                    kind: kind.into(),
                    target: FaultTarget::ModelPart(command["target"].as_str().unwrap_or("").into()),
                    parameters,
                    duration: command["for_ms"]
                        .as_u64()
                        .map(|ms| VirtualDuration(ms * MS)),
                })
            }
            None => input,
        };
        let when = command["at_ms"]
            .as_u64()
            .map_or(Landing::NextBoundary, |ms| {
                Landing::At(VirtualTime(ms * MS))
            });
        match self.session.inject(self.key, Injection { when, input }) {
            Ok(ticket) => {
                self.tickets
                    .push((command["ticket"].as_str().unwrap_or("").to_owned(), ticket));
                self.done(json!({}));
            }
            Err(e) => self.done(json!({"error":failure(&e)})),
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
            let Ok(Ok(value)) = line.map(|l| serde_json::from_str(&l)) else {
                break;
            };
            if tx.send(value).is_err() {
                break;
            }
        }
        // The server is gone: do not outlive it, even inside a firmware call.
        end(0);
    });
    let Ok(init) = requests.recv() else {
        return std::process::ExitCode::SUCCESS;
    };
    if let Some(seconds) = init["answer_within_s"].as_u64() {
        sweepersim_engine::set_wait_limit(std::time::Duration::from_secs(seconds));
    }
    let console = Console {
        file: init["console"].as_str().and_then(|p| File::open(p).ok()),
        offset: 0,
    };
    let Ok(mut worker) = open(&init, console, out) else {
        return std::process::ExitCode::SUCCESS;
    };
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
