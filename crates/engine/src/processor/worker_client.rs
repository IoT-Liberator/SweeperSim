// SPDX-License-Identifier: Apache-2.0
//! A chip that runs in a worker process of its own, reached over shared memory:
//! the protocol every worker answers, with nothing about a chip in it.
//!
//! A [`Client`] is a plain value with no global state. It owns its worker
//! process, its shared-memory segment and its pipes; dropping it ends the
//! worker. Nothing here links or loads an emulator.

use sweepersim_worker_link::endpoint::{SpawnOptions, WakeKind};
use sweepersim_worker_link::proto::{
    caps, op, status, BoardStatus, BoardText, Envelope, PointValue, QuantumReply, QuantumRequest, Value,
    WATCHED_POINTS,
};
use sweepersim_worker_link::{Event, Host, Profile, PushError, RamWords};
use crate::{messages::Message, waits};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// Where a worker's program `name` is: `explicit`, then the environment
/// variable `variable`, then next to the running executable (beside
/// `sweepersim` in `target/release`; `Contents/MacOS` in the app bundle).
pub(crate) fn locate(name: &str, explicit: Option<&Path>, variable: &str) -> Result<PathBuf, String> {
    let file = format!("{name}{}", std::env::consts::EXE_SUFFIX);
    let path = if let Some(path) = explicit {
        path.to_owned()
    } else if let Some(path) = std::env::var_os(variable) {
        PathBuf::from(path)
    } else {
        // A process that cannot say where it is looks where it was started.
        std::env::current_exe().ok().and_then(|exe| Some(exe.parent()?.join(&file))).unwrap_or_else(|| (&file).into())
    };
    let shown = path.display().to_string();
    match std::fs::metadata(&path) {
        Ok(meta) if meta.is_file() => Ok(path),
        Ok(_) => Err(Message::WorkerNotAFile { file: &file, path: &shown }.text()),
        Err(e) => Err(Message::WorkerMissing { file: &file, path: &shown, why: &e.to_string() }.text()),
    }
}

/// Host time spent on a worker. Diagnostic only.
#[derive(Default, Clone, Copy)]
pub(crate) struct IpcStats {
    pub quanta: u64,
    /// Host time from posting a quantum to holding its reply.
    pub wait: Duration,
    /// Of that, the time the worker itself spent on the quanta.
    pub worker: Duration,
    /// Extra round trips for a full ring (`DELIVER`, `DRAIN`).
    pub saturated: u64,
}

/// What a worker is started with.
pub(crate) struct Start {
    pub program: PathBuf,
    pub profile: Profile,
    pub args: Vec<std::ffi::OsString>,
    /// Waiting for a worker that is slow to come up.
    pub ready_timeout: Duration,
}

pub(crate) struct Client {
    host: Host,
    program: String,
    /// The worker as the run waits for it.
    call: Arc<waits::Call>,
    /// What the guest starts from, kept for its reset: `(RAM offset, bytes)`
    /// and the board's text.
    loads: Vec<(usize, Vec<u8>)>,
    board: BoardText,
    /// The board as of the last reply.
    pub status: BoardStatus,
    /// The points each quantum watches, and what stood on them after the last.
    watch: Vec<u32>,
    values: Vec<Value>,
    /// Receive bytes chosen for the next quantum, in order.
    pending: Vec<Event>,
    /// Bytes the guest transmitted during the last quantum, in order, and what
    /// else happened.
    pub sent: Vec<Event>,
    pub stats: IpcStats,
    posted: Option<Instant>,
    /// Why a quantum could not be posted: the reason its end reports.
    failed: Option<String>,
}

fn knob(name: &str) -> Option<String> {
    std::env::var(name).ok().filter(|v| !v.is_empty())
}

impl Client {
    /// Start the worker, load `loads` into the guest's RAM, build the board
    /// `board` describes and look at the points of `watch`.
    pub fn boot(start: Start, loads: Vec<(usize, Vec<u8>)>, board: &str, watch: Vec<u32>) -> Result<Self, String> {
        let mut text = BoardText::default();
        if !text.set(board) {
            return Err("the board's description does not fit the worker's command".into());
        }
        if watch.len() > WATCHED_POINTS {
            return Err(format!("a quantum watches at most {WATCHED_POINTS} points"));
        }
        let program = start.program.display().to_string();
        let mut opts = SpawnOptions::new(start.program, start.profile);
        opts.args = start.args;
        opts.ready_timeout = start.ready_timeout;
        opts.required_caps = caps::BOARD;
        // Tuning knobs for measurements; the defaults (20 µs spins, then
        // sleep) are the product's. Spinning longer trades a core for a few
        // per cent of speed.
        if let Some(wake) = knob("SWEEPERSIM_WORKER_WAKE") {
            opts.wake = WakeKind::parse(&wake).ok_or("SWEEPERSIM_WORKER_WAKE must be pipe or address")?;
        }
        if let Some(spin) = knob("SWEEPERSIM_WORKER_SPIN_US") {
            opts.worker_spin = Duration::from_micros(spin.parse().map_err(|_| "SWEEPERSIM_WORKER_SPIN_US must be a number")?);
        }
        if let Some(spin) = knob("SWEEPERSIM_HOST_SPIN_US") {
            opts.spin = Duration::from_micros(spin.parse().map_err(|_| "SWEEPERSIM_HOST_SPIN_US must be a number")?);
        }
        let file = opts.program.file_name().unwrap_or(opts.program.as_os_str()).to_string_lossy().into_owned();
        let call = waits::call(Message::WaitWorker { file: &file }.text());
        opts.give_up = call.give_up();
        let waiting = call.enter();
        let host = Host::spawn(&opts).map_err(|e| format!("{program}: {e}"))?;
        drop(waiting);
        let mut client = Self {
            call,
            host,
            program,
            loads,
            board: text,
            status: BoardStatus::default(),
            values: Vec::with_capacity(watch.len()),
            watch,
            pending: Vec::with_capacity(64),
            sent: Vec::with_capacity(4096),
            stats: IpcStats::default(),
            posted: None,
            failed: None,
        };
        client.load_and_init()?;
        Ok(client)
    }

    /// Build the guest anew, as after a reset.
    pub fn restart(&mut self) -> Result<(), String> {
        self.pending.clear();
        self.load_and_init()
    }

    fn load_and_init(&mut self) -> Result<(), String> {
        for (offset, bytes) in &self.loads {
            let ram = self.host.ram_mut();
            let end = offset.checked_add(bytes.len()).filter(|&end| end <= ram.len());
            let end = end.ok_or_else(|| format!("RAM load out of bounds at {offset:#x}"))?;
            ram[*offset..end].copy_from_slice(bytes);
        }
        self.host.set_generation(self.host.generation() + 1);
        let waiting = self.call.enter();
        let reply = self.host.call(op::INIT, &self.board).map_err(|e| e.to_string())?;
        self.status = Self::check(reply, "INIT")?.get();
        drop(waiting);
        // What stands on the watched points before the first quantum.
        self.values.clear();
        for at in 0..self.watch.len() {
            let value = self.get_point(self.watch[at])?;
            self.values.push(value);
        }
        Ok(())
    }

    fn check<'a>(reply: &'a Envelope, what: &str) -> Result<&'a Envelope, String> {
        match reply.status {
            status::OK => Ok(reply),
            status::ENGINE_ERROR | status::BAD_REQUEST | status::STALE_GENERATION => Err(reply.text()),
            code => Err(format!("{what}: {}", status::name(code))),
        }
    }

    /// Put on a point what a quantum cannot carry, such as a whole scan.
    pub fn set_point(&mut self, point: u32, value: &Value) -> Result<(), String> {
        let _waiting = self.call.enter();
        let reply = self.host.call(op::SET_POINT, &PointValue::new(point, value)).map_err(|e| e.to_string())?;
        Self::check(reply, "SET_POINT").map(|_| ())
    }

    fn get_point(&mut self, point: u32) -> Result<Value, String> {
        let request = PointValue::new(point, &Value::Open);
        let _waiting = self.call.enter();
        let reply = self.host.call(op::GET_POINT, &request).map_err(|e| e.to_string())?;
        let value = Self::check(reply, "GET_POINT")?.get::<PointValue>().value();
        value.ok_or_else(|| "GET_POINT: a value of an unknown kind".into())
    }

    /// Watch these points from the next quantum on.
    pub fn watch(&mut self, points: &[u32]) -> Result<(), String> {
        if points.len() > WATCHED_POINTS {
            return Err(format!("a quantum watches at most {WATCHED_POINTS} points"));
        }
        if self.watch != points {
            self.watch.clear();
            self.watch.extend_from_slice(points);
            self.values.resize(points.len(), Value::Open);
        }
        Ok(())
    }

    /// What stands on a watched point.
    pub fn value(&self, point: u32) -> Value {
        let at = self.watch.iter().position(|&p| p == point);
        at.and_then(|at| self.values.get(at)).cloned().unwrap_or(Value::Open)
    }

    pub fn ram(&self) -> &[u8] {
        self.host.ram()
    }

    /// The guest's RAM for a reader on a thread of its own.
    pub fn ram_words(&self) -> RamWords {
        self.host.ram_words()
    }

    /// Append a byte to serial port `port`'s receiver before the next quantum.
    pub fn queue_rx(&mut self, port: u8, byte: u8) {
        self.pending.push(Event::uart_rx(port, byte));
    }

    /// Bytes chosen for `port` that the next quantum will deliver.
    pub fn pending(&self, port: u8) -> usize {
        self.pending.iter().filter(|event| event.port == port).count()
    }

    pub fn describe(&self) -> String {
        let name = Path::new(&self.program).file_name().map(|n| n.to_string_lossy().into_owned());
        format!(
            "{} pid={} wake={} caps={:#x}",
            name.unwrap_or_else(|| self.program.clone()),
            self.host.worker_pid(),
            self.host.channel_name(),
            self.host.worker_caps()
        )
    }

    /// Hand the chosen receive bytes over and start the quantum, which watches
    /// the client's points whatever `request` says.
    pub fn begin(&mut self, request: &QuantumRequest) -> Result<(), String> {
        let posted = self.post(request);
        self.failed = posted.clone().err();
        posted
    }

    fn post(&mut self, request: &QuantumRequest) -> Result<(), String> {
        let began = Instant::now();
        let mut start = 0;
        while start < self.pending.len() {
            while start < self.pending.len() {
                match self.host.rx().push(self.pending[start]) {
                    Ok(()) => start += 1,
                    Err(PushError::Full(_)) => break,
                    Err(error) => return Err(format!("host-to-worker ring: {error}")),
                }
            }
            if start < self.pending.len() {
                // The ring is full: let the worker take what it holds first.
                // No guest time passes, and the lines are raised by the
                // quantum exactly as if every byte had come at once.
                self.stats.saturated += 1;
                let _waiting = self.call.enter();
                let reply = self.host.call_empty(op::DELIVER).map_err(|e| e.to_string())?;
                Self::check(reply, "DELIVER")?;
            }
        }
        self.pending.clear();
        let mut request = *request;
        request.watch_count = self.watch.len() as u32;
        request.watch[..self.watch.len()].copy_from_slice(&self.watch);
        self.host.send(op::RUN_QUANTUM, &request).map_err(|e| e.to_string())?;
        self.posted = Some(began);
        Ok(())
    }

    /// The worker's decision (slice or sleep) for a quantum begun with
    /// `NOTIFY_DECISION`; `None` if it replied without one.
    pub fn decision(&mut self) -> Result<Option<u32>, String> {
        let _waiting = self.call.enter();
        self.host.wait_decision().map_err(|e| e.to_string())
    }

    /// Wait for the quantum's reply and collect what the guest transmitted.
    pub fn finish(&mut self) -> Result<QuantumReply, String> {
        if let Some(why) = self.failed.take() {
            return Err(why);
        }
        let _waiting = self.call.enter();
        let reply = self.host.wait_reply().map_err(|e| e.to_string())?;
        let reply: QuantumReply = Self::check(reply, "RUN_QUANTUM")?.get();
        if let Some(began) = self.posted.take() {
            self.stats.quanta += 1;
            self.stats.wait += began.elapsed();
            self.stats.worker += Duration::from_nanos(reply.worker_ns);
        }
        self.status = reply.status;
        for (value, reading) in self.values.iter_mut().zip(reply.readings()) {
            *value = reading.value().ok_or("a value of an unknown kind")?;
        }
        self.sent.clear();
        // What did not fit in the ring during the quantum waits in the
        // worker; each DRAIN must hand over what it says it did.
        let sent = &mut self.sent;
        let drains = self.host.collect_tx(reply.status.tx_overflow, |event| sent.push(event)).map_err(|e| e.to_string())?;
        self.stats.saturated += drains;
        self.status.tx_overflow = 0;
        Ok(reply)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_missing_worker_is_named_with_what_to_do() {
        let why = locate("sweepersim-some-worker", Some(Path::new("/nowhere/x")), "UNSET").unwrap_err();
        assert!(why.starts_with("sweepersim-some-worker") && why.contains("/nowhere/x"), "{why}");
        assert!(why.contains("Install SweeperSim again"), "{why}");
    }
}
