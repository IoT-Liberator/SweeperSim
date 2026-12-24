// SPDX-License-Identifier: Apache-2.0
//! The emulated R16: the `sweepersim-unicorn-worker` process that runs the
//! CPU and the SoC's internal peripherals, reached over shared memory.
//!
//! A [`Soc`] is a plain value with no global state. It owns its worker
//! process, its shared-memory segment and its pipes; dropping it ends the
//! worker. Nothing here links or loads Unicorn.

use super::Core;
use sweepersim_worker_link::endpoint::{SpawnOptions, WakeKind};
use sweepersim_worker_link::proto::{
    caps, op, status, BoardStatus, Envelope, InitRequest, Payload, PointValue, QuantumReply, QuantumRequest, Text,
};
use sweepersim_worker_link::{Event, Host, Profile, PushError};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

const NAME: &str = if cfg!(windows) { "sweepersim-unicorn-worker.exe" } else { "sweepersim-unicorn-worker" };

/// Where the worker binary is: `explicit` (`--unicorn-worker`), then
/// `SWEEPERSIM_UNICORN_WORKER`, then next to the running executable (beside `sweepersim-bench`
/// in `target/release`; `Contents/MacOS/sweepersim-unicorn-worker` in the app bundle).
/// Called only when an emulated Linux board is actually opened.
pub(crate) fn locate(explicit: Option<&Path>) -> Result<PathBuf, String> {
    let (path, source) = if let Some(path) = explicit {
        (path.to_owned(), "--unicorn-worker")
    } else if let Some(path) = std::env::var_os("SWEEPERSIM_UNICORN_WORKER") {
        (PathBuf::from(path), "SWEEPERSIM_UNICORN_WORKER")
    } else {
        let exe = std::env::current_exe().map_err(|e| format!("cannot locate {NAME}: {e}"))?;
        let dir = exe.parent().ok_or_else(|| format!("cannot locate {NAME} next to {}", exe.display()))?;
        (dir.join(NAME), "next to the executable")
    };
    match std::fs::metadata(&path) {
        Ok(meta) if meta.is_file() => Ok(path),
        Ok(_) => Err(format!("{NAME} at {} ({source}) is not a file", path.display())),
        Err(e) => Err(format!(
            "{NAME} not found at {} ({source}): {e}; build the worker or pass --unicorn-worker PATH",
            path.display()
        )),
    }
}

pub(crate) struct WorkerConfig {
    pub program: PathBuf,
    pub unicorn_lib: PathBuf,
    pub shim_dir: PathBuf,
    pub sid_file: Option<PathBuf>,
    /// The flash image the eMMC reads and writes.
    pub flash: Option<PathBuf>,
}

/// Host time spent on the worker, for the `CORE` line. Diagnostic only.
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

pub(super) struct Soc {
    host: Host,
    /// What the chip boots from, kept for its reset.
    loads: Vec<(usize, Vec<u8>)>,
    init: InitRequest,
    /// SoC state as of the last reply.
    pub status: BoardStatus,
    /// Receive bytes chosen for the next quantum, in order.
    pending: Vec<Event>,
    pending_per_port: [usize; 3],
    /// Bytes the guest transmitted during the last quantum, in order.
    pub sent: Vec<Event>,
    pub stats: IpcStats,
    posted: Option<Instant>,
}

fn knob(name: &str) -> Option<String> {
    std::env::var(name).ok().filter(|v| !v.is_empty())
}

impl Soc {
    /// Start the worker for the R16 profile, load `loads` as `(RAM offset,
    /// bytes)` and build the engine over them.
    pub fn boot(config: &WorkerConfig, loads: Vec<(usize, Vec<u8>)>, init: InitRequest) -> Result<Self, String> {
        let mut opts = SpawnOptions::new(config.program.clone(), Profile::allwinner_r16());
        opts.args = vec![
            "--unicorn-library".into(),
            config.unicorn_lib.clone().into(),
            "--shim-dir".into(),
            config.shim_dir.clone().into(),
        ];
        if let Some(path) = &config.sid_file {
            opts.args.extend(["--sid-file".into(), path.clone().into()]);
        }
        // The worker is built with the host; one that cannot take the slice
        // budget would silently run every speed at 1x.
        opts.required_caps = caps::ALLWINNER_R16_REQUIRED;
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
        let host = Host::spawn(&opts).map_err(|e| format!("{}: {e}", config.program.display()))?;
        let mut soc = Self {
            host,
            loads,
            init,
            status: BoardStatus::default(),
            pending: Vec::with_capacity(64),
            pending_per_port: [0; 3],
            sent: Vec::with_capacity(4096),
            stats: IpcStats::default(),
            posted: None,
        };
        soc.load_and_init()?;
        Ok(soc)
    }

    fn load_and_init(&mut self) -> Result<(), String> {
        let ram = self.host.ram_mut();
        for (offset, bytes) in &self.loads {
            let end = offset.checked_add(bytes.len()).filter(|&end| end <= ram.len());
            let end = end.ok_or_else(|| format!("RAM load out of bounds at {offset:#x}"))?;
            ram[*offset..end].copy_from_slice(bytes);
        }
        self.host.set_generation(self.host.generation() + 1);
        let reply = self.host.call(op::INIT, &self.init).map_err(|e| e.to_string())?;
        self.status = Self::check(reply, "INIT")?.get();
        Ok(())
    }

    fn check<'a>(reply: &'a Envelope, what: &str) -> Result<&'a Envelope, String> {
        match reply.status {
            status::OK => Ok(reply),
            status::ENGINE_ERROR | status::BAD_REQUEST | status::STALE_GENERATION => Err(reply.text()),
            code => Err(format!("{what}: {}", status::name(code))),
        }
    }
}

impl Core for Soc {
    fn point(&mut self, name: &str) -> Result<u32, String> {
        let mut text = Text::zeroed();
        text.set(name);
        let reply = self.host.call(op::POINT, &text).map_err(|e| e.to_string())?;
        Ok(Self::check(reply, "POINT")?.get::<PointValue>().point)
    }

    fn status(&self) -> &BoardStatus {
        &self.status
    }

    fn ram(&self) -> &[u8] {
        self.host.ram()
    }

    fn sent(&self) -> &[Event] {
        &self.sent
    }

    /// Bytes in a receive FIFO, counting those chosen for the next quantum.
    fn waiting(&self, port: usize) -> usize {
        self.status.fifo_len[port] as usize + self.pending_per_port[port]
    }

    /// Append a byte to UART `port`'s receive FIFO before the next quantum.
    fn queue_rx(&mut self, port: usize, byte: u8) {
        self.pending.push(Event::uart_rx(port as u8, byte));
        self.pending_per_port[port] += 1;
    }

    fn restart(&mut self) -> Result<(), String> {
        self.pending.clear();
        self.pending_per_port = [0; 3];
        self.load_and_init()
    }

    fn cost(&self) -> IpcStats {
        self.stats
    }

    fn describe(&self) -> String {
        format!(
            "{} pid={} wake={} caps={:#x}",
            NAME,
            self.host.worker_pid(),
            self.host.channel_name(),
            self.host.worker_caps()
        )
    }

    /// Hand the chosen receive bytes over and start the quantum.
    fn begin(&mut self, request: &QuantumRequest) -> Result<(), String> {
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
                let reply = self.host.call_empty(op::DELIVER).map_err(|e| e.to_string())?;
                Self::check(reply, "DELIVER")?;
            }
        }
        self.pending.clear();
        self.pending_per_port = [0; 3];
        self.host.send(op::RUN_QUANTUM, request).map_err(|e| e.to_string())?;
        self.posted = Some(began);
        Ok(())
    }

    /// The worker's decision (slice or idle step) for a quantum begun with
    /// `NOTIFY_DECISION`; `None` if it replied without one.
    fn decision(&mut self) -> Result<Option<u32>, String> {
        self.host.wait_decision().map_err(|e| e.to_string())
    }

    /// Wait for the quantum's reply and collect what the guest transmitted.
    fn finish(&mut self) -> Result<QuantumReply, String> {
        let reply = self.host.wait_reply().map_err(|e| e.to_string())?;
        let reply: QuantumReply = Self::check(reply, "RUN_QUANTUM")?.get();
        if let Some(began) = self.posted.take() {
            self.stats.quanta += 1;
            self.stats.wait += began.elapsed();
            self.stats.worker += Duration::from_nanos(reply.worker_ns);
        }
        self.status = reply.status;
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
