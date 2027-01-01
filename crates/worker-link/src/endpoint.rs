// SPDX-License-Identifier: MIT OR Apache-2.0
//! The two ends of a segment: [`Host`] starts a worker process and sends it
//! commands; [`Worker`] attaches to the segment named on its command line and
//! answers them. One command is outstanding at a time.
//!
//! Neither type holds global state: each owns its mapping, its ring ends,
//! its wake-up channel and (for the host) its child process, so any number
//! can coexist in one process.

use crate::layout::{
    state, HeaderInit, Layout, LayoutError, Profile, Region, ABI_MAJOR, ABI_MINOR,
};
use crate::proto::{caps, op, status, Envelope, Payload};
use crate::ring::{Consumer, Drainer, Event, Producer, Pusher};
use crate::shm::{self, Mapping};
use crate::speed::full_speed;
use crate::wake::{Channel, Wait};
use std::ffi::{CString, OsString};
use std::fmt;
use std::io::Write;
use std::path::PathBuf;
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::*};
use std::sync::Arc;
use std::time::{Duration, Instant};
use sweepersim_error::Error;

/// How long a waiting host sleeps between checks that its worker lives.
const LIVENESS: Duration = Duration::from_millis(20);

/// How long an idle worker sleeps between looks at its command bell.
const IDLE: Duration = Duration::from_secs(1);

/// How long a worker that stays awake spins for its next command before it
/// sleeps. In a run the host posts it as soon as its microcontroller and
/// physics have caught up, within a few milliseconds even on a slow machine;
/// a longer wait is a pause, a stop, a debugger or a run held back to real
/// time, and costs one bound of a core before the worker sleeps.
pub const AWAKE: Duration = Duration::from_millis(5);
/// Threads of a run that are busy at once: the application processor, the
/// microcontroller, the physics and the user interface.
const BUSY_THREADS: usize = 4;

/// What a worker that may stay awake spins on a machine with `cores`: with
/// fewer than the busy threads, spinning would take a core from one of them.
/// Nothing on macOS, which wakes a thread within microseconds: staying awake
/// made an S50's cleaning no faster on an M2 Max and cost 9 % more processor
/// time. On a Linux laptop of 2014 it was 14 % faster. Windows is not measured.
fn awake_bound(cores: usize) -> Duration {
    if cores >= BUSY_THREADS && !cfg!(target_os = "macos") {
        AWAKE
    } else {
        Duration::ZERO
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum IpcError {
    Io(String),
    Layout(LayoutError),
    /// The worker refused the segment, with its reason.
    Refused(String),
    /// The worker process ended while the host needed it.
    WorkerExited(String),
    /// The host went away while the worker waited.
    HostGone,
    /// The peer broke the protocol.
    Protocol(String),
    Timeout(&'static str),
}

impl fmt::Display for IpcError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "{e}"),
            Self::Layout(e) => write!(f, "shared memory: {e}"),
            Self::Refused(e) => write!(f, "the emulator worker refused the shared memory: {e}"),
            Self::WorkerExited(e) => write!(f, "the emulator worker exited unexpectedly ({e})"),
            Self::HostGone => write!(f, "the host process is gone"),
            Self::Protocol(e) => write!(f, "worker protocol: {e}"),
            Self::Timeout(what) => write!(f, "the emulator worker did not {what} in time"),
        }
    }
}

impl std::error::Error for IpcError {}

impl From<IpcError> for sweepersim_error::Error {
    fn from(e: IpcError) -> Self {
        use sweepersim_error::Kind;
        let kind = match e {
            IpcError::WorkerExited(_) | IpcError::HostGone | IpcError::Timeout(_) => Kind::Gone,
            _ => Kind::Fault,
        };
        Self::new(kind, e.to_string()).caused_by(e)
    }
}

impl From<LayoutError> for IpcError {
    fn from(e: LayoutError) -> Self {
        Self::Layout(e)
    }
}

/// Which [`Channel`] the two processes use; chosen by the host and passed to
/// the worker on its command line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WakeKind {
    /// The bell words themselves: `os_sync_wait_on_address`, or a shared
    /// `futex` on Linux.
    Address,
    /// The worker's stdin (host to worker) and stdout (worker to host).
    Pipe,
}

impl WakeKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Address => "address",
            Self::Pipe => "pipe",
        }
    }

    pub fn parse(text: &str) -> Option<Self> {
        match text {
            "address" => Some(Self::Address),
            "pipe" => Some(Self::Pipe),
            _ => None,
        }
    }
}

pub struct SpawnOptions {
    pub program: PathBuf,
    /// Passed after `--shm NAME --session HEX --wake KIND`.
    pub args: Vec<OsString>,
    pub profile: Profile,
    pub tx_capacity: u32,
    pub rx_capacity: u32,
    pub host_caps: u64,
    /// Capabilities the worker must announce.
    pub required_caps: u64,
    pub wake: WakeKind,
    /// How long the host spins before it sleeps while waiting for a reply.
    pub spin: Duration,
    /// How long the worker spins before it sleeps while waiting for a command.
    pub worker_spin: Duration,
    pub ready_timeout: Duration,
    /// After this long without a reply the host says so, once, on stderr. It
    /// never ends the worker: one stopped in a debugger must survive.
    pub stall_report: Duration,
    /// Set by whoever no longer waits for the worker, from any thread: the
    /// wait in progress then ends the worker and returns. Only a user's Stop
    /// sets it.
    pub give_up: Arc<AtomicBool>,
}

impl SpawnOptions {
    pub fn new(program: PathBuf, profile: Profile) -> Self {
        Self {
            program,
            args: Vec::new(),
            profile,
            tx_capacity: 1 << 17,
            rx_capacity: 1 << 14,
            host_caps: 0,
            required_caps: 0,
            wake: if cfg!(target_os = "linux") {
                WakeKind::Address
            } else {
                WakeKind::Pipe
            },
            spin: Duration::from_micros(20),
            worker_spin: Duration::from_micros(20),
            ready_timeout: Duration::from_secs(10),
            stall_report: Duration::from_secs(10),
            give_up: Arc::default(),
        }
    }
}

fn random_u64(salt: u64) -> u64 {
    use std::hash::{BuildHasher, Hasher};
    let mut hasher = std::collections::hash_map::RandomState::new().build_hasher();
    hasher.write_u64(salt);
    if let Ok(now) = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH) {
        hasher.write_u128(now.as_nanos());
    }
    hasher.write_usize(&salt as *const u64 as usize);
    hasher.finish()
}

fn require_capabilities(available: u64, required: u64) -> Result<(), IpcError> {
    let missing = required & !available;
    if missing == 0 {
        return Ok(());
    }
    let names = [
        (caps::QUANTUM, "QUANTUM"),
        (caps::DECISION_NOTIFY, "DECISION_NOTIFY"),
        (caps::REGS_READ, "REGS_READ"),
        (caps::REINIT, "REINIT"),
        (caps::RX_DELIVER_TX_DRAIN, "RX_DELIVER_TX_DRAIN"),
        (caps::POWER_EVENTS, "POWER_EVENTS"),
        (caps::POINTS, "POINTS"),
    ]
    .into_iter()
    .filter_map(|(bit, name)| (missing & bit != 0).then_some(name))
    .collect::<Vec<_>>();
    let detail = if names.is_empty() {
        String::new()
    } else {
        format!(" ({})", names.join(", "))
    };
    Err(IpcError::Protocol(format!(
        "worker capabilities {available:#x} lack {missing:#x}{detail}. Rebuild the emulator worker with the host"
    )))
}

/// Guest RAM as words read atomically, from [`Host::ram_words`]. It keeps the
/// memory mapped.
pub struct RamWords {
    _map: Arc<Mapping>,
    first: *const AtomicU64,
    words: usize,
}

// SAFETY: it only reads, atomically, memory that `_map` keeps mapped.
unsafe impl Send for RamWords {}

impl std::ops::Deref for RamWords {
    type Target = [AtomicU64];

    fn deref(&self) -> &[AtomicU64] {
        // SAFETY: within the mapping, which lives as long as `self`.
        unsafe { std::slice::from_raw_parts(self.first, self.words) }
    }
}

/// The host's end: owns the segment, the worker process and its pipes.
pub struct Host {
    // Ring ends first: they point into `map`, which is dropped last.
    tx: Consumer<'static>,
    rx: Producer<'static>,
    channel: Channel,
    /// A view with no lifetime of its own; it never leaves this module.
    region: Region,
    stdin: Option<ChildStdin>,
    _stdout: Option<ChildStdout>,
    child: Child,
    exited: Option<String>,
    seq: u32,
    generation: u32,
    /// (sequence, opcode) of the command awaiting its reply.
    open: Option<(u32, u32)>,
    spin: Duration,
    reply: Box<Envelope>,
    worker_caps: u64,
    /// When the outstanding command was posted, and whether its stall has
    /// been reported.
    posted: Instant,
    stall_reported: bool,
    stall_report: Duration,
    stall_sink: Box<dyn Write + Send>,
    give_up: Arc<AtomicBool>,
    // Owns the memory every field above points into; dropped last, or with the
    // last [`RamWords`].
    map: Arc<Mapping>,
}

// Every `--wake` value means events here: WaitOnAddress cannot cross process
// boundaries, and the stdin pipe is reserved for host liveness.
#[cfg(windows)]
fn windows_channel(session: u64, host: bool) -> Result<Channel, IpcError> {
    crate::wake::windows_events::Events::pair(session, host)
        .map(Channel::Events)
        .map_err(|e| IpcError::Io(format!("worker events: {e}")))
}

impl Host {
    /// Create the segment, start the worker and wait until it has attached.
    pub fn spawn(opts: &SpawnOptions) -> Result<Self, IpcError> {
        let layout = Layout::plan(opts.profile.ram_size, opts.tx_capacity, opts.rx_capacity)?;
        let pid = std::process::id();
        let session_id = random_u64(u64::from(pid)) | 1;
        let name = format!("/swsw.{pid}.{:08x}", random_u64(session_id) as u32);
        let cname = CString::new(name.clone()).map_err(|e| IpcError::Io(e.to_string()))?;
        let map = Mapping::create(&cname, layout.total_size as usize)
            .map_err(|e| IpcError::Io(format!("shm_open {name}: {e}")))?;
        let unlink = || {
            let _ = shm::unlink(&cname);
        };
        let init = HeaderInit {
            session_id,
            host_pid: pid,
            host_caps: opts.host_caps,
            profile: opts.profile,
            layout,
        };
        // SAFETY: a new, zeroed, page-aligned mapping of `len` bytes, whose name no other process
        // has been given yet.
        let region = match unsafe { Region::initialize(map.as_ptr(), map.len(), &init) } {
            Ok(region) => region,
            Err(e) => {
                unlink();
                return Err(e.into());
            }
        };
        let mut command = Command::new(&opts.program);
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            command.creation_flags(0x0800_0000); // CREATE_NO_WINDOW
        }
        command
            .arg("--shm")
            .arg(&name)
            .arg("--session")
            .arg(format!("{session_id:016x}"))
            .arg("--wake")
            .arg(opts.wake.as_str())
            .arg("--spin-us")
            .arg(opts.worker_spin.as_micros().to_string())
            .args(&opts.args)
            .stdin(Stdio::piped())
            // The host's stdout is the run log: the worker never writes there.
            .stdout(if cfg!(unix) && opts.wake == WakeKind::Pipe {
                Stdio::piped()
            } else {
                Stdio::null()
            })
            .stderr(Stdio::inherit());
        let mut child = match command.spawn() {
            Ok(child) => child,
            Err(e) => {
                unlink();
                return Err(IpcError::Io(format!(
                    "cannot start {}: {e}",
                    opts.program.display()
                )));
            }
        };
        let stdin = child.stdin.take();
        let stdout = child.stdout.take();
        let ends = (|| {
            #[cfg(windows)]
            let channel = windows_channel(session_id, true)?;
            #[cfg(unix)]
            let channel = match opts.wake {
                WakeKind::Address => Channel::Address,
                WakeKind::Pipe => {
                    use std::os::fd::AsRawFd;
                    let (Some(input), Some(output)) = (&stdin, &stdout) else {
                        return Err(IpcError::Io("worker pipes missing".into()));
                    };
                    let pipe = crate::wake::pipe::Pipe::new(output.as_raw_fd(), input.as_raw_fd())
                        .map_err(|e| IpcError::Io(format!("worker pipes: {e}")))?;
                    Channel::Pipe(pipe)
                }
            };
            // SAFETY: `map`, moved into the `Host` below, outlives both ends: it is its last field.
            match unsafe { (region.tx_ring().consumer(), region.rx_ring().producer()) } {
                (Ok(tx), Ok(rx)) => Ok((channel, tx, rx)),
                _ => Err(IpcError::Protocol("ring ends already claimed".into())),
            }
        })();
        let (channel, tx, rx) = match ends {
            Ok(ends) => ends,
            Err(e) => {
                unlink();
                let _ = child.kill();
                let _ = child.wait();
                return Err(e);
            }
        };
        let mut host = Self {
            tx,
            rx,
            channel,
            region,
            stdin,
            _stdout: stdout,
            child,
            exited: None,
            seq: 0,
            generation: 0,
            open: None,
            spin: opts.spin,
            reply: Box::new(Envelope::new(0)),
            worker_caps: 0,
            posted: Instant::now(),
            stall_reported: false,
            stall_report: opts.stall_report,
            stall_sink: Box::new(std::io::stderr()),
            give_up: opts.give_up.clone(),
            map: Arc::new(map),
        };
        let ready = host.await_ready(opts.ready_timeout);
        // From here on the object lives exactly as long as a mapping does.
        unlink();
        ready?;
        let header = host.region.header();
        host.worker_caps = header.worker_caps.load(Acquire);
        require_capabilities(host.worker_caps, opts.required_caps)?;
        Ok(host)
    }

    fn await_ready(&mut self, timeout: Duration) -> Result<(), IpcError> {
        let start = Instant::now();
        loop {
            let seen = self.region.mailbox().host_bell.value();
            match self.region.header().worker_state.load(Acquire) {
                state::READY => return Ok(()),
                state::FAILED => return Err(IpcError::Refused(self.region.startup_error())),
                _ => {}
            }
            let Some(left) = timeout
                .checked_sub(start.elapsed())
                .filter(|left| !left.is_zero())
            else {
                return Err(IpcError::Timeout("attach to its shared memory"));
            };
            self.wait_host_bell(seen, Some(left))?;
        }
    }

    /// Wait for the worker to change the host bell, at most `budget` (what
    /// is left of the caller's own deadline) and never longer than the
    /// liveness interval, then check that the worker lives.
    fn wait_host_bell(&mut self, seen: u32, budget: Option<Duration>) -> Result<(), IpcError> {
        let limit = budget.map_or(LIVENESS, |budget| budget.min(LIVENESS));
        let bell = &self.region.mailbox().host_bell;
        match bell.wait(seen, self.spin, Some(limit), &self.channel) {
            Wait::Changed(_) => Ok(()),
            Wait::TimedOut => match self.child.try_wait() {
                Ok(Some(status)) => Err(self.gone(status.to_string())),
                Ok(None) if self.give_up.load(Relaxed) => {
                    let status = self.reap(Duration::ZERO);
                    Err(self.gone(status))
                }
                Ok(None) => {
                    self.report_stall();
                    Ok(())
                }
                Err(e) => Err(IpcError::Io(e.to_string())),
            },
            Wait::PeerGone => {
                // The pipe closed: the process is ending or has ended.
                let status = self.reap(Duration::from_millis(500));
                Err(self.gone(status))
            }
        }
    }

    /// One line, once per stalled command, never a kill: a worker stopped
    /// in a debugger or starved by the system may still answer.
    fn report_stall(&mut self) {
        let Some((seq, opcode)) = self.open else {
            return;
        };
        let waited = self.posted.elapsed();
        if self.stall_reported || waited < self.stall_report {
            return;
        }
        self.stall_reported = true;
        let _ = writeln!(
            self.stall_sink,
            "emulator worker pid {} has not answered {} (seq {seq}) for {:.0} s; still waiting",
            self.child.id(),
            op::name(opcode),
            waited.as_secs_f64(),
        );
    }

    /// Where stall reports go instead of stderr (tests, embedding hosts).
    pub fn set_stall_sink(&mut self, sink: Box<dyn Write + Send>) {
        self.stall_sink = sink;
    }

    fn gone(&mut self, status: String) -> IpcError {
        self.exited = Some(status.clone());
        self.open = None;
        IpcError::WorkerExited(status)
    }

    /// Wait for the child to end; past `patience`, end it. Either way it is
    /// reaped when this returns, so no zombie and no live writer of guest RAM
    /// is left behind.
    fn reap(&mut self, patience: Duration) -> String {
        let start = Instant::now();
        loop {
            match self.child.try_wait() {
                Ok(Some(status)) => return status.to_string(),
                Ok(None) if start.elapsed() < patience => {
                    std::thread::sleep(Duration::from_millis(2))
                }
                _ => {
                    let _ = self.child.kill();
                    return match self.child.wait() {
                        Ok(status) => format!("killed: {status}"),
                        Err(e) => e.to_string(),
                    };
                }
            }
        }
    }

    pub fn worker_pid(&self) -> u32 {
        self.child.id()
    }

    pub fn worker_caps(&self) -> u64 {
        self.worker_caps
    }

    pub fn channel_name(&self) -> &'static str {
        self.channel.name()
    }

    pub fn generation(&self) -> u32 {
        self.generation
    }

    /// Make the next command's sequence `last + 1` (skipping 0): for tests
    /// that bring the 32-bit sequence round its wrap.
    #[doc(hidden)]
    pub fn set_last_sequence(&mut self, last: u32) {
        self.seq = last;
    }

    /// The generation the next commands carry. Raise it with `INIT`.
    pub fn set_generation(&mut self, generation: u32) {
        self.generation = generation;
    }

    /// Guest RAM. The borrow keeps the host from running a command while it
    /// is held, so the worker never writes it meanwhile.
    pub fn ram(&self) -> &[u8] {
        assert!(self.open.is_none(), "guest RAM read while a command runs");
        // SAFETY: the RAM lies in `map`, and no command is open, so the worker does not write it.
        unsafe { std::slice::from_raw_parts(self.region.ram(), self.region.ram_len()) }
    }

    /// Guest RAM for a reader that does not wait for the guest to stand still:
    /// it may be written while read, and what is read need not agree with
    /// itself. No restart happens while it is held: a host that takes it must
    /// end its run at a guest's reset.
    pub fn ram_words(&self) -> RamWords {
        // The RAM is page aligned and whole pages long.
        RamWords {
            _map: self.map.clone(),
            first: self.region.ram().cast(),
            words: self.region.ram_len() / 8,
        }
    }

    /// Copy `bytes` into guest RAM at `offset`, as after a reset, when
    /// [`RamWords`] may be reading it; false if they do not fit.
    #[must_use]
    pub fn load(&mut self, offset: usize, bytes: &[u8]) -> bool {
        assert!(
            self.open.is_none(),
            "guest RAM written while a command runs"
        );
        let len = self.region.ram_len();
        if offset.checked_add(bytes.len()).is_none_or(|end| end > len) {
            return false;
        }
        // SAFETY: the RAM is page-aligned, mapped and `len / 8` words long, and
        // whoever else reads it meanwhile does so atomically, as words.
        let words =
            unsafe { std::slice::from_raw_parts(self.region.ram().cast::<AtomicU64>(), len / 8) };
        let (mut at, mut rest) = (offset, bytes);
        while !rest.is_empty() {
            let (word, skip) = (&words[at / 8], at % 8);
            let take = rest.len().min(8 - skip);
            let mut new = word.load(Relaxed).to_ne_bytes();
            new[skip..skip + take].copy_from_slice(&rest[..take]);
            word.store(u64::from_ne_bytes(new), Relaxed);
            (at, rest) = (at + take, &rest[take..]);
        }
        true
    }

    pub fn ram_mut(&mut self) -> &mut [u8] {
        assert!(
            self.open.is_none(),
            "guest RAM written while a command runs"
        );
        // A `RamWords` reads this memory from another thread.
        assert!(
            Arc::get_mut(&mut self.map).is_some(),
            "guest RAM written while its words are held"
        );
        // SAFETY: as in `ram`; `&mut self` and the check above leave no other reference or
        // `RamWords`.
        unsafe { std::slice::from_raw_parts_mut(self.region.ram(), self.region.ram_len()) }
    }

    /// Worker-to-host events.
    pub fn tx(&mut self) -> Drainer<'_> {
        Drainer(&mut self.tx)
    }

    /// Host-to-worker events.
    pub fn rx(&mut self) -> Pusher<'_> {
        Pusher(&mut self.rx)
    }

    pub fn busy(&self) -> bool {
        self.open.is_some()
    }

    /// Post a command; the worker starts on it at once.
    pub fn send<T: Payload>(&mut self, opcode: u32, payload: &T) -> Result<u32, IpcError> {
        let mut env = Envelope::new(opcode);
        env.put(payload);
        self.send_envelope(env)
    }

    pub fn send_empty(&mut self, opcode: u32) -> Result<u32, IpcError> {
        self.send_envelope(Envelope::new(opcode))
    }

    fn send_envelope(&mut self, mut env: Envelope) -> Result<u32, IpcError> {
        if let Some(status) = &self.exited {
            return Err(IpcError::WorkerExited(status.clone()));
        }
        if self.open.is_some() {
            return Err(IpcError::Protocol("a command is still outstanding".into()));
        }
        self.seq = self.seq.wrapping_add(1).max(1);
        env.seq = self.seq;
        env.generation = self.generation;
        // Forget the last decision while the worker is idle: after the
        // sequence wraps, an old decision would match a new command. The
        // bell's store below orders this before the worker's next decision.
        self.region.mailbox().decision.store(0, Relaxed);
        // SAFETY: no command is outstanding, so the worker does not read the
        // command envelope until the bell below publishes the new sequence.
        unsafe { env.write_shared(self.region.command()) };
        self.open = Some((self.seq, env.opcode));
        self.posted = Instant::now();
        self.stall_reported = false;
        self.region
            .mailbox()
            .worker_bell
            .publish(self.seq, &self.channel);
        Ok(self.seq)
    }

    /// For a quantum sent with `NOTIFY_DECISION`: the published decision, or
    /// `None` if the reply came without one (an error before execution).
    pub fn wait_decision(&mut self) -> Result<Option<u32>, IpcError> {
        let (seq, _) = self
            .open
            .ok_or_else(|| IpcError::Protocol("no command outstanding".into()))?;
        loop {
            let seen = self.region.mailbox().host_bell.value();
            let mailbox = self.region.mailbox();
            let decision = mailbox.decision.load(Acquire);
            if (decision >> 32) as u32 == seq {
                return Ok(Some(decision as u32));
            }
            if mailbox.reply_seq.load(Acquire) == seq {
                // The worker stores a decision before its reply; this load,
                // after the Acquire above, sees it if there was one. Without
                // it, a host preempted between the two loads would miss it.
                let decision = mailbox.decision.load(Acquire);
                return Ok(((decision >> 32) as u32 == seq).then_some(decision as u32));
            }
            self.wait_host_bell(seen, None)?;
        }
    }

    /// Wait for the reply to the outstanding command.
    pub fn wait_reply(&mut self) -> Result<&Envelope, IpcError> {
        self.wait_reply_within(None)
    }

    fn wait_reply_within(&mut self, limit: Option<Duration>) -> Result<&Envelope, IpcError> {
        let (seq, opcode) = self
            .open
            .ok_or_else(|| IpcError::Protocol("no command outstanding".into()))?;
        let start = Instant::now();
        loop {
            let seen = self.region.mailbox().host_bell.value();
            if self.region.mailbox().reply_seq.load(Acquire) == seq {
                break;
            }
            let left = match limit {
                Some(limit) => match limit
                    .checked_sub(start.elapsed())
                    .filter(|left| !left.is_zero())
                {
                    Some(left) => Some(left),
                    None => return Err(IpcError::Timeout("reply")),
                },
                None => None,
            };
            self.wait_host_bell(seen, left)?;
        }
        // SAFETY: the Acquire load above saw the worker's Release store, and
        // a conforming worker does not touch the reply until the next
        // command (its endpoint allows one reply per command).
        unsafe { Envelope::read_shared(self.region.reply(), &mut self.reply) };
        let reply = &*self.reply;
        if reply.seq != seq || reply.opcode != opcode || reply.generation != self.generation {
            let error = format!(
                "reply seq {} opcode {:#x} generation {} for command seq {seq} opcode {opcode:#x} generation {}",
                reply.seq, reply.opcode, reply.generation, self.generation
            );
            // The command may still be running: nothing (guest RAM, the
            // command slot) is the host's again until the worker is gone.
            let status = self.reap(Duration::ZERO);
            self.exited = Some(format!("killed after a protocol violation ({status})"));
            self.open = None;
            return Err(IpcError::Protocol(error));
        }
        self.open = None;
        Ok(&*self.reply)
    }

    /// Take every event the worker transmitted. `waiting` is what the last
    /// reply said still waits in the worker; the host asks for it with
    /// `DRAIN` until none is left, and each `DRAIN` must publish exactly the
    /// events by which it shrank the backlog, or the worker is broken and
    /// this stops instead of asking for ever. Returns the `DRAIN`s needed.
    pub fn collect_tx(
        &mut self,
        mut waiting: u64,
        mut each: impl FnMut(Event),
    ) -> Result<u64, IpcError> {
        let corrupt =
            |e: crate::ring::RingError| IpcError::Protocol(format!("worker-to-host ring: {e}"));
        self.tx.drain(&mut each).map_err(corrupt)?;
        let mut drains = 0;
        while waiting > 0 {
            drains += 1;
            let reply = self.call_empty(op::DRAIN)?;
            if reply.status != status::OK {
                return Err(IpcError::Protocol(format!(
                    "DRAIN: {}: {}",
                    status::name(reply.status),
                    reply.text()
                )));
            }
            let left = reply.get::<crate::proto::DrainReply>().waiting;
            let moved = self.tx.drain(&mut each).map_err(corrupt)? as u64;
            if left >= waiting || moved != waiting - left {
                return Err(IpcError::Protocol(format!(
                    "DRAIN published {moved} events and left {left} of the {waiting} it had"
                )));
            }
            waiting = left;
        }
        Ok(drains)
    }

    /// Send and wait.
    pub fn call<T: Payload>(&mut self, opcode: u32, payload: &T) -> Result<&Envelope, IpcError> {
        self.send(opcode, payload)?;
        self.wait_reply()
    }

    pub fn call_empty(&mut self, opcode: u32) -> Result<&Envelope, IpcError> {
        self.send_empty(opcode)?;
        self.wait_reply()
    }

    /// Ask the worker to leave, then make sure it has.
    pub fn shutdown(mut self) -> Result<String, IpcError> {
        self.close()
    }

    fn close(&mut self) -> Result<String, IpcError> {
        if let Some(status) = &self.exited {
            return Ok(status.clone());
        }
        let mut result = Ok(());
        let ready = self.region.header().worker_state.load(Acquire) == state::READY;
        if self.open.is_none() && ready {
            // A worker that does not answer within a second is ended below.
            result = self.send_empty(op::SHUTDOWN).and_then(|_| {
                match self.wait_reply_within(Some(Duration::from_secs(1)))?.status {
                    status::OK => Ok(()),
                    code => Err(IpcError::Protocol(format!(
                        "SHUTDOWN: {}",
                        status::name(code)
                    ))),
                }
            });
        }
        // End of file on its stdin ends the worker in any state.
        drop(self.stdin.take());
        let start = Instant::now();
        let status = loop {
            match self.child.try_wait() {
                Ok(Some(status)) => break status.to_string(),
                Ok(None) if start.elapsed() < Duration::from_secs(2) => {
                    std::thread::sleep(Duration::from_millis(5))
                }
                _ => {
                    let _ = self.child.kill();
                    break self
                        .child
                        .wait()
                        .map(|s| s.to_string())
                        .unwrap_or_else(|e| e.to_string());
                }
            }
        };
        self.exited = Some(status.clone());
        result.map(|_| status)
    }
}

impl Drop for Host {
    fn drop(&mut self) {
        let _ = self.close();
    }
}

/// Publishes what the current quantum will do, before it does it.
pub struct Decider<'a> {
    mailbox: &'a crate::layout::Mailbox,
    channel: &'a Channel,
    seq: u32,
}

impl Decider<'_> {
    pub fn decide(&self, kind: u32) {
        self.mailbox
            .decision
            .store(u64::from(self.seq) << 32 | u64::from(kind), Release);
        self.mailbox.host_bell.bump(self.channel);
    }
}

/// Command line of a worker: `--shm NAME --session HEX --wake KIND
/// [--spin-us N] REST...`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WorkerArgs {
    pub shm: String,
    pub session: u64,
    pub wake: WakeKind,
    pub spin: Duration,
    /// Everything this crate does not know, for the worker itself.
    pub rest: Vec<String>,
}

impl WorkerArgs {
    pub fn parse(args: impl IntoIterator<Item = String>) -> Result<Self, Error> {
        let mut args = args.into_iter();
        let (mut shm, mut session, mut wake, mut spin) =
            (None, None, WakeKind::Pipe, Duration::from_micros(20));
        let mut rest = Vec::new();
        while let Some(arg) = args.next() {
            match arg.as_str() {
                "--shm" => shm = Some(args.next().ok_or_else(|| Error::fault("--shm NAME"))?),
                "--session" => {
                    let text = args.next().ok_or_else(|| Error::fault("--session HEX"))?;
                    session = Some(
                        u64::from_str_radix(&text, 16)
                            .map_err(|_| Error::fault("--session HEX"))?,
                    );
                }
                "--wake" => {
                    wake = args
                        .next()
                        .as_deref()
                        .and_then(WakeKind::parse)
                        .ok_or_else(|| Error::fault("--wake address|pipe"))?;
                }
                "--spin-us" => {
                    let micros = args
                        .next()
                        .and_then(|v| v.parse().ok())
                        .ok_or_else(|| Error::fault("--spin-us N"))?;
                    spin = Duration::from_micros(micros);
                }
                _ => rest.push(arg),
            }
        }
        Ok(Self {
            shm: shm.ok_or_else(|| Error::fault("--shm NAME required"))?,
            session: session.ok_or_else(|| Error::fault("--session HEX required"))?,
            wake,
            spin,
            rest,
        })
    }
}

/// The worker's end.
pub struct Worker {
    tx: Producer<'static>,
    rx: Consumer<'static>,
    channel: Channel,
    region: Region,
    /// Sequence of the command being handled (or last handled).
    seq: u32,
    /// The current command has not been answered yet.
    awaiting: bool,
    command: Box<Envelope>,
    generation: u32,
    spin: Duration,
    /// Spun for the next command where this is longer than `spin`.
    awake: Duration,
    /// The system is asked for full speed while commands come.
    eager: bool,
    // Owns the memory every field above points into; dropped last.
    _map: Mapping,
}

impl Worker {
    /// Map and check the segment, announce `caps` and become `READY`.
    /// `accept` decides whether the profile is one this worker emulates.
    pub fn attach(
        args: &WorkerArgs,
        caps: u64,
        accept: impl FnOnce(&crate::layout::Profile) -> Result<(), Error>,
    ) -> Result<Self, IpcError> {
        let name = CString::new(args.shm.clone()).map_err(|e| IpcError::Io(e.to_string()))?;
        let map = Mapping::open(&name)
            .map_err(|e| IpcError::Io(format!("shm_open {}: {e}", args.shm)))?;
        // SAFETY: `map` is moved into the `Worker` and outlives the region and its ends.
        let region = unsafe { Region::open(map.as_ptr(), map.len()) }?;
        #[cfg(windows)]
        let channel = windows_channel(region.header().session_id, false)?;
        #[cfg(unix)]
        let channel = match args.wake {
            WakeKind::Address => Channel::Address,
            WakeKind::Pipe => Channel::Pipe(
                crate::wake::pipe::Pipe::new(0, 1)
                    .map_err(|e| IpcError::Io(format!("stdio pipes: {e}")))?,
            ),
        };
        let header = region.header();
        let refuse = |why: String| {
            region.refuse(&why, &channel);
            IpcError::Refused(why)
        };
        if header.session_id != args.session {
            return Err(refuse(
                LayoutError::Session {
                    expected: args.session,
                    found: header.session_id,
                }
                .to_string(),
            ));
        }
        if let Err(why) = accept(&header.profile) {
            return Err(refuse(format!(
                "profile {} ({}): {why}",
                header.profile.id,
                header.profile.name()
            )));
        }
        // A fresh segment has posted no command. The handled sequence starts
        // at that value before READY: read after it, a command the host
        // posts at once would be taken for one already handled, and both
        // sides would wait for each other for ever.
        let mailbox = region.mailbox();
        if mailbox.worker_bell.value() != 0 || mailbox.reply_seq.load(Acquire) != 0 {
            return Err(refuse(
                "the mailbox is not fresh: commands were posted before this worker attached".into(),
            ));
        }
        // SAFETY: `_map`, the `Worker`'s last field, outlives both ring ends.
        let (tx, rx) = match unsafe { (region.tx_ring().producer(), region.rx_ring().consumer()) } {
            (Ok(tx), Ok(rx)) => (tx, rx),
            _ => return Err(refuse("ring ends already claimed".into())),
        };
        header.worker_pid.store(std::process::id(), Release);
        header.worker_abi_minor.store(ABI_MINOR.into(), Release);
        header.worker_caps.store(caps, Release);
        header.worker_state.store(state::READY, Release);
        region.mailbox().host_bell.bump(&channel);
        debug_assert_eq!(header.abi_major, ABI_MAJOR);
        Ok(Self {
            tx,
            rx,
            channel,
            seq: 0,
            awaiting: false,
            region,
            command: Box::new(Envelope::new(0)),
            generation: 0,
            spin: args.spin,
            awake: Duration::ZERO,
            eager: false,
            _map: map,
        })
    }

    /// From now on wait for each command awake: spin until it comes, and
    /// sleep only when it takes longer than a run ever does. Costs a core
    /// while a run goes; a machine with too few does not spin. While commands
    /// come the thread asks for [`full_speed`].
    pub fn stay_awake(&mut self) {
        let cores = std::thread::available_parallelism().map_or(1, |n| n.get());
        self.awake = awake_bound(cores);
        self.eager = true;
    }

    pub fn profile(&self) -> crate::layout::Profile {
        self.region.header().profile
    }

    /// First byte of guest RAM, and its length. The worker may touch it only
    /// while handling a command.
    pub fn ram(&self) -> (*mut u8, usize) {
        (self.region.ram(), self.region.ram_len())
    }

    pub fn tx(&mut self) -> Pusher<'_> {
        Pusher(&mut self.tx)
    }

    pub fn rx(&mut self) -> Drainer<'_> {
        Drainer(&mut self.rx)
    }

    /// Both ring ends and a handle that publishes the current command's
    /// decision, for code that runs a quantum.
    pub fn split(&mut self) -> (Pusher<'_>, Drainer<'_>, Decider<'_>) {
        let decider = Decider {
            mailbox: self.region.mailbox(),
            channel: &self.channel,
            seq: self.seq,
        };
        (Pusher(&mut self.tx), Drainer(&mut self.rx), decider)
    }

    pub fn generation(&self) -> u32 {
        self.generation
    }

    /// The generation the worker accepts commands from (set by `INIT`).
    pub fn set_generation(&mut self, generation: u32) {
        self.generation = generation;
    }

    /// Wait for the next command. `Err(HostGone)` when the host has gone.
    /// Every command must be answered, once, before the next is taken.
    pub fn next(&mut self) -> Result<&Envelope, IpcError> {
        if self.awaiting {
            return Err(IpcError::Protocol(format!(
                "command seq {} was never answered",
                self.seq
            )));
        }
        let mut spin = self.spin.max(self.awake);
        // The first wait of an eager worker lasts no longer than a run's do:
        // past it, full speed is given back.
        let mut limit = if self.eager { AWAKE } else { IDLE };
        loop {
            let latest = self.region.mailbox().worker_bell.value();
            if latest != self.seq {
                self.seq = latest;
                // SAFETY: the host wrote the envelope before publishing the
                // sequence we just loaded with Acquire, and does not touch it
                // again until our reply.
                unsafe { Envelope::read_shared(self.region.command(), &mut self.command) };
                if self.command.seq != latest {
                    return Err(IpcError::Protocol(format!(
                        "command envelope seq {} under bell {latest}",
                        self.command.seq
                    )));
                }
                self.awaiting = true;
                if self.eager {
                    full_speed(true);
                }
                return Ok(&self.command);
            }
            match self
                .region
                .mailbox()
                .worker_bell
                .wait(self.seq, spin, Some(limit), &self.channel)
            {
                Wait::Changed(_) => {}
                // An idle worker does not wake up to spin again.
                Wait::TimedOut => {
                    full_speed(false);
                    (spin, limit) = (self.spin, IDLE);
                }
                Wait::PeerGone => return Err(IpcError::HostGone),
            }
        }
    }

    /// Publish the decision of the current quantum and go on without waiting.
    pub fn decide(&self, kind: u32) {
        Decider {
            mailbox: self.region.mailbox(),
            channel: &self.channel,
            seq: self.seq,
        }
        .decide(kind);
    }

    /// Answer the current command. A second answer is refused without
    /// touching shared memory: once published, the reply belongs to the host.
    pub fn reply<T: Payload>(&mut self, status: u32, payload: &T) -> Result<(), IpcError> {
        let mut env = Envelope::new(self.command.opcode);
        env.put(payload);
        self.send_reply(status, env)
    }

    pub fn reply_empty(&mut self, status: u32) -> Result<(), IpcError> {
        self.send_reply(status, Envelope::new(self.command.opcode))
    }

    pub fn reply_text(&mut self, status: u32, text: &str) -> Result<(), IpcError> {
        let mut env = Envelope::new(self.command.opcode);
        env.put_text(text);
        self.send_reply(status, env)
    }

    fn send_reply(&mut self, status: u32, mut env: Envelope) -> Result<(), IpcError> {
        if !std::mem::take(&mut self.awaiting) {
            return Err(IpcError::Protocol(format!(
                "command seq {} was already answered",
                self.seq
            )));
        }
        env.seq = self.seq;
        // The command's own generation, so that a STALE_GENERATION answer
        // reaches the host as that status, not as a mismatched reply.
        env.generation = self.command.generation;
        env.status = status;
        // SAFETY: the host reads the reply only after the Release store below.
        unsafe { env.write_shared(self.region.reply()) };
        let mailbox = self.region.mailbox();
        mailbox.reply_seq.store(self.seq, Release);
        mailbox.host_bell.bump(&self.channel);
        Ok(())
    }

    /// Mark the segment as left behind on purpose (after `SHUTDOWN`).
    pub fn mark_exited(&self) {
        self.region
            .header()
            .worker_state
            .store(state::EXITED, Release);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn capability_mismatch_names_the_missing_features() {
        let required = caps::REGS_READ | caps::POINTS | caps::POWER_EVENTS;
        require_capabilities(required | caps::REINIT, required).unwrap();
        let why = require_capabilities(0x1f, required)
            .unwrap_err()
            .to_string();
        assert!(why.contains("POWER_EVENTS, POINTS"), "{why}");
        assert!(why.contains("Rebuild the emulator worker"), "{why}");
        assert!(!why.contains("REGS_READ"), "{why}");
        let unknown = require_capabilities(0, 1 << 63).unwrap_err().to_string();
        assert!(unknown.contains("0x8000000000000000"), "{unknown}");
    }

    /// A named segment as `Host::spawn` makes it, without a child process.
    pub(super) fn segment(tag: &str) -> (Mapping, Region, WorkerArgs) {
        let name = format!("/swst.{}.{tag}", std::process::id());
        let cname = CString::new(name.clone()).unwrap();
        let _ = shm::unlink(&cname);
        let mut profile = Profile::allwinner_r16();
        profile.ram_size = 1 << 20;
        let layout = Layout::plan(profile.ram_size, 64, 64).unwrap();
        let map = Mapping::create(&cname, layout.total_size as usize).unwrap();
        let init = HeaderInit {
            session_id: 0x5e55,
            host_pid: std::process::id(),
            host_caps: 0,
            profile,
            layout,
        };
        // SAFETY: a new, zeroed, page-aligned mapping; only the caller of this helper learns its
        // name.
        let region = unsafe { Region::initialize(map.as_ptr(), map.len(), &init) }.unwrap();
        let args = WorkerArgs {
            shm: name,
            session: 0x5e55,
            wake: WakeKind::Address,
            spin: Duration::ZERO,
            rest: Vec::new(),
        };
        (map, region, args)
    }

    /// What the host does to post a command, by hand.
    pub(super) fn post(region: &Region, seq: u32, opcode: u32) {
        let mut env = Envelope::new(opcode);
        env.seq = seq;
        // SAFETY: the region is mapped, and no worker is inside a command that reads the slot.
        unsafe { env.write_shared(region.command()) };
        region.mailbox().worker_bell.publish(seq, &Channel::Address);
    }

    #[test]
    fn attach_refuses_a_mailbox_that_already_carries_a_command() {
        let (_map, region, args) = segment("stale");
        post(&region, 1, op::READ_REGS);
        match Worker::attach(&args, 0, |_| Ok(())) {
            Err(IpcError::Refused(why)) => assert!(why.contains("not fresh"), "{why}"),
            other => panic!("{:?}", other.map(|_| ())),
        }
        assert_eq!(region.header().worker_state.load(Acquire), state::FAILED);
        let _ = shm::unlink(&CString::new(args.shm).unwrap());
    }

    #[test]
    fn a_command_is_answered_once_and_answered_before_the_next() {
        let (_map, region, args) = segment("once");
        let mut worker = Worker::attach(&args, 0, |_| Ok(())).unwrap();
        post(&region, 1, op::READ_REGS);
        worker.next().unwrap();
        worker.reply_empty(status::OK).unwrap();
        assert_eq!(region.mailbox().reply_seq.load(Acquire), 1);
        // SAFETY: the slot is in the mapping, and this thread alone writes it.
        let published = unsafe { std::ptr::read_volatile(region.reply()) };
        assert!(matches!(
            worker.reply_empty(status::BAD_REQUEST),
            Err(IpcError::Protocol(_))
        ));
        // SAFETY: the slot is in the mapping, and this thread alone writes it.
        let after = unsafe { std::ptr::read_volatile(region.reply()) };
        assert_eq!(
            (after.status, after.seq),
            (published.status, published.seq),
            "the second answer wrote nothing"
        );
        post(&region, 2, op::READ_REGS);
        worker.next().unwrap();
        // Taking another command before answering this one is refused.
        assert!(matches!(worker.next(), Err(IpcError::Protocol(_))));
        let _ = shm::unlink(&CString::new(args.shm).unwrap());
    }

    #[test]
    fn a_command_posted_as_soon_as_the_worker_is_ready_is_taken() {
        let (_map, region, args) = segment("first");
        let mut worker = Worker::attach(&args, 0, |_| Ok(())).unwrap();
        assert_eq!(region.header().worker_state.load(Acquire), state::READY);
        // The host posts its first command before the worker first looks.
        post(&region, 1, op::READ_REGS);
        let command = worker.next().unwrap();
        assert_eq!((command.seq, command.opcode), (1, op::READ_REGS));
        let _ = shm::unlink(&CString::new(args.shm).unwrap());
    }

    #[test]
    fn only_a_machine_with_a_core_for_each_busy_thread_stays_awake() {
        let bound = if cfg!(target_os = "macos") {
            Duration::ZERO
        } else {
            AWAKE
        };
        assert_eq!(awake_bound(BUSY_THREADS), bound);
        assert_eq!(awake_bound(64), bound);
        assert_eq!(awake_bound(BUSY_THREADS - 1), Duration::ZERO);
    }

    /// Whether a worker that waits `awake` for its next command is asleep
    /// after `patience`; it is then given the command and must take it.
    fn asleep_after(tag: &str, awake: Duration, patience: Duration) -> bool {
        let (_map, region, args) = segment(tag);
        let (ready, attached) = std::sync::mpsc::channel();
        let slept = std::thread::scope(|scope| {
            let waiter = scope.spawn(|| {
                let mut worker = Worker::attach(&args, 0, |_| Ok(())).unwrap();
                worker.awake = awake;
                ready.send(()).unwrap();
                worker.next().unwrap().seq
            });
            attached.recv().unwrap();
            std::thread::sleep(patience);
            let slept = region.mailbox().worker_bell.has_sleeper();
            post(&region, 1, op::READ_REGS);
            assert_eq!(waiter.join().unwrap(), 1);
            slept
        });
        let _ = shm::unlink(&CString::new(args.shm.clone()).unwrap());
        slept
    }

    #[test]
    fn an_awake_worker_sleeps_only_past_its_bound() {
        let long = Duration::from_secs(30);
        assert!(!asleep_after("awake", long, Duration::from_millis(30)));
        let bound = Duration::from_millis(1);
        assert!(asleep_after("past", bound, Duration::from_millis(200)));
        assert!(asleep_after(
            "asleep",
            Duration::ZERO,
            Duration::from_millis(200)
        ));
    }

    #[test]
    fn worker_arguments() {
        let args = WorkerArgs::parse(
            [
                "--shm",
                "/swsw.1.2",
                "--unicorn-library",
                "x",
                "--session",
                "00ff",
                "--wake",
                "address",
                "--spin-us",
                "7",
            ]
            .map(String::from),
        )
        .unwrap();
        assert_eq!(args.shm, "/swsw.1.2");
        assert_eq!(args.session, 0xff);
        assert_eq!(args.wake, WakeKind::Address);
        assert_eq!(args.spin, Duration::from_micros(7));
        assert_eq!(args.rest, ["--unicorn-library", "x"]);
        assert!(WorkerArgs::parse(["--shm".to_string(), "/x".into()]).is_err());
        assert!(WorkerArgs::parse(["--session", "zz", "--shm", "/x"].map(String::from)).is_err());
    }
}
