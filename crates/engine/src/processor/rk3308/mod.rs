// SPDX-License-Identifier: Apache-2.0
//! The Rockchip RK3308 behind [`Processor`], its ARM64 cores run one of two
//! ways, by programs that speak one protocol:
//!
//! - virtualised in `sweepersim-hypervisor-worker`, on the computer's own
//!   ARM64 cores: fast, and no run repeats another bit for bit;
//! - emulated in `sweepersim-unicorn-a64-worker`, on any computer: slow, and
//!   one image and one seed give one run.
//!
//! Points: the pads `GPIO0_A0` to `GPIO4_D7`, `PWM0` to `PWM11`, `SARADC_IN0`
//! to `SARADC_IN7`, `UART0` to `UART4` and `NAME.quantity` of each circuit it
//! was opened with. A pad, PWM channel or port is read from the first slice
//! after its point was asked for.

use super::worker_client::{Client, Start};
use super::{Happened, HostCost, Point, PointKind, Processor, ResetCause, Value};
use crate::{messages::Message, tick};
use std::borrow::Cow;
use std::cell::RefCell;
use std::ffi::OsString;
use std::path::{Path, PathBuf};
use sweepersim_chip_rockchip_rk3308::{
    self as chip, ADC_POINTS, CIRCUIT_POINTS, CIRCUIT_STRIDE, PWM_POINTS, SERIAL_POINTS,
    WAITING_POINTS,
};
use sweepersim_cpu::{probe_host, select, Choice, Guest, Selected};
use sweepersim_error::Error;
use sweepersim_worker_link::circuit::Circuit;
use sweepersim_worker_link::proto::{
    power, QuantumRequest, ShortValue, QUANTUM_SETS, WATCHED_POINTS,
};
use sweepersim_worker_link::ring::{GUEST_POWER, UART_TX};
use sweepersim_worker_link::Profile;
use sweepersim_worker_link::RamWords;

/// The counter the worker's protocol counts in.
const CLOCK: tick::Clock = tick::Clock::new(24_000_000);

/// How this computer runs the chip's cores for `choice`, or why it cannot.
pub(crate) fn engine(choice: Choice) -> Result<Selected, Error> {
    select(choice, Guest::Aarch64, probe_host(hypervisor_present()))
}

/// Whether macOS has a hypervisor here: not in most virtual machines. That it
/// lets the worker in is found out when the guest starts. The answer holds for
/// as long as the computer runs and is asked once, of the kernel, at once.
#[cfg(target_os = "macos")]
fn hypervisor_present() -> bool {
    static PRESENT: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *PRESENT.get_or_init(|| {
        let mut value: libc::c_int = 0;
        let mut size = std::mem::size_of_val(&value);
        // SAFETY: a NUL-terminated name, and room of the size given for the
        // integer it names.
        let asked = unsafe {
            libc::sysctlbyname(
                c"kern.hv_support".as_ptr(),
                std::ptr::addr_of_mut!(value).cast(),
                &mut size,
                std::ptr::null_mut(),
                0,
            )
        };
        asked == 0 && value != 0
    })
}

/// KVM tells at once whether this process may use it.
#[cfg(target_os = "linux")]
fn hypervisor_present() -> bool {
    let mut kvm = std::fs::File::options();
    kvm.read(true).write(true).open("/dev/kvm").is_ok()
}

#[cfg(not(any(target_os = "macos", target_os = "linux")))]
fn hypervisor_present() -> bool {
    false
}

/// What a run says of how its chip's cores are run.
pub(crate) fn notice(engine: Selected) -> String {
    if engine == Selected::Emulation {
        Message::CpuEmulated.text()
    } else {
        Message::CpuVirtualised.text()
    }
}

/// The program that runs the chip, and what it is started with.
pub(crate) struct Worker {
    pub program: PathBuf,
    pub args: Vec<OsString>,
}

impl Worker {
    /// The worker of `engine`. `shim_dir` is where the session was told the
    /// emulator is; the AArch64 one lies in its folder `a64`.
    pub(crate) fn of(engine: Selected, shim_dir: Option<&Path>) -> Result<Self, Error> {
        let (name, variable) = if engine == Selected::Emulation {
            (
                "sweepersim-unicorn-a64-worker",
                "SWEEPERSIM_UNICORN_A64_WORKER",
            )
        } else {
            (
                "sweepersim-hypervisor-worker",
                "SWEEPERSIM_HYPERVISOR_WORKER",
            )
        };
        let program = super::worker_client::locate(name, None, variable)?;
        let args = match shim_dir {
            Some(directory) if engine == Selected::Emulation => {
                vec!["--unicorn-dir".into(), directory.join("a64").into()]
            }
            _ => Vec::new(),
        };
        Ok(Self { program, args })
    }
}

/// The board and what it boots.
pub(crate) struct Config {
    pub worker: Worker,
    pub ram_bytes: u64,
    /// An arm64 `Image` and its device tree; without them, the ones in the
    /// flash chip's boot partition.
    pub kernel: Option<(PathBuf, PathBuf)>,
    /// An initial RAM disk, if any.
    pub initrd: Option<PathBuf>,
    /// The flash chip's image, read and written in place.
    pub flash: Option<PathBuf>,
    /// Added to the tree's own kernel command line.
    pub bootargs: String,
    pub cpus: u32,
    pub circuits: Vec<Circuit>,
    /// The end of the run in ticks: a sleeping guest is not woken later.
    pub end: Option<u64>,
}

impl Config {
    fn board(&self) -> Result<String, Error> {
        let file = |key: &str, path: &Path| {
            let text = path.to_str().filter(|text| !text.contains('\n'));
            text.map(|text| format!("{key} {text}\n"))
                .ok_or_else(|| Error::fault(format!("the {key}'s path is not one line of text")))
        };
        let mut board = String::new();
        if let Some((kernel, tree)) = &self.kernel {
            board += &(file("kernel", kernel)? + &file("tree", tree)?);
        }
        for (key, path) in [("initrd", &self.initrd), ("flash", &self.flash)] {
            if let Some(path) = path {
                board += &file(key, path)?;
            }
        }
        if !self.bootargs.is_empty() {
            board += &format!("bootargs {}\n", self.bootargs.replace('\n', " "));
        }
        board += &format!("cpus {}\n", self.cpus);
        for circuit in &self.circuits {
            board += &format!("{circuit}\n");
        }
        Ok(board)
    }
}

pub(crate) struct Rk3308 {
    client: Client,
    circuits: Vec<Circuit>,
    /// The points asked for, which every slice reads; asking changes nothing
    /// of the chip.
    asked: RefCell<Vec<u32>>,
    /// Values for the next slice to put on their points.
    sets: Vec<ShortValue>,
    /// Why a value put at once was not taken: the next slice fails with it.
    refused: Option<Error>,
    end: u64,
    /// The tick of the chip's last reset: its counter restarts there.
    base: u64,
    /// The slice begun is empty: nothing was posted.
    idle: bool,
}

impl Rk3308 {
    pub(crate) fn open(config: Config) -> Result<Self, Error> {
        let board = config.board()?;
        let start = Start {
            program: config.worker.program,
            profile: Profile::rk3308(config.ram_bytes),
            args: config.worker.args,
            // The worker loads the kernel itself before it answers.
            ready_timeout: std::time::Duration::from_secs(60),
        };
        let client = Client::boot(start, Vec::new(), &board, Vec::new())?;
        Ok(Self {
            client,
            circuits: config.circuits,
            asked: RefCell::default(),
            sets: Vec::new(),
            refused: None,
            end: config.end.map_or(0, |end| CLOCK.cycles(end)),
            base: 0,
            idle: false,
        })
    }

    /// The memory as the guest writes it, from address 0.
    pub(crate) fn live_ram(&self) -> RamWords {
        self.client.ram_words()
    }

    fn circuit_point(&self, name: &str) -> Option<u32> {
        let (part, quantity) = name.split_once('.')?;
        let at = self.circuits.iter().position(|c| c.name == part)?;
        let nth = sweepersim_parts::quantities(&self.circuits[at].part)
            .iter()
            .position(|q| *q == quantity)?;
        Some(CIRCUIT_POINTS + at as u32 * CIRCUIT_STRIDE + nth as u32)
    }

    fn watch(&self, points: &[u32]) -> Result<(), Error> {
        let mut asked = self.asked.borrow_mut();
        for &point in points {
            if !asked.contains(&point) {
                if asked.len() == WATCHED_POINTS {
                    return Err(Error::fault(format!(
                        "the RK3308 is read at {WATCHED_POINTS} points at most"
                    )));
                }
                asked.push(point);
            }
        }
        Ok(())
    }

    fn port(point: Point) -> Option<u8> {
        point
            .0
            .checked_sub(SERIAL_POINTS)
            .filter(|&n| n < chip::SERIAL_PORTS)
            .map(|n| n as u8)
    }
}

impl Processor for Rk3308 {
    fn point(&self, name: &str, kind: PointKind) -> Result<Point, Error> {
        let own = chip::point(name);
        let within = |base: u32, count: u32| own.filter(|n| (base..base + count).contains(n));
        let point = match kind {
            PointKind::Pin => within(0, PWM_POINTS),
            PointKind::Analog => within(ADC_POINTS, chip::ADC_INPUTS),
            PointKind::Pwm | PointKind::PwmPin => within(PWM_POINTS, chip::PWM_CHANNELS),
            PointKind::Serial => within(SERIAL_POINTS, chip::SERIAL_PORTS),
            PointKind::Circuit => self.circuit_point(name),
        }
        .ok_or_else(|| Error::fault(format!("{name:?} is not a place for it on the RK3308")))?;
        match kind {
            // What a part says of how late it is, is read.
            PointKind::Circuit if name.ends_with(".latency") => self.watch(&[point])?,
            // A part's other points are inputs, and so is a converter's.
            PointKind::Circuit | PointKind::Analog => {}
            PointKind::Serial => self.watch(&[point, point - SERIAL_POINTS + WAITING_POINTS])?,
            _ => self.watch(&[point])?,
        }
        Ok(Point(point))
    }

    fn now(&self) -> u64 {
        self.base + CLOCK.tick(self.client.status.ticks)
    }

    /// The guest's cores run on their own: nothing is promised beyond now.
    fn begin(&mut self, until: u64) -> Result<u64, Error> {
        if let Some(refused) = self.refused.take() {
            return Err(refused);
        }
        let now = self.now();
        self.idle = until <= now;
        if self.idle {
            return Ok(now);
        }
        self.client.watch(&self.asked.borrow())?;
        let mut request = QuantumRequest {
            // A time between two of the chip's cycles is reached by the next
            // one: a step of none would not move a guest of one core.
            step: CLOCK
                .cycles(until - self.base)
                .saturating_sub(self.client.status.ticks)
                .max(u64::from(until > self.now())),
            wake_limit: self.end,
            ..QuantumRequest::default()
        };
        request.set_count = self.sets.len() as u32;
        for (to, from) in request.sets.iter_mut().zip(self.sets.drain(..)) {
            *to = from;
        }
        self.client.begin(&request)?;
        Ok(now)
    }

    fn finish(&mut self, out: &mut Vec<Happened>) -> Result<u64, Error> {
        if std::mem::take(&mut self.idle) {
            return Ok(self.now());
        }
        let reply = self.client.finish()?;
        let now = self.now();
        for event in &self.client.sent {
            match event.kind {
                UART_TX => {
                    let port = Point(SERIAL_POINTS + u32::from(event.port));
                    let at = (self.base + CLOCK.tick(event.tick)).min(now);
                    out.push(Happened::Byte {
                        at,
                        port,
                        byte: event.value as u8,
                    });
                }
                GUEST_POWER => {
                    let action = if event.port == power::RESET {
                        "reset"
                    } else {
                        "power-off"
                    };
                    out.push(Happened::Notice {
                        line: format!("GUEST_POWER action={action} stopping"),
                        ends: Some(format!("guest requested {action}")),
                    });
                }
                _ => {}
            }
        }
        if let Some(fault) = reply.fault() {
            return Err(Error::fault(format!("{fault} PC={:016x}", reply.status.pc)));
        }
        Ok(now)
    }

    fn reset(&mut self, _cause: ResetCause) -> Result<(), Error> {
        let now = self.now();
        self.sets.clear();
        self.refused = None;
        self.client.restart()?;
        self.base = now;
        Ok(())
    }

    fn sets_ahead(&self) -> bool {
        true
    }

    /// Sent with the next slice, for the worker to make at its moment: the
    /// guest's first counter tick at or after `at`, as a slice that ended at
    /// `at` would have reached.
    fn set_at(&mut self, at: u64, point: Point, high: bool) {
        if point.0 >= PWM_POINTS {
            return;
        }
        let since = at.saturating_sub(self.base);
        let cycles = CLOCK.cycles(since);
        let tick = cycles + u64::from(CLOCK.tick(cycles) < since);
        self.client.queue_pin(tick, point.0, high);
    }

    /// Short values go with the next slice; longer ones, such as a whole scan,
    /// at once. A value a point does not take is ignored.
    fn set(&mut self, point: Point, value: Value) {
        let takes = point.0 < PWM_POINTS
            || (ADC_POINTS..ADC_POINTS + chip::ADC_INPUTS).contains(&point.0)
            || point.0 >= CIRCUIT_POINTS;
        if !takes {
            return;
        }
        let short = !matches!(&value, Value::Numbers(numbers) if numbers.len() > 3);
        self.sets.retain(|set| set.point != point.0);
        if short && self.sets.len() < QUANTUM_SETS {
            self.sets.push(ShortValue::new(point.0, &value));
        } else if let Err(e) = self.client.set_point(point.0, &value) {
            self.refused.get_or_insert(e);
        }
    }

    fn get(&self, point: Point) -> Value {
        match self.client.value(point.0) {
            // Before the first slice that reads it, a port is not set up.
            Value::Open if Self::port(point).is_some() => Value::Level(false),
            value => value,
        }
    }

    fn send(&mut self, port: Point, byte: u8) -> Result<bool, Error> {
        let port =
            Self::port(port).ok_or_else(|| Error::fault("not a serial port of the RK3308"))?;
        // The FIFO takes a byte whether or not the program listens yet.
        self.client.queue_rx(port, byte);
        Ok(true)
    }

    fn waiting(&self, port: Point) -> usize {
        let Some(port) = Self::port(port) else {
            return 0;
        };
        let held = match self.client.value(WAITING_POINTS + u32::from(port)) {
            Value::Numbers(count) => count.first().map_or(0, |&n| n as usize),
            _ => 0,
        };
        held + self.client.pending(port)
    }

    fn frame_ticks(&self, _port: Point) -> Option<u64> {
        None
    }

    fn registers(&self) -> Vec<(&'static str, u64)> {
        vec![
            ("pc", self.client.status.pc),
            ("pstate", self.client.status.cpsr),
        ]
    }

    fn read(&self, from: u64, bytes: usize) -> Result<Cow<'_, [u8]>, Error> {
        // The RK3308's memory starts at address 0.
        let ram = self.client.ram();
        usize::try_from(from)
            .ok()
            .and_then(|at| ram.get(at..at.checked_add(bytes)?))
            .map(Cow::Borrowed)
            .ok_or_else(|| Error::fault(format!("no memory at {from:#x}+{bytes}")))
    }

    fn report(&self) -> HostCost {
        HostCost {
            describe: self.client.describe(),
            ..self.client.stats.clone()
        }
    }
}

#[cfg(test)]
mod tests;
