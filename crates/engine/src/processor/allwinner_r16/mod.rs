// SPDX-License-Identifier: Apache-2.0
//! The Allwinner R16 behind [`Processor`]: emulated in the worker process, or
//! stood in for by a firmware library that sees only the chip's peripherals.
//! It counts 24 MHz and runs a fixed budget of guest code per slice.
//!
//! Points: `UART0` to `UART2`, the pins `PB0` to `PH31`, `PH0` also as the
//! share of time it is high, driven by PWM0 or by the program, `pmic.dldo1` to
//! `pmic.dldo4` in volts and, of each compass it was opened
//! with, `NAME.field` in microtesla.
//!
//! What the emulation counts, as of the last slice: `cpu.irq` and `cpu.svc`
//! exceptions, `cpu.executed` bytes of code, `cpu.idle` ticks slept, `cpu.slept`
//! the ticks the last slice skipped, open when it did not sleep, and
//! `UART2.sent` bytes, likewise for each port. `bus.trace` set high reports bus
//! activity from the next slice on.

use sweepersim_error::Error;
mod ap_speed;
mod library;
pub use ap_speed::ApSpeed;
#[cfg(test)]
pub(crate) use library::{Port, Program};

use super::worker_client::{Client, Start};
use super::{Happened, HostCost, Point, PointKind, Processor, ResetCause, Value};
use crate::tick;
use std::borrow::Cow;
use std::collections::BTreeMap;
use std::path::Path;
use sweepersim_chip_allwinner_r16::{
    self as chip, compass, CIRCUIT_POINTS, SERIAL_POINTS, SERIAL_PORTS, SUPPLY_POINTS,
    WAITING_POINTS,
};
use sweepersim_worker_link::circuit::Circuit;
use sweepersim_worker_link::layout::{R16_RAM_BASE, R16_RAM_SIZE};
use sweepersim_worker_link::proto::{
    path, power, BoardStatus, QuantumReply, QuantumRequest, ShortValue, NOTIFY_DECISION,
    QUANTUM_SETS, TRACE_BUS, TRACE_READS,
};
use sweepersim_worker_link::ring::{
    ARISC_OVERFLOW, ARISC_SERVICE, BUS_READ, GUEST_POWER, PIN, TWI_ACK, UART_TX,
};
use sweepersim_worker_link::Event;
use sweepersim_worker_link::Profile;

/// What a view of a board names of this chip, as `stm32f103::board_names` does.
pub(crate) fn board_names(chip: &str) -> Option<(&'static str, String)> {
    (chip == "Allwinner R16").then(|| ("linux_port", "UART0".into()))
}

pub(crate) const HZ: u64 = 24_000_000;
/// The architected counter: the only source of the emulation's virtual time.
pub(crate) const AP_CLOCK: tick::Clock = tick::Clock::new(HZ);
/// Where the chip's RAM starts, and how much of it there is.
pub(crate) const RAM: u32 = R16_RAM_BASE;
pub(crate) const RAM_SIZE: usize = R16_RAM_SIZE as usize;

/// Serial ports, as points of the chip's board.
const UART: u32 = SERIAL_POINTS;
const UARTS: u32 = SERIAL_PORTS;
const PH0: Point = Point(7 * 32);
/// PH0 as the share of time it is high, whichever way the program drives it.
const PH0_SHARE: Point = Point(u32::MAX);
/// The emulation's counters and switches, beside the points of the board.
const IRQS: Point = Point(u32::MAX - 16);
const SVCS: Point = Point(u32::MAX - 15);
const EXECUTED: Point = Point(u32::MAX - 14);
const IDLE: Point = Point(u32::MAX - 13);
const SLEPT: Point = Point(u32::MAX - 12);
const TRACE: Point = Point(u32::MAX - 11);
/// Bytes a port has sent: this and the port's number.
const SENT: u32 = u32::MAX - 8;
const WORKER_PROGRAM: &str = "sweepersim-unicorn-worker";

/// Where the worker that emulates the chip is.
pub(crate) fn locate(explicit: Option<&Path>) -> Result<std::path::PathBuf, Error> {
    super::worker_client::locate(WORKER_PROGRAM, explicit, "SWEEPERSIM_UNICORN_WORKER")
}

/// The points every slice reads: what [`Processor::get`] and
/// [`Processor::waiting`] answer from, beside the pins' reports.
fn watched() -> Vec<u32> {
    let ports = (0..UARTS).flat_map(|n| [SERIAL_POINTS + n, WAITING_POINTS + n]);
    ports
        .chain([PH0.0])
        .chain(SUPPLY_POINTS..SUPPLY_POINTS + 4)
        .collect()
}

/// The worker's program and what it runs on.
pub(crate) struct WorkerConfig {
    pub program: std::path::PathBuf,
    pub unicorn_lib: std::path::PathBuf,
    pub shim_dir: std::path::PathBuf,
    pub sid_file: Option<std::path::PathBuf>,
    /// The flash image the eMMC reads and writes.
    pub flash: Option<std::path::PathBuf>,
}

/// What a boot loader has done: the CPU's entry, the kernel it put into RAM
/// and everything else it put there, as `(RAM offset, bytes)`.
pub(crate) struct Boot {
    pub pc: u32,
    pub r1: u32,
    pub r2: u32,
    pub cpsr: u32,
    pub kernel_offset: u64,
    pub kernel_len: u64,
    /// Code budget of a slice, in bytes; 0: the chip's default.
    pub slice_budget: u64,
    pub loads: Vec<(usize, Vec<u8>)>,
}

/// What runs the chip's program.
trait Core {
    fn status(&self) -> &BoardStatus;
    /// What stands on one of the [`watched`] points.
    fn value(&self, point: u32) -> Value;
    fn ram(&self) -> &[u8];
    /// What left the chip during the last slice, in order.
    fn sent(&self) -> &[Event];
    /// Bytes chosen for `port` that the program's receiver does not hold yet.
    fn pending(&self, port: usize) -> usize;
    fn queue_rx(&mut self, port: usize, byte: u8);
    fn begin(&mut self, request: &QuantumRequest) -> Result<(), Error>;
    /// Slice or sleep, for a request with [`NOTIFY_DECISION`].
    fn decision(&mut self) -> Result<Option<u32>, Error>;
    fn finish(&mut self) -> Result<QuantumReply, Error>;
    fn restart(&mut self) -> Result<(), Error>;
    fn cost(&self) -> HostCost;
    fn describe(&self) -> String;
}

impl Core for Client {
    fn status(&self) -> &BoardStatus {
        &self.status
    }

    fn value(&self, point: u32) -> Value {
        Client::value(self, point)
    }

    fn ram(&self) -> &[u8] {
        Client::ram(self)
    }

    fn sent(&self) -> &[Event] {
        &self.sent
    }

    fn pending(&self, port: usize) -> usize {
        Client::pending(self, port as u8)
    }

    fn queue_rx(&mut self, port: usize, byte: u8) {
        Client::queue_rx(self, port as u8, byte);
    }

    fn begin(&mut self, request: &QuantumRequest) -> Result<(), Error> {
        Client::begin(self, request)
    }

    fn decision(&mut self) -> Result<Option<u32>, Error> {
        Client::decision(self)
    }

    fn finish(&mut self) -> Result<QuantumReply, Error> {
        Client::finish(self)
    }

    fn restart(&mut self) -> Result<(), Error> {
        Client::restart(self)
    }

    fn cost(&self) -> HostCost {
        self.stats.clone()
    }

    fn describe(&self) -> String {
        Client::describe(self)
    }
}

/// How a run opens the chip.
#[derive(Clone, Copy, Default)]
pub(crate) struct Options {
    /// The end of the run in the chip's own ticks: a sleep stops there.
    pub end: Option<u64>,
    /// Another processor runs beside this one, so [`Processor::begin`] has to
    /// wait and see whether the slice runs or sleeps.
    pub beside: bool,
    /// Report every completed compass read.
    pub trace_reads: bool,
}

/// A compass the chip was opened with.
struct Wired {
    name: String,
    bus: u8,
    address: u8,
    /// What it measures, held from slice to slice.
    field: ShortValue,
}

pub(crate) struct R16 {
    core: Box<dyn Core>,
    options: Options,
    trace: bool,
    compasses: Vec<Wired>,
    /// What the program drives its pins and supplies to; absent: open.
    driven: BTreeMap<u32, Value>,
    /// The tick of the chip's last reset: its counter restarts there.
    base: u64,
    slept: Option<u64>,
    /// The slice begun is empty: nothing was posted.
    idle: bool,
}

impl R16 {
    fn new(core: Box<dyn Core>, options: Options, circuits: &[Circuit]) -> Result<Self, Error> {
        let compasses = circuits
            .iter()
            .filter(|circuit| circuit.part == "qmc")
            .enumerate()
            .map(|(at, circuit)| {
                let part = compass::Compass::read(circuit)?;
                // A part's point number follows its place in the wiring.
                let field =
                    ShortValue::new(CIRCUIT_POINTS + at as u32, &Value::Numbers(vec![0.0; 3]));
                Ok(Wired {
                    name: circuit.name.clone(),
                    bus: part.bus,
                    address: part.address,
                    field,
                })
            })
            .collect::<Result<Vec<Wired>, Error>>()?;
        if compasses.len() > QUANTUM_SETS {
            return Err(Error::fault(format!(
                "a slice carries the fields of at most {QUANTUM_SETS} compasses"
            )));
        }
        Ok(Self {
            core,
            options,
            trace: false,
            compasses,
            driven: BTreeMap::new(),
            base: 0,
            slept: None,
            idle: false,
        })
    }

    /// The emulated chip, booting as `boot` says with `circuits` on its board.
    pub(crate) fn emulated(
        worker: &WorkerConfig,
        boot: Boot,
        circuits: &[Circuit],
        options: Options,
    ) -> Result<Self, Error> {
        let mut args: Vec<std::ffi::OsString> = vec![
            "--unicorn-library".into(),
            worker.unicorn_lib.clone().into(),
            "--shim-dir".into(),
            worker.shim_dir.clone().into(),
        ];
        if let Some(path) = &worker.sid_file {
            args.extend(["--sid-file".into(), path.clone().into()]);
        }
        let mut board = format!(
            "entry {:#x} {:#x} {:#x} {:#x}\nkernel {:#x} {:#x}\nbudget {}\n",
            boot.pc,
            boot.r1,
            boot.r2,
            boot.cpsr,
            boot.kernel_offset,
            boot.kernel_len,
            boot.slice_budget,
        );
        for circuit in circuits {
            board += &format!("{circuit}\n");
        }
        if let Some(image) = &worker.flash {
            let image = image.to_str().filter(|path| !path.contains('\n'));
            board += &format!(
                "flash {}\n",
                image.ok_or_else(|| Error::fault(
                    "the flash image's path is not one line of text"
                ))?
            );
        }
        let start = Start {
            program: worker.program.clone(),
            profile: Profile::allwinner_r16(),
            args,
            ready_timeout: std::time::Duration::from_secs(20),
        };
        let client = Client::boot(start, boot.loads, &board, watched())?;
        Self::new(Box::new(client), options, circuits)
    }

    /// The firmware library at `path` in the chip's place.
    pub(crate) fn library(
        path: &Path,
        circuits: &[Circuit],
        options: Options,
    ) -> Result<Self, Error> {
        // SAFETY: the user names this library as the processor to run.
        let library = unsafe { library::Library::load(path, circuits)? };
        Self::new(Box::new(library), options, circuits)
    }

    /// `program` in the chip's place, as a firmware library is.
    #[cfg(test)]
    pub(crate) fn running(
        program: Box<dyn Program>,
        circuits: &[Circuit],
        options: Options,
    ) -> Result<Self, Error> {
        Self::new(
            Box::new(library::Library::running(program, circuits)?),
            options,
            circuits,
        )
    }

    /// A bare program where a kernel is loaded, 32 KiB into RAM, entered in
    /// supervisor mode.
    #[cfg(test)]
    pub(crate) fn program(
        worker: std::path::PathBuf,
        unicorn_lib: std::path::PathBuf,
        shim_dir: std::path::PathBuf,
        program: Vec<u8>,
        options: Options,
    ) -> Result<Self, Error> {
        const PROGRAM: u32 = 0x8000;
        let config = WorkerConfig {
            program: worker,
            unicorn_lib,
            shim_dir,
            sid_file: None,
            flash: None,
        };
        let boot = Boot {
            pc: RAM + PROGRAM,
            r1: 0,
            r2: 0,
            cpsr: 0x1d3,
            kernel_offset: PROGRAM.into(),
            // Its timer instructions are the worker's to find, as a kernel's are.
            kernel_len: program.len() as u64,
            slice_budget: 0,
            loads: vec![(PROGRAM as usize, program)],
        };
        Self::emulated(&config, boot, &[], options)
    }

    fn uart(port: Point) -> Option<usize> {
        port.0
            .checked_sub(UART)
            .filter(|&n| n < UARTS)
            .map(|n| n as usize)
    }

    /// One event of the ring as the chip's caller sees it.
    fn happened(&mut self, event: Event) -> Option<Happened> {
        let at = self.base + AP_CLOCK.tick(event.tick);
        Some(match event.kind {
            UART_TX => Happened::Byte {
                at,
                port: Point(UART + u32::from(event.port)),
                byte: event.value as u8,
            },
            PIN => {
                let value = event.pin_value()?;
                self.driven.insert(event.value, value.clone());
                Happened::Pin {
                    at,
                    pin: Point(event.value),
                    value,
                }
            }
            BUS_READ => {
                let part = self.compasses.get(usize::from(event.port))?;
                Happened::Transfer {
                    since_reset: at - self.base,
                    bus: part.bus,
                    sent: vec![part.address],
                    received: event.bytes().to_vec(),
                }
            }
            TWI_ACK => Happened::BusState {
                at,
                bus: event.data[0],
                status: event.port,
                byte: event.value as u8,
            },
            ARISC_SERVICE | ARISC_OVERFLOW | GUEST_POWER => return notice(&event),
            _ => return None,
        })
    }
}

/// A counter or switch of the emulation by its name.
fn counter(name: &str) -> Option<Point> {
    Some(match name {
        "cpu.irq" => IRQS,
        "cpu.svc" => SVCS,
        "cpu.executed" => EXECUTED,
        "cpu.idle" => IDLE,
        "cpu.slept" => SLEPT,
        "bus.trace" => TRACE,
        _ => {
            let port = name
                .strip_prefix("UART")?
                .strip_suffix(".sent")?
                .parse::<u32>()
                .ok()?;
            Point(SENT + (port < UARTS).then_some(port)?)
        }
    })
}

/// The chip's words about its coprocessor and its power controller.
fn notice(event: &Event) -> Option<Happened> {
    let (tick, port, value) = (event.tick, event.port, event.value);
    let time = format!("ap_tick={tick} t_abs={:.9}s", tick as f64 / HZ as f64);
    let mut ends = None;
    let line = match event.kind {
        ARISC_SERVICE => format!("ARISC_SERVICE {time} opcode={port:#04x} status={value}"),
        ARISC_OVERFLOW => format!("ARISC_OVERFLOW {time} queue={port} dropped={value:#x}"),
        GUEST_POWER => {
            let (command, value) = (value >> 8, value & 0xff);
            let (source, action) = match (command, value) {
                (0x31, _) => ("AXP", "reset"),
                (0x32, _) => ("AXP", "power-off"),
                (0x19, _) => ("ARISC", "fake-power-off"),
                (0x58, 0) => ("ARISC", "power-off"),
                (0x58, 1) => ("ARISC", "IR-wait"),
                (0x58, 2) => ("ARISC", "reset"),
                _ => (
                    "unknown",
                    if port == power::RESET {
                        "reset"
                    } else {
                        "power-off"
                    },
                ),
            };
            ends = Some(format!(
                "guest requested {action} via {source} at AP tick {tick}"
            ));
            format!("GUEST_POWER {time} source={source} command={command:#04x} value={value:#x} action={action} stopping")
        }
        _ => return None,
    };
    Some(Happened::Notice { line, ends })
}

impl Processor for R16 {
    fn point(&self, name: &str, kind: PointKind) -> Result<Point, Error> {
        match kind {
            PointKind::Pin => chip::point(name).filter(|&n| n < SUPPLY_POINTS).map(Point),
            PointKind::Pwm | PointKind::PwmPin => (name == "PH0").then_some(PH0_SHARE),
            PointKind::Serial => name
                .strip_prefix("UART")
                .and_then(|n| n.parse::<u32>().ok())
                .filter(|&n| n < UARTS)
                .map(|n| Point(UART + n)),
            PointKind::Circuit => chip::point(name)
                .filter(|n| (SUPPLY_POINTS..CIRCUIT_POINTS).contains(n))
                .or_else(|| counter(name).map(|point| point.0))
                .or_else(|| {
                    let part = name.strip_suffix(".field")?;
                    self.compasses
                        .iter()
                        .find(|c| c.name == part)
                        .map(|c| c.field.point)
                })
                .map(Point),
            PointKind::Analog => None,
        }
        .ok_or_else(|| Error::fault(format!("{name:?} is not a place for it on the R16")))
    }

    fn now(&self) -> u64 {
        self.base + AP_CLOCK.tick(self.core.status().ticks)
    }

    fn begin(&mut self, until: u64) -> Result<u64, Error> {
        let now = self.now();
        // A posted slice runs its code budget however short it is.
        self.idle = until <= now;
        if self.idle {
            return Ok(now);
        }
        let certain = self.core.status().may_sleep == 0;
        let ask = self.options.beside && !certain;
        let step = AP_CLOCK
            .cycles(until - self.base)
            .saturating_sub(self.core.status().ticks);
        let mut sets = [ShortValue::default(); QUANTUM_SETS];
        for (set, compass) in sets.iter_mut().zip(&self.compasses) {
            *set = compass.field;
        }
        self.core.begin(&QuantumRequest {
            step,
            wake_limit: self.options.end.unwrap_or(0),
            flags: (if ask { NOTIFY_DECISION } else { 0 })
                | (if self.trace { TRACE_BUS } else { 0 })
                | (if self.options.trace_reads {
                    TRACE_READS
                } else {
                    0
                }),
            set_count: self.compasses.len() as u32,
            sets,
            ..QuantumRequest::default()
        })?;
        let runs = certain || (ask && self.core.decision()? == Some(path::SLICE));
        Ok(if runs { until } else { now })
    }

    fn finish(&mut self, out: &mut Vec<Happened>) -> Result<u64, Error> {
        if std::mem::take(&mut self.idle) {
            self.slept = None;
            return Ok(self.now());
        }
        let reply = self.core.finish()?;
        self.slept = (reply.path == path::IDLE).then_some(reply.idle_jump);
        for at in 0..self.core.sent().len() {
            let event = self.core.sent()[at];
            out.extend(self.happened(event));
        }
        let cause: Vec<String> = [reply.run_error(), reply.fault()]
            .into_iter()
            .flatten()
            .collect();
        if !cause.is_empty() {
            return Err(Error::fault(format!(
                "{} PC={:08x}",
                cause.join(": "),
                reply.status.pc
            )));
        }
        Ok(self.now())
    }

    fn reset(&mut self, _cause: ResetCause) -> Result<(), Error> {
        let now = self.now();
        self.core.restart()?;
        (self.base, self.slept) = (now, None);
        self.driven.clear();
        Ok(())
    }

    fn set(&mut self, point: Point, value: Value) {
        if point == TRACE {
            self.trace = value == Value::Level(true);
        }
        let compass = self.compasses.iter_mut().find(|c| c.field.point == point.0);
        if let (Some(compass), Value::Numbers(field)) = (compass, value) {
            if let Ok(field) = <[f64; 3]>::try_from(field) {
                compass.field =
                    ShortValue::new(compass.field.point, &Value::Numbers(field.to_vec()));
            }
        }
    }

    fn get(&self, point: Point) -> Value {
        let count = |n: u64| Value::Numbers(vec![n as f64]);
        let status = self.core.status();
        match point {
            IRQS => count(status.counters.irq),
            SVCS => count(status.counters.exceptions[2]),
            EXECUTED => count(status.counters.executed),
            IDLE => count(status.idle),
            SLEPT => self.slept.map_or(Value::Open, count),
            TRACE => Value::Level(self.trace),
            Point(n) if n >= SENT && n < SENT + UARTS => {
                count(status.counters.uart_tx[(n - SENT) as usize])
            }
            PH0_SHARE => match self.core.value(PH0.0) {
                Value::Level(high) => Value::Share(f64::from(u8::from(high))),
                driven => driven,
            },
            PH0 | Point(SUPPLY_POINTS..CIRCUIT_POINTS) => self.core.value(point.0),
            _ if Self::uart(point).is_some() => self.core.value(point.0),
            _ => self.driven.get(&point.0).cloned().unwrap_or(Value::Open),
        }
    }

    fn send(&mut self, port: Point, byte: u8) -> Result<bool, Error> {
        let port = Self::uart(port).ok_or_else(|| Error::fault("not a serial port of the R16"))?;
        // The FIFO takes a byte whether or not the program listens yet.
        self.core.queue_rx(port, byte);
        Ok(true)
    }

    fn waiting(&self, port: Point) -> usize {
        let Some(port) = Self::uart(port) else {
            return 0;
        };
        let held = match self.core.value(WAITING_POINTS + port as u32) {
            Value::Numbers(count) => count.first().map_or(0, |&n| n as usize),
            _ => 0,
        };
        held + self.core.pending(port)
    }

    fn frame_ticks(&self, _port: Point) -> Option<u64> {
        None
    }

    fn registers(&self) -> Vec<(&'static str, u64)> {
        if self.core.ram().is_empty() {
            return Vec::new();
        }
        let status = self.core.status();
        vec![("pc", status.pc), ("cpsr", status.cpsr)]
    }

    fn read(&self, from: u64, bytes: usize) -> Result<Cow<'_, [u8]>, Error> {
        let ram = self.core.ram();
        from.checked_sub(RAM.into())
            .and_then(|at| usize::try_from(at).ok())
            .and_then(|at| ram.get(at..at.checked_add(bytes)?))
            .map(Cow::Borrowed)
            .ok_or_else(|| Error::fault(format!("no memory at {from:#x}+{bytes}")))
    }

    fn report(&self) -> HostCost {
        HostCost {
            describe: self.core.describe(),
            ..self.core.cost()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn board_notices_log_virtual_time_and_only_power_stops_the_run() {
        let mut lines = Vec::new();
        let mut said = |kind, port, value| {
            let event = Event::new(HZ / 2, kind, port, value);
            let Some(Happened::Notice { line, ends }) = notice(&event) else {
                panic!("no notice")
            };
            lines.push(line);
            ends
        };
        assert_eq!(said(ARISC_SERVICE, 0x53, 61), None);
        assert_eq!(said(ARISC_SERVICE, 0xff, 95), None);
        assert_eq!(said(ARISC_OVERFLOW, 5, 0x13200), None);
        for (port, value, source, action) in [
            (0x32, 0xc3, "AXP", "power-off"),
            (0x31, 0x43, "AXP", "reset"),
            (0x19, 0, "ARISC", "fake-power-off"),
            (0x58, 0, "ARISC", "power-off"),
            (0x58, 1, "ARISC", "IR-wait"),
            (0x58, 2, "ARISC", "reset"),
        ] {
            let asked = if (port, value) == (0x31, 0x43) || (port, value) == (0x58, 2) {
                power::RESET
            } else {
                power::OFF
            };
            assert_eq!(
                said(GUEST_POWER, asked, u32::from(port as u8) << 8 | value),
                Some(format!(
                    "guest requested {action} via {source} at AP tick 12000000"
                ))
            );
        }
        assert_eq!(
            lines[0],
            "ARISC_SERVICE ap_tick=12000000 t_abs=0.500000000s opcode=0x53 status=61"
        );
        assert_eq!(
            lines[1],
            "ARISC_SERVICE ap_tick=12000000 t_abs=0.500000000s opcode=0xff status=95"
        );
        assert_eq!(
            lines[2],
            "ARISC_OVERFLOW ap_tick=12000000 t_abs=0.500000000s queue=5 dropped=0x13200"
        );
        assert_eq!(lines[3], "GUEST_POWER ap_tick=12000000 t_abs=0.500000000s source=AXP command=0x32 value=0xc3 action=power-off stopping");
        assert_eq!(lines.len(), 9);
    }
}
