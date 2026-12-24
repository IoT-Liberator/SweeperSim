// SPDX-License-Identifier: Apache-2.0
//! The Allwinner R16 behind [`Processor`]: emulated in the worker process, or
//! stood in for by a firmware library that sees only the chip's peripherals.
//! It counts 24 MHz and runs a fixed budget of guest code per slice.
//!
//! Points: `UART0` to `UART2`, the pins `PB0` to `PH31`, `PH0` also as the
//! share of time it is high where PWM0 drives it, `pmic.dldo1` to
//! `pmic.dldo4` in volts and, of each compass it was opened
//! with, `NAME.field` in microtesla.

mod library;
mod worker;

pub(crate) use worker::{locate, IpcStats, WorkerConfig};

use super::{Happened, Point, PointKind, Processor, ResetCause, Value};
use crate::tick;
use std::borrow::Cow;
use std::path::Path;
use std::collections::BTreeMap;
use sweepersim_chip_allwinner_r16::{qmc, SUPPLY_POINTS};
use sweepersim_worker_link::circuit::Circuit;
use sweepersim_worker_link::proto::{
    path, BoardStatus, InitRequest, PointSet, QuantumReply, QuantumRequest, NOTIFY_DECISION, QUANTUM_SETS, TRACE_BUS,
    TRACE_READS,
};
use sweepersim_worker_link::ring::{ARISC_OVERFLOW, ARISC_SERVICE, BUS_READ, GUEST_POWER, PIN, TWI_ACK, UART_TX};
use sweepersim_worker_link::Event;

pub(crate) const HZ: u64 = 24_000_000;
const CLOCK: tick::Clock = tick::Clock::new(HZ);
const RAM: u32 = 0x4000_0000;
/// Kernel virtual address of the first RAM byte.
const LOWMEM: u32 = 0xc000_0000;
const WFI: [u8; 4] = [0x03, 0xf0, 0x20, 0xe3];

/// Serial ports have no number on the chip's board; their points are these.
const UART: u32 = 0x1000;
const UARTS: u32 = 3;
const PH0: Point = Point(7 * 32);

/// What runs the chip's program.
trait Core {
    /// The number of a part's point.
    fn point(&mut self, name: &str) -> Result<u32, String>;
    fn status(&self) -> &BoardStatus;
    fn ram(&self) -> &[u8];
    /// What left the chip during the last slice, in order.
    fn sent(&self) -> &[Event];
    fn waiting(&self, port: usize) -> usize;
    fn queue_rx(&mut self, port: usize, byte: u8);
    fn begin(&mut self, request: &QuantumRequest) -> Result<(), String>;
    /// Slice or sleep, for a request with [`NOTIFY_DECISION`].
    fn decision(&mut self) -> Result<Option<u32>, String>;
    fn finish(&mut self) -> Result<QuantumReply, String>;
    fn restart(&mut self) -> Result<(), String>;
    fn cost(&self) -> IpcStats;
    fn describe(&self) -> String;
}

/// What a run reports about the chip that runs Linux, beside driving it.
pub(crate) trait LinuxChip: Processor {
    /// Counters of the emulation, as of the last slice.
    fn counters(&self) -> &BoardStatus;
    /// The ticks of its own clock that the last slice skipped, if the chip
    /// spent it asleep.
    fn slept(&self) -> Option<u64>;
    fn cost(&self) -> IpcStats;
    fn describe(&self) -> String;
    /// Report bus activity from the next slice on.
    fn trace(&mut self, on: bool);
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
    field: PointSet,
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
    fn new(mut core: Box<dyn Core>, options: Options, circuits: &[Circuit]) -> Result<Self, String> {
        let compasses = circuits
            .iter()
            .filter(|circuit| circuit.part == "qmc")
            .map(|circuit| {
                let part = qmc::Compass::read(circuit)?;
                let point = core.point(&format!("{}.field", circuit.name))?;
                let field = PointSet::new(point, [0.0; 3]);
                Ok(Wired { name: circuit.name.clone(), bus: part.bus, address: part.address, field })
            })
            .collect::<Result<_, String>>()?;
        Ok(Self { core, options, trace: false, compasses, driven: BTreeMap::new(), base: 0, slept: None, idle: false })
    }

    /// The emulated chip, booting what `loads` puts into its RAM as `init`
    /// says, with `circuits` on its board.
    pub(crate) fn emulated(
        worker: &WorkerConfig, loads: Vec<(usize, Vec<u8>)>, mut init: InitRequest, circuits: &[Circuit], options: Options,
    ) -> Result<Self, String> {
        if circuits.len() > QUANTUM_SETS {
            return Err(format!("the R16 board takes at most {QUANTUM_SETS} circuits"));
        }
        let mut board: String = circuits.iter().map(|circuit| format!("{circuit}\n")).collect();
        if let Some(image) = &worker.flash {
            let image = image.to_str().filter(|path| !path.contains('\n'));
            board += &format!("flash {}\n", image.ok_or("the flash image's path is not one line of text")?);
        }
        if !init.board.set(&board) {
            return Err("the board's description does not fit the worker's command".into());
        }
        let soc = worker::Soc::boot(worker, loads, init)?;
        Self::new(Box::new(soc), options, circuits)
    }

    /// The firmware library at `path` in the chip's place.
    pub(crate) fn library(path: &Path, circuits: &[Circuit], options: Options) -> Result<Self, String> {
        // SAFETY: the user names this library as the processor to run.
        let library = unsafe { library::Library::load(path, circuits)? };
        Self::new(Box::new(library), options, circuits)
    }

    /// A bare program at the start of RAM, entered in supervisor mode.
    #[cfg(test)]
    pub(crate) fn program(
        worker: std::path::PathBuf, unicorn_lib: std::path::PathBuf, shim_dir: std::path::PathBuf, program: Vec<u8>,
    ) -> Result<Self, String> {
        let config = WorkerConfig {
            program: worker,
            unicorn_lib,
            shim_dir,
            sid_file: None,
            flash: None,
        };
        let init = InitRequest { cpsr: 0x1d3, pc: RAM, ..InitRequest::default() };
        Self::emulated(&config, vec![(0, program)], init, &[], Options::default())
    }

    fn uart(port: Point) -> Option<usize> {
        port.0.checked_sub(UART).filter(|&n| n < UARTS).map(|n| n as usize)
    }

    /// The guest PC sits right after a `WFI` (in the kernel's linear map).
    /// Only then may the next slice be a sleep.
    fn after_wfi(&self) -> bool {
        let pc = self.core.status().pc;
        (LOWMEM + 4..LOWMEM + 0x80_0000).contains(&pc)
            && self.core.ram().get((pc - LOWMEM - 4) as usize..(pc - LOWMEM) as usize) == Some(WFI.as_slice())
    }

    /// One event of the ring as the chip's caller sees it.
    fn happened(&mut self, event: Event) -> Option<Happened> {
        let at = self.base + CLOCK.tick(event.tick);
        Some(match event.kind {
            UART_TX => Happened::Byte { at, port: Point(UART + u32::from(event.port)), byte: event.value as u8 },
            PIN => {
                let value = event.pin_value()?;
                self.driven.insert(event.value, value.clone());
                Happened::Pin { at, pin: Point(event.value), value }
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
            TWI_ACK => Happened::BusState { at, bus: event.data[0], status: event.port, byte: event.value as u8 },
            ARISC_SERVICE | ARISC_OVERFLOW | GUEST_POWER => return notice(&event),
            _ => return None,
        })
    }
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
            let (source, action) = match (port, value) {
                (0x31, _) => ("AXP", "reset"),
                (0x32, _) => ("AXP", "power-off"),
                (0x19, _) => ("ARISC", "fake-power-off"),
                (0x58, 0) => ("ARISC", "power-off"),
                (0x58, 1) => ("ARISC", "IR-wait"),
                (0x58, 2) => ("ARISC", "reset"),
                _ => ("unknown", "power-transition"),
            };
            ends = Some(format!("guest requested {action} via {source} at AP tick {tick}"));
            format!("GUEST_POWER {time} source={source} command={port:#04x} value={value:#x} action={action} stopping")
        }
        _ => return None,
    };
    Some(Happened::Notice { line, ends })
}

impl Processor for R16 {
    fn point(&self, name: &str, kind: PointKind) -> Result<Point, String> {
        match kind {
            PointKind::Pin => sweepersim_chip_allwinner_r16::point(name)
                .filter(|&n| n < SUPPLY_POINTS)
                .map(Point),
            PointKind::Pwm | PointKind::PwmPin => (name == "PH0").then_some(PH0),
            PointKind::Serial => name
                .strip_prefix("UART")
                .and_then(|n| n.parse::<u32>().ok())
                .filter(|&n| n < UARTS)
                .map(|n| Point(UART + n)),
            PointKind::Circuit => sweepersim_chip_allwinner_r16::point(name)
                .filter(|&n| n >= SUPPLY_POINTS)
                .or_else(|| {
                    let part = name.strip_suffix(".field")?;
                    self.compasses.iter().find(|c| c.name == part).map(|c| c.field.point)
                })
                .map(Point),
            PointKind::Analog => None,
        }
        .ok_or_else(|| format!("{name:?} is not a place for it on the R16"))
    }

    fn now(&self) -> u64 {
        self.base + CLOCK.tick(self.core.status().ticks)
    }

    fn begin(&mut self, until: u64) -> Result<u64, String> {
        let now = self.now();
        // A posted slice runs its code budget however short it is.
        self.idle = until <= now;
        if self.idle {
            return Ok(now);
        }
        let certain = !self.after_wfi();
        let ask = self.options.beside && !certain;
        let step = CLOCK.cycles(until - self.base).saturating_sub(self.core.status().ticks);
        let mut sets = [PointSet::default(); QUANTUM_SETS];
        for (set, compass) in sets.iter_mut().zip(&self.compasses) {
            *set = compass.field;
        }
        self.core.begin(&QuantumRequest {
            step,
            wake_limit: self.options.end.unwrap_or(u64::MAX),
            flags: (if ask { NOTIFY_DECISION } else { 0 })
                | (if self.trace { TRACE_BUS } else { 0 })
                | (if self.options.trace_reads { TRACE_READS } else { 0 }),
            set_count: self.compasses.len() as u32,
            sets,
        })?;
        let runs = certain || (ask && self.core.decision()? == Some(path::SLICE));
        Ok(if runs { until } else { now })
    }

    fn finish(&mut self, out: &mut Vec<Happened>) -> Result<u64, String> {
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
        let cause: Vec<String> = [reply.run_error(), reply.fault()].into_iter().flatten().collect();
        if !cause.is_empty() {
            return Err(format!("{} PC={:08x}", cause.join(": "), reply.status.pc));
        }
        Ok(self.now())
    }

    fn reset(&mut self, _cause: ResetCause) -> Result<(), String> {
        let now = self.now();
        self.core.restart()?;
        (self.base, self.slept) = (now, None);
        self.driven.clear();
        Ok(())
    }

    fn set(&mut self, point: Point, value: Value) {
        let compass = self.compasses.iter_mut().find(|c| c.field.point == point.0);
        if let (Some(compass), Value::Numbers(field)) = (compass, value) {
            if let Ok(field) = <[f64; 3]>::try_from(field) {
                compass.field = PointSet::new(compass.field.point, field);
            }
        }
    }

    fn get(&self, point: Point) -> Value {
        let status = self.core.status();
        match point {
            PH0 if status.pwm0_high().is_some() => status.pwm0_high().map_or(Value::Open, Value::Share),
            Point(n) if (SUPPLY_POINTS..SUPPLY_POINTS + 4).contains(&n) => {
                Value::Numbers(vec![f64::from(status.supplies_mv[(n - SUPPLY_POINTS) as usize]) / 1000.0])
            }
            _ => match Self::uart(point) {
                Some(port) => Value::Level(status.ier[port] & 1 != 0),
                None => self.driven.get(&point.0).cloned().unwrap_or(Value::Open),
            },
        }
    }

    fn send(&mut self, port: Point, byte: u8) -> Result<bool, String> {
        let port = Self::uart(port).ok_or("not a serial port of the R16")?;
        // The FIFO takes a byte whether or not the program listens yet.
        self.core.queue_rx(port, byte);
        Ok(true)
    }

    fn waiting(&self, port: Point) -> usize {
        Self::uart(port).map_or(0, |port| self.core.waiting(port))
    }

    fn frame_ticks(&self, _port: Point) -> Option<u64> {
        None
    }

    fn registers(&self) -> Vec<(&'static str, u64)> {
        if self.core.ram().is_empty() {
            return Vec::new();
        }
        let status = self.core.status();
        vec![("pc", status.pc.into()), ("cpsr", status.cpsr.into())]
    }

    fn read(&self, from: u64, bytes: usize) -> Result<Cow<'_, [u8]>, String> {
        let ram = self.core.ram();
        from.checked_sub(RAM.into())
            .and_then(|at| usize::try_from(at).ok())
            .and_then(|at| ram.get(at..at.checked_add(bytes)?))
            .map(Cow::Borrowed)
            .ok_or_else(|| format!("no memory at {from:#x}+{bytes}"))
    }
}

impl LinuxChip for R16 {
    fn counters(&self) -> &BoardStatus {
        self.core.status()
    }

    fn slept(&self) -> Option<u64> {
        self.slept
    }

    fn cost(&self) -> IpcStats {
        self.core.cost()
    }

    fn describe(&self) -> String {
        self.core.describe()
    }

    fn trace(&mut self, on: bool) {
        self.trace = on;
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
            let Some(Happened::Notice { line, ends }) = notice(&event) else { panic!("no notice") };
            lines.push(line);
            ends
        };
        assert_eq!(said(ARISC_SERVICE, 0x53, 61), None);
        assert_eq!(said(ARISC_SERVICE, 0xff, 95), None);
        assert_eq!(said(ARISC_OVERFLOW, 5, 0x13200), None);
        for (port, value, source, action) in [
            (0x32, 0xc3, "AXP", "power-off"), (0x31, 0x43, "AXP", "reset"),
            (0x19, 0, "ARISC", "fake-power-off"), (0x58, 0, "ARISC", "power-off"),
            (0x58, 1, "ARISC", "IR-wait"), (0x58, 2, "ARISC", "reset"),
        ] {
            assert_eq!(said(GUEST_POWER, port, value),
                Some(format!("guest requested {action} via {source} at AP tick 12000000")));
        }
        assert_eq!(lines[0], "ARISC_SERVICE ap_tick=12000000 t_abs=0.500000000s opcode=0x53 status=61");
        assert_eq!(lines[1], "ARISC_SERVICE ap_tick=12000000 t_abs=0.500000000s opcode=0xff status=95");
        assert_eq!(lines[2], "ARISC_OVERFLOW ap_tick=12000000 t_abs=0.500000000s queue=5 dropped=0x13200");
        assert_eq!(lines[3], "GUEST_POWER ap_tick=12000000 t_abs=0.500000000s source=AXP command=0x32 value=0xc3 action=power-off stopping");
        assert_eq!(lines.len(), 9);
    }
}
