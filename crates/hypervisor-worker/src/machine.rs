// SPDX-License-Identifier: Apache-2.0
//! The virtualised board over any [`Vcpu`]: RAM, a GICv2, the guest's virtual
//! timer, the PSCI calls that end a run, further devices on a [`Bus`], and the
//! run loop that keeps the guest's counter as the only clock. The [`Map`] says
//! where these sit; the simulator's own board also has a PL011.

use crate::devices::Pl011;
use std::sync::atomic::{AtomicBool, Ordering::SeqCst};
use std::sync::Arc;
use sweepersim_chip_allwinner_r16::Gic;
use sweepersim_cpu::vcpu::{Access, Exit, Kick, Reg, Vcpu};
use sweepersim_cpu::{Bus, CpuBackend, Limit};
use sweepersim_worker_link::shm::Mapping;

pub const RAM_BASE: u64 = 0x4000_0000;
/// Distributor at +0, CPU interface at +0x1000.
pub const GIC_BASE: u64 = 0x0800_0000;
const GIC_SIZE: u64 = 0x3000;
pub const UART_BASE: u64 = 0x0900_0000;
pub const UART_SPI: u32 = 1;
const UART_IRQ: usize = 32 + UART_SPI as usize;
const FIRST_SHARED: usize = 32;

/// Where the machine's own parts are in guest physical memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Map {
    pub ram: u64,
    /// Distributor at +0, CPU interface at +0x1000.
    pub gic: u64,
    pub pl011: Option<u64>,
}

/// The simulator's own board, the one [`crate::fdt`] describes.
pub const VIRT: Map = Map {
    ram: RAM_BASE,
    gic: GIC_BASE,
    pl011: Some(UART_BASE),
};
/// PPI 11, the virtual timer.
const TIMER_IRQ: usize = 27;
const SPURIOUS: usize = 1023;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// The counter reached the deadline.
    Deadline,
    /// The deadline was reached with the guest waiting for an interrupt.
    Idle,
    /// Another thread asked for the CPU back.
    Stopped,
    PowerOff,
    Reset,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    pub mmio: u64,
    pub wfi: u64,
    pub timer_exits: u64,
    pub calls: u64,
    pub interrupted: u64,
    /// Counter ticks skipped while the guest waited.
    pub idle_ticks: u64,
}

/// Asks a running [`Machine`] to return, from any thread: a pause.
#[derive(Clone)]
pub struct Stopper {
    flag: Arc<AtomicBool>,
    kick: Arc<dyn Kick>,
}

impl Stopper {
    pub fn stop(&self) {
        self.flag.store(true, SeqCst);
        self.kick.kick();
    }
}

enum Ram {
    Own(Mapping),
    /// A region someone else mapped (the simulator's shared memory).
    Shared(*mut u8, usize),
}

pub struct Machine<V: Vcpu> {
    // Declared first: the guest goes before the memory it was given.
    pub cpu: V,
    map: Map,
    ram: Ram,
    pub uart: Pl011,
    gic: Gic,
    extra: Option<Box<dyn Bus>>,
    halted: bool,
    stop: Arc<AtomicBool>,
    pub stats: Stats,
}

impl<V: Vcpu> Machine<V> {
    /// The simulator's own board, with RAM of its own.
    pub fn new(cpu: V, ram_size: usize) -> Result<Self, String> {
        Self::with_map(cpu, ram_size, VIRT)
    }

    /// A board laid out as `layout`, with RAM of its own.
    pub fn with_map(cpu: V, ram_size: usize, layout: Map) -> Result<Self, String> {
        let map = Mapping::anonymous(ram_size).map_err(|e| format!("allocate guest RAM: {e}"))?;
        let (host, len) = (map.as_ptr(), map.len());
        // SAFETY: the mapping lives in the machine, after the vCPU.
        unsafe { Self::build(cpu, layout, Ram::Own(map), host, len) }
    }

    /// Over memory the caller owns.
    ///
    /// # Safety
    /// `host` must stay valid for `len` bytes until the machine is dropped,
    /// and be written by others only while the machine is not running.
    pub unsafe fn over(cpu: V, host: *mut u8, len: usize) -> Result<Self, String> {
        unsafe { Self::build(cpu, VIRT, Ram::Shared(host, len), host, len) }
    }

    unsafe fn build(
        mut cpu: V,
        map: Map,
        ram: Ram,
        host: *mut u8,
        len: usize,
    ) -> Result<Self, String> {
        unsafe { cpu.map(map.ram, host, len)? };
        Ok(Self {
            cpu,
            map,
            ram,
            uart: Pl011::default(),
            gic: Gic::default(),
            extra: None,
            halted: false,
            stop: Arc::new(AtomicBool::new(false)),
            stats: Stats::default(),
        })
    }

    /// Devices beyond the machine's own.
    pub fn attach(&mut self, bus: Box<dyn Bus>) {
        self.extra = Some(bus);
    }

    pub fn ram(&mut self) -> &mut [u8] {
        let (host, len) = match &self.ram {
            Ram::Own(map) => (map.as_ptr(), map.len()),
            Ram::Shared(host, len) => (*host, *len),
        };
        // SAFETY: the guest runs only inside `run`, which takes `&mut self`.
        unsafe { std::slice::from_raw_parts_mut(host, len) }
    }

    /// Copy into guest physical memory.
    pub fn load(&mut self, address: u64, bytes: &[u8]) -> Result<(), String> {
        let base = self.map.ram;
        let ram = self.ram();
        let at = address
            .checked_sub(base)
            .and_then(|a| usize::try_from(a).ok());
        match at.and_then(|at| ram.get_mut(at..at.checked_add(bytes.len())?)) {
            Some(room) => {
                room.copy_from_slice(bytes);
                Ok(())
            }
            None => Err(format!(
                "{} bytes at {address:#x} do not fit in RAM",
                bytes.len()
            )),
        }
    }

    pub fn stopper(&self) -> Stopper {
        Stopper {
            flag: self.stop.clone(),
            kick: self.cpu.kicker(),
        }
    }

    pub fn now(&self) -> u64 {
        self.cpu.counter()
    }

    pub fn hz(&self) -> u64 {
        self.cpu.counter_hz()
    }

    /// Let the further devices reach RAM.
    fn transfer(&mut self) {
        if let Some(mut bus) = self.extra.take() {
            bus.transfer(self.map.ram, self.ram());
            self.extra = Some(bus);
        }
    }

    /// Recompute the interrupt lines. Returns the timer's compare value and
    /// whether the controller has something for the CPU.
    fn lines(&mut self) -> Result<(Option<u64>, bool), String> {
        let timer = self.cpu.timer()?;
        self.gic
            .line(TIMER_IRQ, timer.is_some_and(|at| self.cpu.counter() >= at));
        let mut extra = false;
        if let Some(bus) = self.extra.as_mut() {
            bus.advance(self.cpu.counter());
        }
        self.transfer();
        if let Some(bus) = self.extra.as_mut() {
            extra = bus.irq();
            let gic = &mut self.gic;
            bus.shared_lines(&mut |spi, level| gic.line(FIRST_SHARED + spi as usize, level));
        }
        if self.map.pl011.is_some() {
            self.gic.line(UART_IRQ, self.uart.irq() || extra);
        }
        Ok((timer, self.gic.best() != SPURIOUS))
    }

    fn device(&mut self, address: u64, size: u8, access: Access) -> Result<(), String> {
        let now = self.cpu.counter();
        let within = |base: u64, size: u64| (base..base + size).contains(&address);
        let value = if within(self.map.gic, GIC_SIZE) {
            let offset = (address - self.map.gic) as u32;
            match access {
                Access::Read => u64::from(self.gic.read(offset)),
                Access::Write(value) => {
                    self.gic.write(offset, value as u32);
                    0
                }
            }
        } else if let Some(base) = self.map.pl011.filter(|&base| within(base, 0x1000)) {
            match access {
                Access::Read => self.uart.read(address - base),
                Access::Write(value) => {
                    self.uart.write(address - base, value, now);
                    0
                }
            }
        } else {
            let pc = self.cpu.reg(Reg::Pc)?;
            let unmapped =
                || format!("unmapped access at {address:#x}, size {size}, next pc {pc:#x}");
            let bus = self.extra.as_mut().ok_or_else(unmapped)?;
            match access {
                Access::Read => bus.read(address, size, now).ok_or_else(unmapped)?,
                Access::Write(value) => {
                    if !bus.write(address, size, value, now) {
                        return Err(unmapped());
                    }
                    0
                }
            }
        };
        self.transfer();
        if access == Access::Read {
            self.cpu.complete_read(value)?;
        }
        Ok(())
    }

    /// PSCI, the subset a single-CPU Linux uses.
    fn call(&mut self) -> Result<Option<Stop>, String> {
        const NOT_SUPPORTED: u64 = u64::MAX;
        let result = match self.cpu.reg(Reg::X(0))? as u32 {
            0x8400_0000 => 0x0001_0001, // PSCI_VERSION 1.1
            0x8400_0006 => 2,           // MIGRATE_INFO_TYPE: no trusted OS
            0x8400_0008 => return Ok(Some(Stop::PowerOff)),
            0x8400_0009 => return Ok(Some(Stop::Reset)),
            _ => NOT_SUPPORTED,
        };
        self.cpu.set_reg(Reg::X(0), result)?;
        Ok(None)
    }

    /// Run until the guest counter reaches `deadline`, the guest ends, or a
    /// [`Stopper`] is used. `Err` is a guest the machine cannot carry on.
    pub fn run_until(&mut self, deadline: u64) -> Result<Stop, String> {
        loop {
            if self.stop.swap(false, SeqCst) {
                return Ok(Stop::Stopped);
            }
            let (timer, pending) = self.lines()?;
            let now = self.cpu.counter();
            if now >= deadline {
                return Ok(if self.halted && !pending {
                    Stop::Idle
                } else {
                    Stop::Deadline
                });
            }
            // The guest is not left running past a device's own next change.
            let device = self.extra.as_ref().and_then(|bus| bus.next_event());
            let until = device.map_or(deadline, |at| at.min(deadline));
            if self.halted && !pending {
                // Nothing to run: jump to whatever can happen next. An input
                // can only arrive between calls.
                let next = timer.map_or(until, |at| at.min(until)).max(now);
                if next == u64::MAX {
                    return Err("the guest waits for an interrupt that nothing will raise".into());
                }
                self.stats.idle_ticks += next - now;
                self.cpu.set_counter(next);
                continue;
            }
            self.halted = false;
            self.cpu.set_irq(pending)?;
            match self.cpu.run(until)? {
                Exit::Mmio {
                    address,
                    size,
                    access,
                } => {
                    self.stats.mmio += 1;
                    self.device(address, size, access)?;
                }
                Exit::Wfi => {
                    self.stats.wfi += 1;
                    self.halted = true;
                }
                Exit::Timer => self.stats.timer_exits += 1,
                Exit::End { reset } => return Ok(if reset { Stop::Reset } else { Stop::PowerOff }),
                Exit::Call => {
                    self.stats.calls += 1;
                    if let Some(stop) = self.call()? {
                        return Ok(stop);
                    }
                }
                Exit::Interrupted => self.stats.interrupted += 1,
                Exit::Fault(why) => return Err(why),
            }
        }
    }

    pub fn run_for(&mut self, ticks: u64) -> Result<Stop, String> {
        self.run_until(self.now().saturating_add(ticks))
    }
}

impl<V: Vcpu> CpuBackend for Machine<V> {
    type Reg = Reg;

    fn reg(&self, reg: Reg) -> Result<u64, String> {
        self.cpu.reg(reg)
    }

    fn set_reg(&mut self, reg: Reg, value: u64) -> Result<(), String> {
        self.cpu.set_reg(reg, value)
    }

    fn ticks(&self) -> u64 {
        self.cpu.counter()
    }

    fn set_ticks(&mut self, ticks: u64) {
        self.cpu.set_counter(ticks);
    }

    fn run(&mut self, limit: Limit) -> Result<(), String> {
        match limit {
            Limit::Deadline(at) => self.run_until(at).map(drop),
            Limit::CodeBytes(_) => {
                Err("a virtualised CPU counts no code: give it a deadline".into())
            }
        }
    }

    fn code_left(&self) -> i64 {
        0
    }

    /// The machine's controller drives the CPU's IRQ input by itself.
    fn interrupt(&mut self) -> Result<bool, String> {
        Ok(true)
    }
}
