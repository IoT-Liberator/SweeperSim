// SPDX-License-Identifier: Apache-2.0
//! The virtualised board over any [`Vcpu`]: RAM, a GICv2, the guest's virtual
//! timer, the PSCI calls that end a run, further devices on a [`Bus`], and the
//! run loop that keeps the guest's counter as the only clock. The [`Map`] says
//! where these sit; the simulator's own board also has a PL011.
//!
//! With one CPU the counter stands while the host serves the guest. With
//! several ([`Machine::set_cpus`]) each runs on its own thread, the counter
//! runs while the machine does, and what they ask of the devices is served one
//! access at a time.

use sweepersim_error::{Context, Error};
mod run;
mod shared;

use crate::pl011::Pl011;
use run::{drive, Thread};
use shared::{CpuState, Devices, Shared};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::SeqCst};
use std::sync::{Arc, Condvar, Mutex};
use sweepersim_cpu::vcpu::{Kick, Reg, Vcpu};
use sweepersim_cpu::{Bus, CpuBackend, Limit};
use sweepersim_gic::Gic;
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
    /// Times what the CPUs share was locked.
    pub locks: u64,
    /// Counter ticks skipped while the guest waited.
    pub idle_ticks: u64,
}

/// Asks a running [`Machine`] to return, from any thread: a pause.
#[derive(Clone)]
pub struct Stopper {
    shared: Arc<Shared>,
    kick: Arc<dyn Kick>,
}

impl Stopper {
    pub fn stop(&self) {
        self.shared.stop.store(true, SeqCst);
        self.kick.kick();
        let _held = self.shared.lock();
        self.shared.wake.notify_all();
    }
}

enum Ram {
    Own(Mapping),
    /// A region someone else mapped (the simulator's shared memory).
    Shared(*mut u8, usize),
}

pub struct Machine<V: Vcpu> {
    // Declared first: the CPUs go before the VM and the memory it was given.
    others: Vec<Thread>,
    pub cpu: V,
    map: Map,
    ram: Ram,
    /// The PL011. Its queues are the caller's between runs.
    pub uart: Pl011,
    shared: Arc<Shared>,
    /// The counter between runs, where CPUs share one that would run on.
    paused: Option<u64>,
    pub stats: Stats,
}

impl<V: Vcpu> Machine<V> {
    /// The simulator's own board, with RAM of its own.
    pub fn new(cpu: V, ram_size: usize) -> Result<Self, Error> {
        Self::with_map(cpu, ram_size, VIRT)
    }

    /// A board laid out as `layout`, with RAM of its own.
    pub fn with_map(cpu: V, ram_size: usize, layout: Map) -> Result<Self, Error> {
        let map = Mapping::anonymous(ram_size).context("allocate guest RAM")?;
        let (host, len) = (map.as_ptr(), map.len());
        // SAFETY: the mapping lives in the machine, after the vCPU.
        unsafe { Self::build(cpu, layout, Ram::Own(map), host, len) }
    }

    /// Over memory the caller owns.
    ///
    /// # Safety
    /// `host` must stay valid for `len` bytes until the machine is dropped,
    /// and be written by others only while the machine is not running.
    pub unsafe fn over(cpu: V, host: *mut u8, len: usize) -> Result<Self, Error> {
        // SAFETY: the caller's promises are those `build` asks for.
        unsafe { Self::over_map(cpu, host, len, VIRT) }
    }

    /// A board laid out as `layout`, over memory the caller owns.
    ///
    /// # Safety
    /// As for [`Machine::over`].
    pub unsafe fn over_map(cpu: V, host: *mut u8, len: usize, layout: Map) -> Result<Self, Error> {
        // SAFETY: the caller's promises are those `build` asks for.
        unsafe { Self::build(cpu, layout, Ram::Shared(host, len), host, len) }
    }

    /// # Safety
    /// `host` is `len` bytes, the memory of `ram`, valid until the machine is dropped.
    unsafe fn build(
        mut cpu: V,
        map: Map,
        ram: Ram,
        host: *mut u8,
        len: usize,
    ) -> Result<Self, Error> {
        // SAFETY: the memory outlives the vCPU: the machine drops `cpu` before `ram`, or its caller
        // keeps it.
        unsafe { cpu.map(map.ram, host, len)? };
        let first = CpuState {
            on: true,
            kick: Some(cpu.kicker()),
            ..CpuState::default()
        };
        let devices = Devices {
            map,
            ram: (host, len),
            uart: Pl011::default(),
            gic: Gic::default(),
            extra: None,
            now: 0,
            cpus: vec![first],
            stats: Stats::default(),
            end: None,
        };
        Ok(Self {
            others: Vec::new(),
            cpu,
            map,
            ram,
            uart: Pl011::default(),
            shared: Arc::new(Shared {
                devices: Mutex::new(devices),
                wake: Condvar::new(),
                stop: AtomicBool::new(false),
            }),
            paused: None,
            stats: Stats::default(),
        })
    }

    /// Give the guest `count` CPUs, 1 to 8, before it first runs. All but the
    /// first wait to be started through PSCI.
    pub fn set_cpus(&mut self, count: usize) -> Result<(), Error>
    where
        V: 'static,
    {
        if !(1..=8).contains(&count) || !self.others.is_empty() {
            return Err(Error::fault(format!(
                "a machine is given 1 to 8 CPUs once, not {count}"
            )));
        }
        if count == 1 {
            return Ok(());
        }
        let offset = Arc::new(AtomicU64::new(0));
        let paused = self.cpu.counter();
        for index in 1..count {
            let make = self.cpu.sibling(index as u32, offset.clone())?;
            let (thread, kick) = Thread::new(self.shared.clone(), index, make)?;
            self.others.push(thread);
            self.shared.lock().cpus.push(CpuState {
                kick: Some(kick),
                ..CpuState::default()
            });
        }
        self.shared.lock().gic = Gic::for_cpus(count);
        self.paused = Some(paused);
        Ok(())
    }

    pub fn cpus(&self) -> usize {
        1 + self.others.len()
    }

    /// Devices beyond the machine's own.
    pub fn attach(&mut self, bus: Box<dyn Bus + Send>) {
        self.shared.lock().extra = Some(bus);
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
    pub fn load(&mut self, address: u64, bytes: &[u8]) -> Result<(), Error> {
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
            None => Err(Error::fault(format!(
                "{} bytes at {address:#x} do not fit in RAM",
                bytes.len()
            ))),
        }
    }

    pub fn stopper(&self) -> Stopper {
        Stopper {
            shared: self.shared.clone(),
            kick: self.cpu.kicker(),
        }
    }

    pub fn now(&self) -> u64 {
        self.paused.unwrap_or_else(|| self.cpu.counter())
    }

    pub fn hz(&self) -> u64 {
        self.cpu.counter_hz()
    }

    /// Run until the guest counter reaches `deadline`, the guest ends, or a
    /// [`Stopper`] is used. `Err` is a guest the machine cannot carry on.
    pub fn run_until(&mut self, deadline: u64) -> Result<Stop, Error> {
        if let Some(at) = self.paused {
            self.cpu.set_counter(at);
        }
        {
            let mut devices = self.shared.lock();
            devices.end = None;
            std::mem::swap(&mut devices.uart, &mut self.uart);
        }
        for other in &self.others {
            let _ = other.runs.as_ref().map(|runs| runs.send(deadline));
        }
        drive(&self.shared, &mut self.cpu, 0, deadline);
        let mut lost = false;
        for other in &self.others {
            lost |= other.done.recv().is_err();
        }
        if self.paused.is_some() {
            self.paused = Some(self.cpu.counter());
        }
        let mut devices = self.shared.lock();
        std::mem::swap(&mut devices.uart, &mut self.uart);
        self.stats = devices.stats;
        if lost {
            return Err(Error::fault("a CPU's thread ended"));
        }
        if let Some(end) = devices.end.take() {
            return end;
        }
        let waits = |(n, cpu): (usize, &CpuState)| !cpu.on || cpu.halted && !devices.pending(n);
        Ok(if devices.cpus.iter().enumerate().all(waits) {
            Stop::Idle
        } else {
            Stop::Deadline
        })
    }

    pub fn run_for(&mut self, ticks: u64) -> Result<Stop, Error> {
        self.run_until(self.now().saturating_add(ticks))
    }
}

impl<V: Vcpu> CpuBackend for Machine<V> {
    type Reg = Reg;

    fn reg(&self, reg: Reg) -> Result<u64, Error> {
        self.cpu.reg(reg)
    }

    fn set_reg(&mut self, reg: Reg, value: u64) -> Result<(), Error> {
        self.cpu.set_reg(reg, value)
    }

    fn ticks(&self) -> u64 {
        self.now()
    }

    fn set_ticks(&mut self, ticks: u64) {
        self.cpu.set_counter(ticks);
        self.paused = self.paused.map(|_| ticks);
    }

    fn run(&mut self, limit: Limit) -> Result<(), Error> {
        match limit {
            Limit::Deadline(at) => self.run_until(at).map(drop),
            Limit::CodeBytes(_) => Err(Error::fault(
                "a virtualised CPU counts no code: give it a deadline",
            )),
        }
    }

    fn code_left(&self) -> i64 {
        0
    }

    /// The machine's controller drives the CPU's IRQ input by itself.
    fn interrupt(&mut self) -> Result<bool, Error> {
        Ok(true)
    }
}
