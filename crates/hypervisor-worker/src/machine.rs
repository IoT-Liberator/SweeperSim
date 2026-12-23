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

use crate::devices::Pl011;
use crate::linux;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::SeqCst};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use std::thread::JoinHandle;
use std::time::Duration;
use sweepersim_chip_allwinner_r16::Gic;
use sweepersim_cpu::vcpu::{Access, Exit, Kick, Reg, Sibling, Vcpu};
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

/// What the machine knows of one CPU while another is being served.
#[derive(Default)]
struct CpuState {
    /// Started: the first from the outset, the others by the guest.
    on: bool,
    /// Where a CPU the guest has just started begins, and its argument.
    start: Option<(u64, u64)>,
    halted: bool,
    /// Halted and waiting for the others or for its time.
    asleep: bool,
    /// The compare value of its timer, as it was when it fell asleep.
    timer: Option<u64>,
    in_guest: bool,
    /// It entered the guest with its IRQ input raised.
    offered: bool,
    kick: Option<Arc<dyn Kick>>,
}

/// Everything the CPUs share. One of them at a time has it.
struct Devices {
    map: Map,
    /// Guest RAM, for the devices that master the bus.
    ram: (*mut u8, usize),
    uart: Pl011,
    gic: Gic,
    extra: Option<Box<dyn Bus + Send>>,
    /// The latest counter value the devices have seen: theirs never goes back.
    now: u64,
    cpus: Vec<CpuState>,
    stats: Stats,
    /// Why the guest ended this run.
    end: Option<Result<Stop, String>>,
}

// SAFETY: the RAM the pointer names lives as long as the machine, whose CPU
// threads end before it.
unsafe impl Send for Devices {}

struct Shared {
    devices: Mutex<Devices>,
    /// Sleeping CPUs wait here.
    wake: Condvar,
    stop: AtomicBool,
}

impl Shared {
    fn lock(&self) -> MutexGuard<'_, Devices> {
        self.devices.lock().unwrap_or_else(|e| e.into_inner())
    }
}

impl Devices {
    /// Let the further devices reach RAM.
    fn transfer(&mut self) {
        if let Some(bus) = self.extra.as_mut() {
            let (host, len) = self.ram;
            // SAFETY: the machine's RAM. CPUs may be writing it, as they may
            // under a real bus master.
            let ram = unsafe { std::slice::from_raw_parts_mut(host, len) };
            bus.transfer(self.map.ram, ram);
        }
    }

    /// Recompute the interrupt lines as of CPU `cpu`, whose timer is `timer`.
    fn lines(&mut self, cpu: usize, timer: Option<u64>, now: u64) {
        self.now = self.now.max(now);
        self.gic
            .private_line(cpu, TIMER_IRQ, timer.is_some_and(|at| now >= at));
        let mut extra = false;
        if let Some(bus) = self.extra.as_mut() {
            bus.advance(self.now);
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
    }

    fn pending(&self, cpu: usize) -> bool {
        self.gic.best_for(cpu) != SPURIOUS
    }

    /// Fetch out the other CPUs that now have an interrupt they do not know of.
    fn rouse(&mut self, from: usize, wake: &Condvar) {
        for n in 0..self.cpus.len() {
            if n == from || !self.cpus[n].on || !self.pending(n) {
                continue;
            }
            let other = &mut self.cpus[n];
            if other.asleep {
                // Awake from now: nobody jumps the counter over it.
                other.asleep = false;
                wake.notify_all();
            } else if other.in_guest && !other.offered {
                other.offered = true;
                if let Some(kick) = &other.kick {
                    kick.kick();
                }
            }
        }
    }

    /// End the run for every CPU.
    fn finish(&mut self, end: Result<Stop, String>, wake: &Condvar) {
        self.end.get_or_insert(end);
        for cpu in &self.cpus {
            if cpu.in_guest {
                if let Some(kick) = &cpu.kick {
                    kick.kick();
                }
            }
        }
        wake.notify_all();
    }

    /// A device access of CPU `cpu`; for a read, what it reads.
    fn access(
        &mut self,
        cpu: usize,
        address: u64,
        size: u8,
        access: Access,
        pc: u64,
    ) -> Result<u64, String> {
        let within = |base: u64, size: u64| (base..base + size).contains(&address);
        let now = self.now;
        let value = if within(self.map.gic, GIC_SIZE) {
            let offset = (address - self.map.gic) as u32;
            match access {
                Access::Read => u64::from(self.gic.read_by(cpu, offset)),
                Access::Write(value) => {
                    self.gic.write_by(cpu, offset, value as u32);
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
        Ok(value)
    }

    /// PSCI, the subset Linux uses to start its CPUs and to end.
    fn call<V: Vcpu>(&mut self, cpu: &mut V, wake: &Condvar) -> Result<(), String> {
        const NOT_SUPPORTED: i64 = -1;
        const INVALID_PARAMETERS: i64 = -2;
        const ALREADY_ON: i64 = -4;
        let result = match cpu.reg(Reg::X(0))? as u32 {
            0x8400_0000 => 0x0001_0001, // PSCI_VERSION 1.1
            0x8400_0006 => 2,           // MIGRATE_INFO_TYPE: no trusted OS
            0x8400_0003 | 0xc400_0003 => {
                // CPU_ON. The affinity of CPU n is n.
                let target = cpu.reg(Reg::X(1))?;
                let start = (cpu.reg(Reg::X(2))?, cpu.reg(Reg::X(3))?);
                match usize::try_from(target)
                    .ok()
                    .and_then(|n| self.cpus.get_mut(n))
                {
                    None => INVALID_PARAMETERS,
                    Some(other) if other.on => ALREADY_ON,
                    Some(other) => {
                        other.on = true;
                        other.start = Some(start);
                        wake.notify_all();
                        0
                    }
                }
            }
            0x8400_0008 => {
                self.finish(Ok(Stop::PowerOff), wake);
                return Ok(());
            }
            0x8400_0009 => {
                self.finish(Ok(Stop::Reset), wake);
                return Ok(());
            }
            _ => NOT_SUPPORTED,
        };
        cpu.set_reg(Reg::X(0), result as u64)
    }
}

/// Run CPU `index` until the counter reaches `deadline` or the run ends.
fn drive<V: Vcpu>(shared: &Shared, cpu: &mut V, index: usize, deadline: u64) {
    if let Err(why) = serve(shared, cpu, index, deadline) {
        shared.lock().finish(Err(why), &shared.wake);
    }
}

fn serve<V: Vcpu>(shared: &Shared, cpu: &mut V, index: usize, deadline: u64) -> Result<(), String> {
    let hz = cpu.counter_hz();
    let mut devices = shared.lock();
    loop {
        if shared.stop.swap(false, SeqCst) {
            devices.finish(Ok(Stop::Stopped), &shared.wake);
        }
        if devices.end.is_some() {
            return Ok(());
        }
        let now = cpu.counter();
        if !devices.cpus[index].on {
            if now >= deadline {
                return Ok(());
            }
            devices = sleep(shared, devices, deadline - now, hz);
            continue;
        }
        if let Some((entry, argument)) = devices.cpus[index].start.take() {
            linux::start(cpu, entry, argument)?;
        }
        let timer = cpu.timer()?;
        devices.lines(index, timer, now);
        devices.rouse(index, &shared.wake);
        let pending = devices.pending(index);
        if now >= deadline {
            return Ok(());
        }
        // The guest is not left running past a device's own next change.
        let device = devices.extra.as_ref().and_then(|bus| bus.next_event());
        let until = device.map_or(deadline, |at| at.min(deadline));
        if devices.cpus[index].halted && !pending {
            // Nothing to run: what can happen next. An input can only arrive
            // between calls.
            let me = &mut devices.cpus[index];
            (me.asleep, me.timer) = (true, timer);
            let next = timer.map_or(until, |at| at.min(until)).max(now);
            if devices.cpus.iter().all(|c| !c.on || c.asleep) {
                // Nobody runs: jump there.
                let next = devices
                    .cpus
                    .iter()
                    .filter(|c| c.on)
                    .filter_map(|c| c.timer)
                    .fold(until, u64::min)
                    .max(now);
                if next == u64::MAX {
                    return Err("the guest waits for an interrupt that nothing will raise".into());
                }
                devices.stats.idle_ticks += next - now;
                cpu.set_counter(next);
                // All are awake until each has looked at the new time.
                devices.cpus.iter_mut().for_each(|c| c.asleep = false);
                shared.wake.notify_all();
            } else {
                devices = sleep(shared, devices, next - now, hz);
                devices.cpus[index].asleep = false;
            }
            continue;
        }
        let me = &mut devices.cpus[index];
        (me.halted, me.in_guest, me.offered) = (false, true, pending);
        drop(devices);
        cpu.set_irq(pending)?;
        let exit = cpu.run(until);
        devices = shared.lock();
        devices.cpus[index].in_guest = false;
        let now = cpu.counter();
        devices.now = devices.now.max(now);
        match exit? {
            Exit::Mmio {
                address,
                size,
                access,
            } => {
                devices.stats.mmio += 1;
                let pc = cpu.reg(Reg::Pc)?;
                let value = devices.access(index, address, size, access, pc)?;
                if access == Access::Read {
                    cpu.complete_read(value)?;
                }
            }
            Exit::Wfi => {
                devices.stats.wfi += 1;
                devices.cpus[index].halted = true;
            }
            Exit::Timer => devices.stats.timer_exits += 1,
            Exit::End { reset } => {
                let stop = if reset { Stop::Reset } else { Stop::PowerOff };
                devices.finish(Ok(stop), &shared.wake);
            }
            Exit::Call => {
                devices.stats.calls += 1;
                devices.call(cpu, &shared.wake)?;
            }
            Exit::Interrupted => devices.stats.interrupted += 1,
            Exit::Fault(why) => return Err(why),
        }
    }
}

/// Wait until woken, but no longer than `ticks` of the counter.
fn sleep<'a>(
    shared: &Shared,
    devices: MutexGuard<'a, Devices>,
    ticks: u64,
    hz: u64,
) -> MutexGuard<'a, Devices> {
    let ns = u128::from(ticks) * 1_000_000_000 / u128::from(hz.max(1));
    let longest = Duration::from_nanos(ns.min(1_000_000_000) as u64);
    shared
        .wake
        .wait_timeout(devices, longest)
        .unwrap_or_else(|e| e.into_inner())
        .0
}

/// The thread of a CPU beyond the first. It runs when the machine does.
struct Thread {
    runs: Option<Sender<u64>>,
    done: Receiver<()>,
    thread: Option<JoinHandle<()>>,
}

impl Thread {
    fn new<V: Vcpu + 'static>(
        shared: Arc<Shared>,
        index: usize,
        make: Sibling<V>,
    ) -> Result<(Self, Arc<dyn Kick>), String> {
        let (runs, orders) = channel::<u64>();
        let (ready, made) = channel();
        let (finished, done) = channel();
        let thread = std::thread::Builder::new()
            .name(format!("vcpu-{index}"))
            .spawn(move || {
                let mut cpu = match make() {
                    Ok(cpu) => cpu,
                    Err(why) => {
                        let _ = ready.send(Err(why));
                        return;
                    }
                };
                let _ = ready.send(Ok(cpu.kicker()));
                while let Ok(deadline) = orders.recv() {
                    drive(&shared, &mut cpu, index, deadline);
                    let _ = finished.send(());
                }
            })
            .map_err(|e| format!("start the thread of CPU {index}: {e}"))?;
        let kick = made.recv().map_err(|e| e.to_string())??;
        let this = Self {
            runs: Some(runs),
            done,
            thread: Some(thread),
        };
        Ok((this, kick))
    }
}

impl Drop for Thread {
    fn drop(&mut self) {
        drop(self.runs.take());
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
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
    pub fn set_cpus(&mut self, count: usize) -> Result<(), String>
    where
        V: 'static,
    {
        if !(1..=8).contains(&count) || !self.others.is_empty() {
            return Err(format!("a machine is given 1 to 8 CPUs once, not {count}"));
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
    pub fn run_until(&mut self, deadline: u64) -> Result<Stop, String> {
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
            return Err("a CPU's thread ended".into());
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
        self.now()
    }

    fn set_ticks(&mut self, ticks: u64) {
        self.cpu.set_counter(ticks);
        self.paused = self.paused.map(|_| ticks);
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
