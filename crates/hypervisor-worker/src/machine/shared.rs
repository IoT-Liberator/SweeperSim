// SPDX-License-Identifier: MIT OR Apache-2.0
//! What the CPUs of a [`super::Machine`] share: its controller and devices,
//! what it knows of each CPU, and the calls a guest makes to the firmware.

use super::{Map, Stats, Stop, FIRST_SHARED, GIC_SIZE, TIMER_IRQ, UART_IRQ};
use crate::pl011::Pl011;
use std::ops::Range;
use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use sweepersim_cpu::vcpu::{Access, Kick, Reg, Vcpu};
use sweepersim_cpu::{Bus, GuestRam, Written};
use sweepersim_error::Error;
use sweepersim_gic::Gic;

pub(super) const SPURIOUS: usize = 1023;

/// What the machine knows of one CPU while another is being served.
#[derive(Default)]
pub(super) struct CpuState {
    /// Started: the first from the outset, the others by the guest.
    pub(super) on: bool,
    /// Where a CPU the guest has just started begins, and its argument.
    pub(super) start: Option<(u64, u64)>,
    pub(super) halted: bool,
    /// Halted and waiting for the others or for its time.
    pub(super) asleep: bool,
    /// The compare value of its timer, as it was when it fell asleep.
    pub(super) timer: Option<u64>,
    pub(super) in_guest: bool,
    /// It entered the guest with its IRQ input raised.
    pub(super) offered: bool,
    pub(super) kick: Option<Arc<dyn Kick>>,
}

/// Everything the CPUs share. One of them at a time has it.
pub(super) struct Devices {
    pub(super) map: Map,
    /// Guest RAM, for the devices that master the bus.
    pub(super) ram: (*mut u8, usize),
    /// Where the CPU wants to hear what they write there, if it does.
    pub(super) written: Option<Written>,
    /// Those of one transfer, on their way there.
    pub(super) ranges: Vec<Range<u64>>,
    pub(super) uart: Pl011,
    pub(super) gic: Gic,
    pub(super) extra: Option<Box<dyn Bus + Send>>,
    /// The latest counter value the devices have seen: theirs never goes back.
    pub(super) now: u64,
    pub(super) cpus: Vec<CpuState>,
    pub(super) stats: Stats,
    /// Why the guest ended this run.
    pub(super) end: Option<Result<Stop, Error>>,
}

// SAFETY: the RAM the pointer names lives as long as the machine, whose CPU
// threads end before it.
unsafe impl Send for Devices {}

pub(super) struct Shared {
    pub(super) devices: Mutex<Devices>,
    /// Sleeping CPUs wait here.
    pub(super) wake: Condvar,
}

impl Shared {
    pub(super) fn lock(&self) -> MutexGuard<'_, Devices> {
        let mut devices = self.devices.lock().unwrap_or_else(|e| e.into_inner());
        devices.stats.locks += 1;
        devices
    }
}

impl Devices {
    /// Let the further devices reach RAM.
    pub(super) fn transfer(&mut self) {
        if let Some(bus) = self.extra.as_mut() {
            let (host, len) = self.ram;
            // SAFETY: the machine's RAM, which outlives this call; a bus master
            // only copies in and out of it, as the CPUs may write it meanwhile.
            let mut ram = unsafe { GuestRam::from_raw(host, len, self.map.ram) };
            if let Some(written) = &self.written {
                bus.transfer(&mut ram.noting(&mut self.ranges));
                written.add(&mut self.ranges);
            } else {
                bus.transfer(&mut ram);
            }
        }
    }

    /// A CPU's counter has reached `now`.
    pub(super) fn seen(&mut self, now: u64) {
        self.now = self.now.max(now);
    }

    /// Recompute the interrupt lines as of CPU `cpu`, whose timer is `due`.
    pub(super) fn lines(&mut self, cpu: usize, due: bool) {
        self.gic.private_line(cpu, TIMER_IRQ, due);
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

    pub(super) fn pending(&self, cpu: usize) -> bool {
        self.gic.best_for(cpu) != SPURIOUS
    }

    /// Fetch out the other CPUs that now have an interrupt they do not know of.
    pub(super) fn rouse(&mut self, from: usize, wake: &Condvar) {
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
    pub(super) fn finish(&mut self, end: Result<Stop, Error>, wake: &Condvar) {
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

    /// A device access of CPU `cpu`: what it reads, or 0 for a write, and
    /// whether it was quiet, as [`Bus::quiet`] says.
    pub(super) fn access(
        &mut self,
        cpu: usize,
        address: u64,
        size: u8,
        access: Access,
        pc: u64,
    ) -> Result<(u64, bool), Error> {
        let within = |base: u64, size: u64| (base..base + size).contains(&address);
        let now = self.now;
        let value = if within(self.map.gic, GIC_SIZE) {
            let offset = (address - self.map.gic) as u32;
            match access {
                Access::Read => u64::from(self.gic.read_by(cpu, offset)),
                Access::Write(value) => {
                    self.gic.store_by(cpu, offset, size, value as u32);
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
            let unmapped = || {
                Error::fault(format!(
                    "unmapped access at {address:#x}, size {size}, next pc {pc:#x}"
                ))
            };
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
        let own = within(self.map.gic, GIC_SIZE)
            || self.map.pl011.is_some_and(|base| within(base, 0x1000));
        let quiet = !own && self.extra.as_ref().is_some_and(|bus| bus.quiet());
        if !quiet {
            self.transfer();
        }
        Ok((value, quiet))
    }

    /// PSCI, the subset Linux uses to start its CPUs and to end.
    pub(super) fn call<V: Vcpu>(&mut self, cpu: &mut V, wake: &Condvar) -> Result<(), Error> {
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
