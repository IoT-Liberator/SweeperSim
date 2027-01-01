// SPDX-License-Identifier: MIT OR Apache-2.0
//! The virtualised machine with a Rockchip RK3308's peripherals at their real
//! addresses: DRAM at 0 and the GIC-400 where `rk3308.dtsi` has it, and the
//! chip's bus masters reaching that RAM.

use crate::machine::{Machine, Map};
use std::sync::{Arc, Mutex, MutexGuard};
use sweepersim_chip_rockchip_rk3308::{Rk3308, INTERRUPTS};
use sweepersim_cpu::vcpu::Vcpu;
use sweepersim_cpu::{Bus, GuestRam};
use sweepersim_error::Error;

pub const RAM_BASE: u64 = 0;
/// Where Linux's memory starts: what lies below is the firmware's, and the
/// product's tree puts its crash log there.
pub const LINUX_BASE: u64 = RAM_BASE + 0x20_0000;
pub const MAP: Map = Map {
    ram: RAM_BASE,
    gic: 0xff58_1000,
    pl011: None,
};
const NS: u128 = 1_000_000_000;

/// The chip, shared so that what is wired to its pins can reach it between
/// runs.
pub type Chip = Arc<Mutex<Rk3308>>;

/// The chip on the machine's bus, in the machine's counter ticks.
struct ChipBus {
    chip: Chip,
    hz: u64,
    /// The last access changed nothing the CPU has to be shown.
    quiet: bool,
}

impl ChipBus {
    fn chip(&self) -> MutexGuard<'_, Rk3308> {
        self.chip.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn ns(&self, ticks: u64) -> u64 {
        (u128::from(ticks) * NS / u128::from(self.hz)) as u64
    }

    fn report(chip: &mut Rk3308) {
        for name in chip.take_stubbed() {
            eprintln!("rk3308: no model of {name}; it reads zero");
        }
    }

    /// Make one access to the chip as of `now` ticks.
    fn access<T>(
        &mut self,
        address: u64,
        write: bool,
        now: u64,
        make: impl FnOnce(&mut Rk3308) -> T,
    ) -> T {
        let ns = self.ns(now);
        let mut chip = self.chip.lock().unwrap_or_else(|e| e.into_inner());
        let nothing_due = chip.next_event().is_none_or(|at| at > ns);
        let before = chip.one_line(address, write);
        chip.advance(ns);
        let value = make(&mut chip);
        self.quiet = nothing_due && before.is_some() && chip.one_line(address, write) == before;
        Self::report(&mut chip);
        value
    }
}

impl Bus for ChipBus {
    fn read(&mut self, address: u64, size: u8, now: u64) -> Option<u64> {
        self.access(address, false, now, |chip| {
            chip.read(address, size).map(u64::from)
        })
    }

    fn write(&mut self, address: u64, size: u8, value: u64, now: u64) -> bool {
        self.access(address, true, now, |chip| {
            chip.write(address, size, value as u32)
        })
    }

    fn quiet(&self) -> bool {
        self.quiet
    }

    fn advance(&mut self, now: u64) {
        let ns = self.ns(now);
        self.chip().advance(ns);
    }

    fn transfer(&mut self, ram: &mut GuestRam) {
        self.chip().transfer(ram);
    }

    fn next_event(&self) -> Option<u64> {
        let at = self.chip().next_event()?;
        Some((u128::from(at) * u128::from(self.hz)).div_ceil(NS) as u64)
    }

    fn shared_lines(&self, line: &mut dyn FnMut(u32, bool)) {
        let chip = self.chip();
        INTERRUPTS.iter().for_each(|&spi| line(spi, chip.irq(spi)));
    }
}

/// What the boot loader has done before the kernel starts, beyond the PLLs the
/// chip comes with: the 32 kHz clock is the crystal times 64/46875, as vendor
/// U-Boot (`drivers/clk/rockchip/clk_rk3308.c`) sets it. Without it that clock
/// has no parent.
pub fn boot_loader(chip: &mut Rk3308) {
    const CRU: u64 = 0xff50_0000;
    chip.write(CRU + 0x108, 4, 0x0300_0200);
    chip.write(CRU + 0x10c, 4, 64 << 16 | 46875);
}

pub fn machine<V: Vcpu>(cpu: V, ram_size: usize) -> Result<(Machine<V>, Chip), Error> {
    let mut machine = Machine::with_map(cpu, ram_size, MAP)?;
    let chip = attach(&mut machine);
    Ok((machine, chip))
}

/// Put the chip on a machine laid out as [`MAP`].
pub fn attach<V: Vcpu>(machine: &mut Machine<V>) -> Chip {
    let chip = Chip::default();
    boot_loader(&mut chip.lock().unwrap_or_else(|e| e.into_inner()));
    let hz = machine.hz();
    machine.attach(Box::new(ChipBus {
        chip: chip.clone(),
        hz,
        quiet: false,
    }));
    chip
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_an_access_that_changes_nothing_else_is_quiet() {
        const CRU: u64 = 0xff50_0000;
        const SARADC: u64 = 0xff1e_0000;
        const UART0: u64 = 0xff0a_0000;
        let mut bus = ChipBus {
            chip: Chip::default(),
            hz: 1_000_000_000,
            quiet: false,
        };
        // A clock gate, but no divider.
        assert!(bus.write(CRU + 0x318, 4, 0x0001_0001, 0));
        assert!(bus.quiet());
        assert!(bus.write(CRU + 0x188, 4, 0, 0));
        assert!(!bus.quiet());
        // A read that takes nothing, and one that takes a byte.
        assert_eq!(bus.read(SARADC + 8, 4, 0), Some(0));
        assert!(bus.quiet());
        assert!(bus.read(UART0, 4, 0).is_some());
        assert!(!bus.quiet());
        // A conversion falls due: the read that completes it is not quiet.
        assert!(bus.write(SARADC + 8, 4, 1 << 3, 0));
        assert!(!bus.quiet());
        assert!(bus.read(SARADC + 8, 4, 1).is_some());
        assert!(bus.quiet());
        assert!(bus.read(SARADC + 8, 4, 1_000_000_000).is_some());
        assert!(!bus.quiet());
    }
}
