// SPDX-License-Identifier: Apache-2.0
//! The virtualised machine with a Rockchip RK3308's peripherals at their real
//! addresses: DRAM at 0 and the GIC-400 where `rk3308.dtsi` has it. One CPU,
//! no device tree and no kernel loading yet, and no flash controller.

use crate::machine::{Machine, Map};
use cpu_backend::vcpu::Vcpu;
use cpu_backend::Bus;
use rockchip_rk3308::{Rk3308, INTERRUPTS};
use std::sync::{Arc, Mutex, MutexGuard};

pub const RAM_BASE: u64 = 0;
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
struct Board {
    chip: Chip,
    hz: u64,
}

impl Board {
    fn chip(&self) -> MutexGuard<'_, Rk3308> {
        self.chip.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn ns(&self, ticks: u64) -> u64 {
        (u128::from(ticks) * NS / u128::from(self.hz)) as u64
    }

    fn at(&self, now: u64) -> MutexGuard<'_, Rk3308> {
        let ns = self.ns(now);
        let mut chip = self.chip();
        chip.advance(ns);
        chip
    }
}

impl Bus for Board {
    fn read(&mut self, address: u64, size: u8, now: u64) -> Option<u64> {
        self.at(now).read(address, size).map(u64::from)
    }

    fn write(&mut self, address: u64, size: u8, value: u64, now: u64) -> bool {
        self.at(now).write(address, size, value as u32)
    }

    fn advance(&mut self, now: u64) {
        drop(self.at(now));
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

pub fn machine<V: Vcpu>(cpu: V, ram_size: usize) -> Result<(Machine<V>, Chip), String> {
    let mut machine = Machine::with_map(cpu, ram_size, MAP)?;
    let chip = Chip::default();
    let hz = machine.hz();
    machine.attach(Box::new(Board {
        chip: chip.clone(),
        hz,
    }));
    Ok((machine, chip))
}
