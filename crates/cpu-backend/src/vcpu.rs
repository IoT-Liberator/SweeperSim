// SPDX-License-Identifier: MIT OR Apache-2.0
//! One hardware virtual CPU, as Hypervisor.framework and KVM offer it.
//!
//! The guest's counter is the only clock. It advances while the guest is
//! inside [`Vcpu::run`] and stands still otherwise.

use std::sync::Arc;

/// Registers a loader and a machine need. `X(n)` is Xn on AArch64 and Rn
/// (of the current mode) on AArch32.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reg {
    X(u8),
    Pc,
    /// PSTATE on AArch64, CPSR on AArch32.
    Pstate,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    Read,
    Write(u64),
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Exit {
    /// A device access. A read is completed with [`Vcpu::complete_read`].
    Mmio {
        address: u64,
        size: u8,
        access: Access,
    },
    /// The guest waits for an interrupt. Its PC is already past the WFI.
    /// A backend whose kernel waits inside the guest never reports this.
    Wfi,
    /// HVC or SMC: the arguments are in X0..X3.
    Call,
    /// The virtual timer fired.
    Timer,
    /// The guest powered off or reset by a call the backend served itself.
    End { reset: bool },
    /// The deadline passed, or a [`Kick`] asked for the CPU back.
    Interrupted,
    /// Anything the machine cannot carry on from.
    Fault(String),
}

/// Takes the CPU out of `run`, from any thread.
pub trait Kick: Send + Sync {
    fn kick(&self);
}

pub trait Vcpu {
    /// Give the guest `len` bytes of host memory at guest physical `guest`.
    ///
    /// # Safety
    /// The memory must stay valid, and unmoved, until the `Vcpu` is dropped.
    unsafe fn map(&mut self, guest: u64, host: *mut u8, len: usize) -> Result<(), String>;

    fn reg(&self, reg: Reg) -> Result<u64, String>;
    fn set_reg(&mut self, reg: Reg, value: u64) -> Result<(), String>;

    /// Ticks of the guest counter per second.
    fn counter_hz(&self) -> u64;
    fn counter(&self) -> u64;
    fn set_counter(&mut self, value: u64);
    /// The compare value of the guest's virtual timer, if armed and unmasked.
    fn timer(&self) -> Result<Option<u64>, String>;

    /// The level of the CPU's IRQ input.
    fn set_irq(&mut self, level: bool) -> Result<(), String>;

    /// Run until an exit, but no longer than until the counter reaches
    /// `deadline` (`u64::MAX`: none). The stop is late by the host's wake-up
    /// latency.
    fn run(&mut self, deadline: u64) -> Result<Exit, String>;
    fn complete_read(&mut self, value: u64) -> Result<(), String>;

    fn kicker(&self) -> Arc<dyn Kick>;
}
