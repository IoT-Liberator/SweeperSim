// SPDX-License-Identifier: MIT OR Apache-2.0
//! The boundary between a board model and whatever executes its CPU.
//!
//! [`CpuBackend`] is what a board needs, whether the CPU is emulated or
//! virtualised. [`vcpu::Vcpu`] is the lower level a hypervisor offers.
//! [`select`] decides which of the two serves a guest on this host.

use sweepersim_error::Error;
pub mod ram;
pub mod select;
pub mod vcpu;

pub use ram::{GuestRam, Written};
pub use select::{probe_host, select, Choice, Guest, Host, Selected};

/// How far one `run` goes. An emulator counts the code it translates; a
/// hypervisor cannot count anything useful and stops on the guest's counter.
/// A backend refuses the kind it cannot honour.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Limit {
    /// Guest code, in bytes. May be overrun by the last translated block.
    CodeBytes(i64),
    /// A value of the guest's counter.
    Deadline(u64),
}

/// Device accesses of a virtualised guest, at guest physical addresses.
pub trait Bus {
    /// `None`: nothing answers at this address.
    fn read(&mut self, address: u64, size: u8, now: u64) -> Option<u64>;
    /// `false`: nothing answers at this address.
    fn write(&mut self, address: u64, size: u8, value: u64, now: u64) -> bool;
    /// Whether the last read or write changed nothing but the device it was
    /// made to: no interrupt line, nothing that falls due, nothing for a bus
    /// master to move. A board may then let the CPU go on at once.
    fn quiet(&self) -> bool {
        false
    }
    /// The level of the bus's interrupt line.
    fn irq(&self) -> bool {
        false
    }
    /// The guest's counter has reached `now`: do what fell due.
    fn advance(&mut self, _now: u64) {}
    /// Let the devices that master the bus move what they were told to in the
    /// guest's memory. Called after writes and `advance`.
    fn transfer(&mut self, _ram: &mut GuestRam) {}
    /// The counter value at which a device next changes something by itself.
    fn next_event(&self) -> Option<u64> {
        None
    }
    /// Report the level of each shared interrupt line the devices own, by
    /// its number among the shared interrupts.
    fn shared_lines(&self, _line: &mut dyn FnMut(u32, bool)) {}
}

/// A CPU as a board drives it: between two calls to `run` the board owns it
/// and may look at registers, move the counter and offer an interrupt.
///
/// Memory is mapped, and device accesses are wired, when the implementation is
/// constructed: an emulator delivers accesses through callbacks installed once,
/// a virtualised machine through exits it serves inside `run`.
pub trait CpuBackend {
    /// The architecture's register names.
    type Reg: Copy;

    fn reg(&self, reg: Self::Reg) -> Result<u64, Error>;
    fn set_reg(&mut self, reg: Self::Reg, value: u64) -> Result<(), Error>;

    /// The counter the board's timers compare against.
    fn ticks(&self) -> u64;
    /// Move the counter, between runs.
    fn set_ticks(&mut self, ticks: u64);

    /// Execute from where the CPU stands until the limit, or until something
    /// the board must see.
    fn run(&mut self, limit: Limit) -> Result<(), Error>;
    /// Code budget the last [`Limit::CodeBytes`] run left unused; 0 where no
    /// code is counted.
    fn code_left(&self) -> i64;

    /// The board's interrupt controller has something for the CPU. `true`
    /// when the CPU took it, or will by itself once it unmasks; `false` when
    /// the board must offer it again because the guest has it masked.
    fn interrupt(&mut self) -> Result<bool, Error>;
}
