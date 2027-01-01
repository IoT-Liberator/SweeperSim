// SPDX-License-Identifier: MIT OR Apache-2.0
//! One virtual CPU, as Hypervisor.framework and KVM offer it and as the
//! emulator of `crates/unicorn-a64` does.
//!
//! The guest's counter is the only clock. It advances while the guest is
//! inside [`Vcpu::run`] and stands still otherwise.

use std::sync::atomic::AtomicU64;
use std::sync::Arc;
use sweepersim_error::Error;

use crate::Written;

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

/// A device access handed to [`Vcpu::run_serving`].
#[derive(Clone, Copy, Debug)]
pub struct Mmio {
    pub address: u64,
    pub size: u8,
    pub access: Access,
    /// The instruction that makes it.
    pub pc: u64,
    /// The guest's counter as it is made.
    pub counter: u64,
}

/// Serves a device access: what it reads (0 for a write), and whether the
/// guest may go on without the caller looking again.
pub type Serve<'a> = dyn FnMut(Mmio) -> Result<(u64, bool), Error> + 'a;

/// Takes the CPU out of `run`, from any thread.
pub trait Kick: Send + Sync {
    fn kick(&self);
}

/// Makes a [`Vcpu`] on the thread that calls it.
pub type Sibling<V> = Box<dyn FnOnce() -> Result<V, Error> + Send>;

pub trait Vcpu {
    /// Give the guest `len` bytes of host memory at guest physical `guest`.
    ///
    /// # Safety
    /// The memory must stay valid, and unmoved, until the `Vcpu` is dropped.
    unsafe fn map(&mut self, guest: u64, host: *mut u8, len: usize) -> Result<(), Error>;

    fn reg(&self, reg: Reg) -> Result<u64, Error>;
    fn set_reg(&mut self, reg: Reg, value: u64) -> Result<(), Error>;

    /// Ticks of the guest counter per second.
    fn counter_hz(&self) -> u64;
    fn counter(&self) -> u64;
    fn set_counter(&mut self, value: u64);
    /// The compare value of the guest's virtual timer, if armed and unmasked.
    fn timer(&self) -> Result<Option<u64>, Error>;

    /// Whether the caller has the timer's interrupt pending already, so that
    /// [`Vcpu::run`] must not report it again. A due timer it does not know
    /// of ends the next `run` at once.
    fn mask_timer(&mut self, _masked: bool) {}

    /// Where to note what bus masters write into the guest's memory, for a CPU
    /// that keeps translated code of it. `None`: its hardware sees to that.
    fn written(&self) -> Option<Written> {
        None
    }

    /// The level of the CPU's IRQ input.
    fn set_irq(&mut self, level: bool) -> Result<(), Error>;

    /// Run until an exit, but no longer than until the counter reaches
    /// `deadline` (`u64::MAX`: none). The stop is late by the host's wake-up
    /// latency.
    fn run(&mut self, deadline: u64) -> Result<Exit, Error>;
    fn complete_read(&mut self, value: u64) -> Result<(), Error>;

    fn kicker(&self) -> Arc<dyn Kick>;

    /// [`Vcpu::run`] with device accesses served on the way. `Exit::Mmio` is
    /// returned, already served, when `serve` asked for the CPU back. An
    /// emulator overrides this: it can call out in the middle of an
    /// instruction but cannot leave there, so it may call `serve` again
    /// before it returns.
    fn run_serving(&mut self, deadline: u64, serve: &mut Serve) -> Result<Exit, Error> {
        loop {
            let exit = self.run(deadline)?;
            let Exit::Mmio {
                address,
                size,
                access,
            } = exit
            else {
                return Ok(exit);
            };
            let (value, go_on) = serve(Mmio {
                address,
                size,
                access,
                pc: self.reg(Reg::Pc)?,
                counter: self.counter(),
            })?;
            if access == Access::Read {
                self.complete_read(value)?;
            }
            if !go_on {
                return Ok(exit);
            }
        }
    }

    /// CPU `index` of this VM, for a thread of its own. From now on both take
    /// their counter from `offset`, the host's counter less the guest's: one
    /// counter, which runs whatever the CPUs do and which [`Vcpu::set_counter`]
    /// moves for all. The new CPU must be dropped before this one.
    fn sibling(&mut self, _index: u32, _offset: Arc<AtomicU64>) -> Result<Sibling<Self>, Error>
    where
        Self: Sized,
    {
        Err(Error::fault("this backend runs one CPU"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A CPU that exits as it was told to, last first.
    struct Scripted {
        exits: Vec<Exit>,
        read: Vec<u64>,
    }

    impl Vcpu for Scripted {
        unsafe fn map(&mut self, _: u64, _: *mut u8, _: usize) -> Result<(), Error> {
            Ok(())
        }
        fn reg(&self, _: Reg) -> Result<u64, Error> {
            Ok(0x80)
        }
        fn set_reg(&mut self, _: Reg, _: u64) -> Result<(), Error> {
            Ok(())
        }
        fn counter_hz(&self) -> u64 {
            1
        }
        fn counter(&self) -> u64 {
            7
        }
        fn set_counter(&mut self, _: u64) {}
        fn timer(&self) -> Result<Option<u64>, Error> {
            Ok(None)
        }
        fn set_irq(&mut self, _: bool) -> Result<(), Error> {
            Ok(())
        }
        fn run(&mut self, _: u64) -> Result<Exit, Error> {
            Ok(self.exits.pop().unwrap_or(Exit::Interrupted))
        }
        fn complete_read(&mut self, value: u64) -> Result<(), Error> {
            self.read.push(value);
            Ok(())
        }
        fn kicker(&self) -> Arc<dyn Kick> {
            unimplemented!()
        }
    }

    fn access(address: u64, access: Access) -> Exit {
        Exit::Mmio {
            address,
            size: 4,
            access,
        }
    }

    #[test]
    fn accesses_are_served_until_the_caller_wants_the_cpu_back() {
        let mut cpu = Scripted {
            exits: vec![
                Exit::Wfi,
                access(3, Access::Read),
                access(2, Access::Write(5)),
                access(1, Access::Read),
            ],
            read: Vec::new(),
        };
        let mut seen = Vec::new();
        let mut serve = |mmio: Mmio| {
            seen.push((mmio.address, mmio.pc, mmio.counter));
            Ok((mmio.address * 10, mmio.address != 2))
        };
        // The second access asks for the CPU back; it is served already.
        let exit = cpu.run_serving(u64::MAX, &mut serve).unwrap();
        assert_eq!(exit, access(2, Access::Write(5)));
        let exit = cpu.run_serving(u64::MAX, &mut serve).unwrap();
        assert_eq!(exit, Exit::Wfi);
        assert_eq!(seen, [(1, 0x80, 7), (2, 0x80, 7), (3, 0x80, 7)]);
        assert_eq!(cpu.read, [10, 30]);
    }
}
