// SPDX-License-Identifier: MIT OR Apache-2.0
//! What a pin write of the guest costs the machine, counted: exits, locks of
//! the devices, calls of the chip and looks at everything else. A scripted CPU
//! stands for the guest, so no VM is needed.

use std::sync::{Arc, Mutex};
use sweepersim_cpu::vcpu::{Access, Exit, Kick, Reg, Vcpu};
use sweepersim_cpu::{Bus, GuestRam};
use sweepersim_error::Error;
use sweepersim_hypervisor_worker::machine::Machine;
use sweepersim_hypervisor_worker::rk3308;

const GPIO1_DATA: u64 = 0xff23_0000;
const GPIO1_DIRECTION: u64 = 0xff23_0004;
const GPIO1_ENABLE: u64 = 0xff23_0030;
const SARADC_CONTROL: u64 = 0xff1e_0008;

struct Kicks;

impl Kick for Kicks {
    fn kick(&self) {}
}

/// Its counter moves one tick an exit; when the script is over, to the
/// deadline.
#[derive(Default)]
struct Scripted {
    accesses: Vec<(u64, Access)>,
    at: usize,
    counter: u64,
    /// Looks at the guest's timer: the machine takes one each time it looks
    /// over everything before entering the guest.
    looks: std::cell::Cell<usize>,
}

impl Vcpu for Scripted {
    /// # Safety
    /// Nothing is required: this scripted CPU never touches the memory.
    unsafe fn map(&mut self, _: u64, _: *mut u8, _: usize) -> Result<(), Error> {
        Ok(())
    }
    fn reg(&self, _: Reg) -> Result<u64, Error> {
        Ok(0)
    }
    fn set_reg(&mut self, _: Reg, _: u64) -> Result<(), Error> {
        Ok(())
    }
    fn counter_hz(&self) -> u64 {
        24_000_000
    }
    fn counter(&self) -> u64 {
        self.counter
    }
    fn set_counter(&mut self, value: u64) {
        self.counter = value;
    }
    fn timer(&self) -> Result<Option<u64>, Error> {
        self.looks.set(self.looks.get() + 1);
        Ok(None)
    }
    fn set_irq(&mut self, _: bool) -> Result<(), Error> {
        Ok(())
    }
    fn run(&mut self, deadline: u64) -> Result<Exit, Error> {
        let Some(&(address, access)) = self.accesses.get(self.at) else {
            self.counter = deadline;
            return Ok(Exit::Timer);
        };
        (self.at, self.counter) = (self.at + 1, self.counter + 1);
        Ok(Exit::Mmio {
            address,
            size: 4,
            access,
        })
    }
    fn complete_read(&mut self, _: u64) -> Result<(), Error> {
        Ok(())
    }
    fn kicker(&self) -> Arc<dyn Kick> {
        Arc::new(Kicks)
    }
}

/// How Linux's GPIO driver writes a pin: the data register read, then written.
fn pin_writes(count: usize) -> Vec<(u64, Access)> {
    (0..count)
        .flat_map(|n| {
            [
                (GPIO1_DATA, Access::Read),
                (GPIO1_DATA, Access::Write(n as u64 & 1)),
            ]
        })
        .collect()
}

/// Which of its methods the machine called; each is a lock of the chip.
struct Counted {
    calls: Arc<Mutex<Vec<&'static str>>>,
}

impl Counted {
    fn note(&self, call: &'static str) {
        self.calls.lock().unwrap().push(call);
    }
}

impl Bus for Counted {
    fn read(&mut self, _: u64, _: u8, _: u64) -> Option<u64> {
        self.note("read");
        Some(0)
    }
    fn write(&mut self, _: u64, _: u8, _: u64, _: u64) -> bool {
        self.note("write");
        true
    }
    fn quiet(&self) -> bool {
        true
    }
    fn advance(&mut self, _: u64) {
        self.note("advance");
    }
    fn transfer(&mut self, _: &mut GuestRam) {
        self.note("transfer");
    }
    fn next_event(&self) -> Option<u64> {
        self.note("next_event");
        None
    }
    fn shared_lines(&self, _: &mut dyn FnMut(u32, bool)) {
        self.note("shared_lines");
    }
}

/// Exits, locks of the devices, looks at the timer and the chip's calls of a
/// run in which the guest writes a pin `writes` times.
fn cost(writes: usize) -> (u64, u64, usize, usize) {
    let cpu = Scripted {
        accesses: pin_writes(writes),
        ..Scripted::default()
    };
    let mut machine = Machine::with_map(cpu, 1 << 20, rk3308::MAP).unwrap();
    let calls = Arc::new(Mutex::new(Vec::new()));
    machine.attach(Box::new(Counted {
        calls: calls.clone(),
    }));
    machine.run_until(1_000_000).unwrap();
    let called = calls.lock().unwrap().len();
    let stats = machine.stats;
    (stats.mmio, stats.locks, machine.cpu.looks.get(), called)
}

#[test]
fn a_quiet_access_costs_an_exit_a_lock_and_one_call_of_the_chip() {
    let (few, many) = (cost(1), cost(11));
    // Ten more pin writes: a read and a write each.
    assert_eq!(many.0 - few.0, 20, "exits");
    assert_eq!(many.1 - few.1, 20, "locks of the devices");
    assert_eq!(many.2 - few.2, 0, "looks at the timer");
    assert_eq!(many.3 - few.3, 20, "calls of the chip");
}

/// Looks over everything that a run of these accesses takes on the RK3308,
/// beyond those of a run of none.
fn looks_on_the_chip(accesses: &[(u64, Access)]) -> usize {
    let looks = |accesses: &[(u64, Access)]| {
        let cpu = Scripted {
            accesses: accesses.to_vec(),
            ..Scripted::default()
        };
        let (mut machine, _chip) = rk3308::machine(cpu, 1 << 20).unwrap();
        machine.run_until(1_000_000).unwrap();
        machine.cpu.looks.get()
    };
    looks(accesses) - looks(&[])
}

#[test]
fn only_an_access_that_changes_nothing_else_is_quiet() {
    let output = (GPIO1_DIRECTION, Access::Write(1));
    let writes = pin_writes(4);
    let mut after_setup = vec![output];
    after_setup.extend_from_slice(&writes);
    assert_eq!(
        looks_on_the_chip(&after_setup),
        looks_on_the_chip(&[output]),
        "pin writes"
    );
    // A conversion falls due later: the machine looks after the write and
    // stops again when it is done.
    assert_eq!(
        looks_on_the_chip(&[(SARADC_CONTROL, Access::Write(0x28))]),
        2
    );
    // A pad whose level raises its bank's interrupt.
    let raising = [
        output,
        (GPIO1_ENABLE, Access::Write(1)),
        (GPIO1_DATA + 0x3c, Access::Write(1)),
    ];
    let mut raised = raising.to_vec();
    raised.push((GPIO1_DATA, Access::Write(1)));
    assert_eq!(looks_on_the_chip(&raised), looks_on_the_chip(&raising) + 1);
}
