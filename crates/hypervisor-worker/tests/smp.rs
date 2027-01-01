// SPDX-License-Identifier: MIT OR Apache-2.0
//! A bare guest (`smp_guest.S`) on four CPUs: started through PSCI, waking each
//! other with software interrupts, each with its own timer. Ignored by default
//! like `bare.rs`: run through `sign-run.sh`.

#![cfg(all(target_os = "macos", target_arch = "aarch64"))]

use std::time::Instant;
use sweepersim_cpu::Bus;
use sweepersim_hypervisor_worker::linux;
use sweepersim_hypervisor_worker::machine::{Machine, Stop, RAM_BASE};
use sweepersim_hypervisor_worker::Native;

std::arch::global_asm!(
    ".text",
    ".p2align 11",
    ".globl _smp_guest_start",
    "_smp_guest_start:",
    include_str!("smp_guest.S"),
    ".globl _smp_guest_end",
    "_smp_guest_end:",
);

unsafe extern "C" {
    static smp_guest_start: u8;
    static smp_guest_end: u8;
}

fn image() -> &'static [u8] {
    // SAFETY: two labels around one block of the text section.
    unsafe {
        let start = std::ptr::addr_of!(smp_guest_start);
        let end = std::ptr::addr_of!(smp_guest_end);
        std::slice::from_raw_parts(start, end as usize - start as usize)
    }
}

const ENTRY: u64 = RAM_BASE + 0x2000;

fn result(machine: &mut Machine<Native>, at: usize) -> u64 {
    let at = 0x1_0000 + at;
    u64::from_le_bytes(machine.ram()[at..at + 8].try_into().unwrap())
}

fn machine(cpus: usize, mode: u64) -> Machine<Native> {
    let mut machine = Machine::new(
        Native::new().expect("a VM (run through sign-run.sh)"),
        2 << 20,
    )
    .unwrap();
    machine.set_cpus(cpus).unwrap();
    machine.load(ENTRY, image()).unwrap();
    linux::start(&mut machine.cpu, ENTRY, mode).unwrap();
    machine
}

/// The timer falls due around the entry into the guest, which then spins: its
/// interrupt has to come without any exit.
#[test]
#[ignore = "creates a VM: run through sign-run.sh"]
fn no_timer_interrupt_is_lost_while_the_guest_spins() {
    let mut machine = machine(2, 1);
    let hz = machine.hz();
    let stop = (0..100_000)
        .map(|_| machine.run_for(hz / 100).unwrap())
        .find(|stop| !matches!(stop, Stop::Deadline | Stop::Idle));
    assert_eq!(stop, Some(Stop::PowerOff));
    // A busy host delays a few; a lost one waits for the end of its slice.
    let late = result(&mut machine, 152);
    assert!(late < 100, "{late} of 20000 came more than 1 ms late");
}

struct Panics;

impl Bus for Panics {
    fn read(&mut self, _: u64, _: u8, _: u64) -> Option<u64> {
        panic!("a device that fails")
    }

    fn write(&mut self, _: u64, _: u8, _: u64, _: u64) -> bool {
        false
    }
}

#[test]
#[ignore = "creates a VM: run through sign-run.sh"]
fn a_panic_on_another_cpu_ends_the_run() {
    let mut machine = machine(2, 2);
    machine.attach(Box::new(Panics));
    let began = Instant::now();
    let why = machine.run_for(20 * machine.hz()).unwrap_err();
    assert!(why.to_string().contains("CPU 1"), "{why}");
    assert!(began.elapsed().as_secs() < 5, "{:?}", began.elapsed());
}

#[test]
#[ignore = "creates a VM: run through sign-run.sh"]
fn four_cpus_start_signal_each_other_and_time_their_own_interrupts() {
    let mut machine = machine(4, 0);
    let hz = machine.hz();
    // In slices, so that the CPUs stop and go on between them.
    let stop = (0..10_000)
        .map(|_| machine.run_for(hz / 1000).unwrap())
        .find(|stop| !matches!(stop, Stop::Deadline | Stop::Idle));
    let seen: Vec<u64> = (0..19).map(|n| result(&mut machine, n * 8)).collect();
    assert_eq!(stop, Some(Stop::PowerOff), "{seen:x?} at {}", machine.now());
    assert_eq!(seen[0..4], [0, 1, 2, 3], "MPIDR");
    assert_eq!(seen[12..16], [0, 0, -4i64 as u64, -2i64 as u64], "CPU_ON");
    assert!(
        seen[5..8].iter().all(|&t| t >= hz / 1000),
        "timers {seen:?}"
    );
    // Software interrupt 2, from CPU 0.
    assert_eq!(seen[9..12], [2, 2, 2]);
    assert_eq!(seen[16], 4, "the exception on the spinning CPU");
    assert_eq!(seen[17], 3);
    assert_eq!(seen[18], 0, "no other exception");
}
