// SPDX-License-Identifier: Apache-2.0
//! A bare guest (`smp_guest.S`) on four CPUs: started through PSCI, waking each
//! other with software interrupts, each with its own timer. Ignored by default
//! like `bare.rs`: run through `sign-run.sh`.

#![cfg(all(target_os = "macos", target_arch = "aarch64"))]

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

#[test]
#[ignore = "creates a VM: run through sign-run.sh"]
fn four_cpus_start_signal_each_other_and_time_their_own_interrupts() {
    let mut machine = Machine::new(
        Native::new().expect("a VM (run through sign-run.sh)"),
        2 << 20,
    )
    .unwrap();
    machine.set_cpus(4).unwrap();
    machine.load(ENTRY, image()).unwrap();
    linux::start(&mut machine.cpu, ENTRY, 0).unwrap();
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
