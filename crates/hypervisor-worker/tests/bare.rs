// SPDX-License-Identifier: MIT OR Apache-2.0
//! Our bare-metal guest (`crates/hypervisor-worker/tests/guest/bare.S`) on the real
//! hypervisor. Ignored by default: on macOS the test binary must carry the
//! hypervisor entitlement, see `sign-run.sh`.

#![cfg(any(
    all(target_os = "macos", target_arch = "aarch64"),
    all(target_os = "linux", target_arch = "aarch64")
))]

use std::sync::atomic::{AtomicU32, AtomicU64, Ordering::SeqCst};
use std::sync::Arc;
use std::time::{Duration, Instant};
use sweepersim_cpu::vcpu::Reg;
use sweepersim_cpu::{Bus, CpuBackend, Limit};
use sweepersim_hypervisor_worker::linux;
use sweepersim_hypervisor_worker::machine::{Machine, Stop, RAM_BASE};
use sweepersim_hypervisor_worker::Native;

mod common;
use common::image;

const RESULTS: u64 = RAM_BASE + 0x1_0000;
const TESTDEV: u64 = 0x0a00_0000;

#[derive(Default)]
struct Seen {
    reads: AtomicU32,
    wrote: AtomicU32,
    fault: AtomicU64,
}

struct TestDevice(Arc<Seen>);

impl Bus for TestDevice {
    fn read(&mut self, address: u64, _size: u8, _now: u64) -> Option<u64> {
        (address == TESTDEV).then(|| {
            self.0.reads.fetch_add(1, SeqCst);
            41
        })
    }

    fn write(&mut self, address: u64, _size: u8, value: u64, _now: u64) -> bool {
        match address - TESTDEV {
            4 => self.0.wrote.store(value as u32, SeqCst),
            8 => self.0.fault.store(value, SeqCst),
            _ => return false,
        }
        true
    }
}

fn boot(mode: u64, count: u64) -> (Machine<Native>, Arc<Seen>) {
    let mut machine = Machine::new(
        Native::new().expect("a VM (run through sign-run.sh)"),
        2 << 20,
    )
    .unwrap();
    let seen = Arc::new(Seen::default());
    machine.attach(Box::new(TestDevice(seen.clone())));
    machine.load(RAM_BASE, image()).unwrap();
    linux::start(&mut machine.cpu, RAM_BASE, mode).unwrap();
    machine.cpu.set_reg_x1(count);
    (machine, seen)
}

trait SetX1 {
    fn set_reg_x1(&mut self, value: u64);
}

impl SetX1 for Native {
    fn set_reg_x1(&mut self, value: u64) {
        sweepersim_cpu::vcpu::Vcpu::set_reg(self, Reg::X(1), value).unwrap();
    }
}

fn result(machine: &mut Machine<Native>, index: u64) -> u64 {
    let at = (RESULTS + index * 8 - RAM_BASE) as usize;
    u64::from_le_bytes(machine.ram()[at..at + 8].try_into().unwrap())
}

#[test]
#[ignore = "creates a VM: run through sign-run.sh"]
fn mmio_timer_interrupt_wfi_and_power_off() {
    let (mut machine, seen) = boot(0, 0);
    let hz = machine.hz();
    let stop = machine.run_until(hz).unwrap();
    assert_eq!(
        stop,
        Stop::PowerOff,
        "guest fault syndrome {:#x}",
        seen.fault.load(SeqCst)
    );
    let out: Vec<u8> = machine.uart.tx.iter().map(|&(_, b)| b).collect();
    assert_eq!(
        String::from_utf8_lossy(&out),
        "hello from EL1\nthree timer interrupts\n"
    );
    assert_eq!(seen.wrote.load(SeqCst), 42);
    assert_eq!(result(&mut machine, 6), 41);
    assert_eq!(result(&mut machine, 3), 3, "interrupts");
    assert_eq!(
        result(&mut machine, 0),
        hz,
        "the guest's CNTFRQ is the machine's counter"
    );
    let (start, physical, end) = (
        result(&mut machine, 1),
        result(&mut machine, 2),
        result(&mut machine, 5),
    );
    let ms = hz / 1024;
    println!(
        "guest counter: start {start}, end {end} ({} us); CNTPCT at start {physical}",
        end * 1_000_000 / hz
    );
    println!("stats {:?}", machine.stats);
    assert!(start < hz / 100, "the counter starts near zero: {start}");
    assert!(
        end >= 3 * ms && end < 4 * ms,
        "three periods of guest time: {end}"
    );
    assert!(machine.stats.wfi >= 3 && machine.stats.idle_ticks > 2 * ms);
}

#[test]
#[ignore = "creates a VM: run through sign-run.sh"]
fn a_busy_guest_stops_at_the_deadline_and_time_stands_while_paused() {
    let (mut machine, _) = boot(1, 0);
    let hz = machine.hz();
    let mut late: Vec<u64> = Vec::new();
    for _ in 0..1000 {
        let deadline = machine.now() + hz / 2000; // 500 us
        assert_eq!(machine.run_until(deadline).unwrap(), Stop::Deadline);
        assert!(machine.now() >= deadline);
        late.push((machine.now() - deadline) * 1_000_000_000 / hz);
    }
    late.sort_unstable();
    println!(
        "500 us slices, overshoot ns: median {} p99 {} max {}",
        late[500], late[990], late[999]
    );
    assert!(late[500] < 100_000, "median overshoot {} ns", late[500]);

    // Paused: the host sleeps, the guest's counter does not move.
    let seen_by_guest = result(&mut machine, 5);
    let before = machine.now();
    std::thread::sleep(Duration::from_millis(300));
    assert_eq!(machine.now(), before);
    machine.run_for(hz / 1000).unwrap();
    let after = result(&mut machine, 5);
    let jumped_us = (after - seen_by_guest) * 1_000_000 / hz;
    println!("guest counter across a 300 ms pause and a 1 ms slice: +{jumped_us} us");
    assert!(jumped_us < 20_000, "the pause leaked into guest time");
    let apart = result(&mut machine, 2).abs_diff(after) * 1_000_000 / hz;
    println!("CNTPCT - CNTVCT after the pause: {apart} us");
    #[cfg(target_os = "macos")]
    println!("trapped system registers {}", machine.cpu.trapped_sys);

    // The board-level boundary.
    let at = machine.ticks() + hz / 1000;
    CpuBackend::run(&mut machine, Limit::Deadline(at)).unwrap();
    assert!(machine.ticks() >= at);
    assert!(CpuBackend::run(&mut machine, Limit::CodeBytes(1)).is_err());
}

#[test]
#[ignore = "creates a VM: run through sign-run.sh"]
fn an_idle_guest_jumps_from_event_to_event() {
    let run = || {
        let (mut machine, _) = boot(4, 0);
        let hz = machine.hz();
        let began = Instant::now();
        // Halfway between two ticks, so that the end does not fall on one.
        assert_eq!(machine.run_until(10 * hz + hz / 2048).unwrap(), Stop::Idle);
        (
            result(&mut machine, 3),
            machine.stats.wfi,
            machine.now() / hz,
            began.elapsed(),
        )
    };
    let (first, second) = (run(), run());
    println!("10 s of guest time, 1 ms tick: {first:?} and {second:?} (interrupts, WFIs, seconds, host time)");
    assert_eq!(first.2, second.2);
    // A busy host takes guest time while the guest handles a tick: a few may
    // still be outstanding at the end.
    for ticks in [first.0, second.0] {
        assert!((10_230..=10_240).contains(&ticks), "{ticks}");
    }
    assert!(
        first.3 < Duration::from_secs(10),
        "idle time was spent: {:?}",
        first.3
    );
}

#[test]
#[ignore = "creates a VM: run through sign-run.sh"]
fn a_second_machine_on_the_thread_is_refused() {
    let (_machine, _) = boot(0, 0);
    let why = Native::new().err().expect("one VM per process");
    assert!(why.to_string().contains("already has a VM"), "{why}");
}

/// The compute mode's loop, natively, for comparison under the same load.
fn native_compute(iterations: u64) -> u64 {
    let sum: u64;
    // SAFETY: registers only.
    unsafe {
        std::arch::asm!(
            "2:",
            "add {sum}, {sum}, {step}",
            "eor {step}, {step}, {sum}, lsr #3",
            "add {step}, {step}, #1",
            "subs {left}, {left}, #1",
            "b.ne 2b",
            left = inout(reg) iterations => _,
            sum = inout(reg) 0u64 => sum,
            step = inout(reg) 7u64 => _,
            options(nomem, nostack),
        );
    }
    sum
}

/// Numbers for the report, not a test of a threshold.
#[test]
#[ignore = "creates a VM: run through sign-run.sh"]
fn measure() {
    for round in 0..3 {
        let iterations = 1_000_000_000u64;
        let (mut machine, _) = boot(2, iterations);
        let began = Instant::now();
        assert_eq!(machine.run_until(u64::MAX).unwrap(), Stop::PowerOff);
        let host = began.elapsed().as_secs_f64();
        println!(
            "compute {round}: {:.3} s, {:.0} M instructions/s, result {:#x}",
            host,
            5.0 * iterations as f64 / host / 1e6,
            result(&mut machine, 7)
        );

        let native = Instant::now();
        assert_eq!(native_compute(iterations), result(&mut machine, 7));
        let native = native.elapsed().as_secs_f64();
        println!(
            "native {round}: {native:.3} s, {:.0} M instructions/s; guest/native time {:.3}",
            5.0 * iterations as f64 / native / 1e6,
            host / native
        );
        #[cfg(target_os = "macos")]
        {
            let in_guest = machine.cpu.exec_time_ns().unwrap() as f64 / 1e9;
            println!("compute {round}: {in_guest:.3} s of CPU time in the guest per the framework");
        }
        drop(machine);

        let reads = 200_000u64;
        let (mut machine, seen) = boot(3, reads);
        let began = Instant::now();
        assert_eq!(machine.run_until(u64::MAX).unwrap(), Stop::PowerOff);
        let host = began.elapsed();
        assert_eq!(u64::from(seen.reads.load(SeqCst)), reads);
        println!(
            "MMIO {round}: {} ns per read (exit, decode, device, entry); guest saw {} ns per read",
            host.as_nanos() / u128::from(reads),
            (result(&mut machine, 5) - result(&mut machine, 1)) * 1_000_000_000
                / machine.hz()
                / reads
        );
    }
}

/// The watchdog is not armed again while an earlier arrangement stands. No
/// deadline may be lost by that: many slices of every length, most of them
/// shorter than an exit takes, of a guest that never leaves by itself and of
/// one that leaves all the time.
#[test]
#[ignore = "creates a VM: run through sign-run.sh"]
fn no_deadline_is_lost_over_many_entries() {
    // A lost deadline leaves the guest running for ever.
    let done = Arc::new(AtomicU32::new(0));
    let finished = done.clone();
    std::thread::spawn(move || {
        std::thread::sleep(Duration::from_secs(120));
        if finished.load(SeqCst) == 0 {
            eprintln!("a deadline was lost: the guest ran on for two minutes");
            std::process::abort();
        }
    });
    const SLICES: u64 = 200_000;
    for (mode, what) in [(1, "busy"), (3, "reading a device")] {
        let (mut machine, _) = boot(mode, u64::MAX);
        let us = machine.hz() / 1_000_000;
        let mut late = 0;
        for n in 0..SLICES {
            let deadline = machine.now() + us * (1 + n * 7919 % 40);
            assert_eq!(machine.run_until(deadline).unwrap(), Stop::Deadline);
            assert!(machine.now() >= deadline, "{what}: slice {n}");
            late += u64::from(machine.now() - deadline > 1000 * us);
        }
        println!(
            "{what}: {late} of {SLICES} slices more than 1 ms late, {:?}",
            machine.stats
        );
        // Only a host that takes the CPU away delays one so long.
        assert!(late < SLICES / 100, "{what}: {late}");
    }
    done.store(1, SeqCst);
}
