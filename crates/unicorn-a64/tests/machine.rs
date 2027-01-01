// SPDX-License-Identifier: GPL-2.0-only
//! Bare-metal guests of our own on the emulated CPU. Ignored by default: they
//! need the libraries of `tools/unicorn/build.sh`:
//!
//! `SWEEPERSIM_UNICORN_DIR=.work/unicorn/macos cargo test --release -p sweepersim-unicorn-a64 -- --ignored`

use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering::SeqCst};
use std::sync::Arc;
use sweepersim_cpu::{Bus, GuestRam};
use sweepersim_hypervisor_worker::linux;
use sweepersim_hypervisor_worker::machine::{Machine, Stats, Stop, RAM_BASE};
use sweepersim_unicorn_a64::{Engine, Settings, Unicorn};

#[path = "../../hypervisor-worker/tests/common/peripherals.rs"]
mod peripherals;

const BARE: &[u8] = include_bytes!("guests/bare.bin");
const RK3308: &[u8] = include_bytes!("guests/rk3308.bin");
const PAGES: &[u8] = include_bytes!("guests/pages.bin");
const POLL: &[u8] = include_bytes!("guests/poll.bin");
const DMA: &[u8] = include_bytes!("guests/dma.bin");

const RESULTS: u64 = RAM_BASE + 0x1_0000;
const TESTDEV: u64 = 0x0a00_0000;

fn engine(settings: Settings) -> Engine {
    let directory = std::env::var_os("SWEEPERSIM_UNICORN_DIR")
        .map(PathBuf::from)
        .expect("SWEEPERSIM_UNICORN_DIR: where tools/unicorn/build.sh put the libraries");
    // Tests run in their crate's folder; the variable is given from the top.
    let top = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let unicorn = Unicorn::open(&top.join(directory).join("a64")).unwrap();
    Engine::new(unicorn, settings).unwrap()
}

/// `image` at the start of RAM, entered with `mode` in X0.
fn boot(settings: Settings, image: &[u8], mode: u64) -> Machine<Engine> {
    let mut machine = Machine::new(engine(settings), 2 << 20).unwrap();
    machine.load(RAM_BASE, image).unwrap();
    linux::start(&mut machine.cpu, RAM_BASE, mode).unwrap();
    machine
}

/// The `N` words from [`RESULTS`] on.
fn results<const N: usize>(machine: &mut Machine<Engine>) -> [u64; N] {
    let at = (RESULTS - RAM_BASE) as usize;
    let ram = machine.ram();
    std::array::from_fn(|n| u64::from_le_bytes(ram[at + 8 * n..at + 8 * n + 8].try_into().unwrap()))
}

/// A register that reads 41 and remembers what was written beside it.
#[derive(Default)]
struct Seen {
    wrote: AtomicU32,
    fault: AtomicU64,
}

struct TestDevice(Arc<Seen>);

impl Bus for TestDevice {
    fn read(&mut self, address: u64, _size: u8, _now: u64) -> Option<u64> {
        (address == TESTDEV).then_some(41)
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

#[test]
#[ignore = "needs the AArch64 Unicorn"]
fn mmio_timer_interrupt_wfi_and_power_off() {
    let mut machine = boot(Settings::default(), BARE, 0);
    let seen = Arc::new(Seen::default());
    machine.attach(Box::new(TestDevice(seen.clone())));
    let hz = machine.hz();
    let stop = machine.run_until(hz).unwrap();
    let fault = seen.fault.load(SeqCst);
    assert_eq!(stop, Stop::PowerOff, "guest fault syndrome {fault:#x}");
    let said: Vec<u8> = machine.uart.tx.iter().map(|&(_, byte)| byte).collect();
    assert_eq!(
        String::from_utf8_lossy(&said),
        "hello from EL1\nthree timer interrupts\n"
    );
    assert_eq!(seen.wrote.load(SeqCst), 42);
    let [frequency, start, _, interrupts, _, end, read] = results(&mut machine);
    assert_eq!((frequency, interrupts, read), (hz, 3, 41));
    // Three periods of a timer of 1/1024 s.
    let period = hz / 1024;
    assert!(start < hz / 100 && end >= 3 * period && end < 4 * period);
    assert!(machine.stats.wfi >= 3 && machine.stats.idle_ticks > 2 * period);
}

#[test]
#[ignore = "needs the AArch64 Unicorn"]
fn a_busy_guest_stops_at_the_deadline() {
    let mut machine = boot(Settings::default(), BARE, 1);
    let hz = machine.hz();
    for _ in 0..100 {
        let deadline = machine.now() + hz / 2000;
        assert_eq!(machine.run_until(deadline).unwrap(), Stop::Deadline);
        // Late by the block of code the guest was in, no more.
        assert!(machine.now() >= deadline && machine.now() <= deadline + 1);
    }
}

#[test]
#[ignore = "needs the AArch64 Unicorn"]
fn an_idle_guest_jumps_from_event_to_event() {
    let mut machine = boot(Settings::default(), BARE, 4);
    let hz = machine.hz();
    // Halfway between two ticks of the guest's, so the end does not fall on one.
    assert_eq!(machine.run_until(10 * hz + hz / 2048).unwrap(), Stop::Idle);
    let [_, _, _, interrupts] = results(&mut machine);
    assert!((10_239..=10_240).contains(&interrupts), "{interrupts}");
}

/// What a run leaves behind: the guest's memory, the counter and what the
/// machine counted.
fn traces(mode: u64) -> (Vec<u8>, u64, Stats) {
    let mut machine = boot(Settings::default(), BARE, mode);
    let hz = machine.hz();
    for slice in 1..=200 {
        machine.run_until(slice * hz / 2000).unwrap();
    }
    (machine.ram().to_vec(), machine.now(), machine.stats)
}

#[test]
#[ignore = "needs the AArch64 Unicorn"]
fn two_runs_are_alike() {
    // Busy, and woken by a timer.
    for mode in [1, 4] {
        assert_eq!(traces(mode), traces(mode), "mode {mode}");
    }
}

#[test]
#[ignore = "needs the AArch64 Unicorn"]
fn a_guest_uses_the_rk3308_peripherals() {
    peripherals::a_guest_uses_the_peripherals(engine(Settings::default()), RK3308);
}

#[test]
#[ignore = "needs the AArch64 Unicorn"]
fn an_invalidation_by_address_takes_that_guest_page_alone() {
    const TABLES: u64 = RAM_BASE + 0x2_0000;
    const FRAMES: u64 = RAM_BASE + 0x10_0000;
    let mut machine = boot(Settings::default(), PAGES, 0);
    let mut put = |at: u64, word: u64| machine.load(at, &word.to_le_bytes()).unwrap();
    let normal = 1 << 2 | 3 << 8 | 1 << 10; // attribute 1, shareable, accessed
    put(TABLES, 1 | 1 << 10); // devices
    put(TABLES + 8, RAM_BASE | 1 | normal);
    put(TABLES + 16, (TABLES + 0x1000) | 3);
    put(TABLES + 0x1000, (TABLES + 0x2000) | 3);
    put(TABLES + 0x2000, FRAMES | 3 | normal);
    for (n, value) in [(0, 1), (1, 2)] {
        let frame = FRAMES + n * 0x1000;
        put(frame, value);
        // movz x0, #value; ret
        put(frame + 0x800, 0xd280_0000 | value << 5 | 0xd65f_03c0 << 32);
    }
    let hz = machine.hz();
    assert_eq!(machine.run_until(hz).unwrap(), Stop::PowerOff);
    // Read and call; kept, the next page being another; gone, and the code too.
    assert_eq!(results(&mut machine), [1, 1, 1, 2, 2]);
}

/// Where the dma guest's function lies.
const FUNCTION: u64 = RAM_BASE + 0x1000;

/// `movz x0, #value; ret`.
fn returns(value: u64) -> [u8; 8] {
    (0xd280_0000 | value << 5 | 0xd65f_03c0 << 32).to_le_bytes()
}

/// A bus master that, `after` ticks from being asked, copies a function
/// returning 2 over the one the guest has run.
struct Copier {
    after: u64,
    due: Option<u64>,
    now: u64,
}

impl Bus for Copier {
    fn read(&mut self, _address: u64, _size: u8, _now: u64) -> Option<u64> {
        None
    }

    fn write(&mut self, address: u64, _size: u8, _value: u64, now: u64) -> bool {
        (self.due, self.now) = (Some(now + self.after), now);
        address == TESTDEV + 4
    }

    fn advance(&mut self, now: u64) {
        self.now = now;
    }

    fn next_event(&self) -> Option<u64> {
        self.due.filter(|&at| at > self.now)
    }

    fn transfer(&mut self, ram: &mut GuestRam) {
        if self.due.is_some_and(|at| at <= self.now) {
            self.due = None;
            assert!(ram.write(FUNCTION, &returns(2)));
        }
    }
}

#[test]
#[ignore = "needs the AArch64 Unicorn"]
fn code_that_a_bus_master_overwrites_is_not_run_again() {
    // At once, while the guest's store is served; and later, between two looks.
    for after in [0, 24_000] {
        let mut machine = boot(Settings::default(), DMA, 0);
        machine.load(FUNCTION, &returns(1)).unwrap();
        machine.attach(Box::new(Copier {
            after,
            due: None,
            now: 0,
        }));
        let hz = machine.hz();
        let stop = machine.run_until(hz / 100).unwrap();
        assert_eq!(stop, Stop::PowerOff, "copied after {after} ticks");
        assert_eq!(results(&mut machine), [1, 2]);
    }
}

/// The pin of the poll guest rises between two turns of its second thread.
const RISES: u64 = 530_000;

struct Pin;

impl Bus for Pin {
    fn read(&mut self, address: u64, _size: u8, now: u64) -> Option<u64> {
        (address == TESTDEV).then(|| u64::from(now >= RISES))
    }

    fn write(&mut self, _address: u64, _size: u8, _value: u64, _now: u64) -> bool {
        false
    }
}

#[test]
#[ignore = "needs the AArch64 Unicorn"]
fn a_polling_thread_is_passed_over_and_nothing_else_moves() {
    let run = |poll_step| {
        let settings = Settings {
            poll_step,
            ..Settings::default()
        };
        let mut machine = boot(settings, POLL, 0);
        machine.attach(Box::new(Pin));
        let hz = machine.hz();
        assert_eq!(machine.run_until(hz).unwrap(), Stop::PowerOff);
        results::<6>(&mut machine)
    };
    let (plain, skipped) = (run(0), run(2400));
    for [seen, late, ..] in [plain, skipped] {
        // Seen within a step and one round of five calls.
        assert!(seen >= RISES && seen <= RISES + 2400 + 240, "{seen}");
        assert!(late <= 2, "a timer {late} ticks late");
    }
    // As many interrupts, the same work for the other thread, fewer calls.
    let [_, _, interrupts, shortest, longest, calls] = plain;
    assert_eq!(skipped[2], interrupts);
    assert!(skipped[3].abs_diff(shortest) <= 2 && skipped[4].abs_diff(longest) <= 2);
    assert!(skipped[5] * 4 < calls, "{} of {calls} calls", skipped[5]);
}

/// The checked-in guests are what their sources give; asked where the Xcode
/// tools' assembler is there to tell.
#[cfg(target_os = "macos")]
#[test]
fn the_checked_in_guests_are_those_of_their_sources() {
    let script = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/guests/build.py");
    let checked = std::process::Command::new("python3")
        .args([script, "--check"])
        .output()
        .unwrap();
    let said = String::from_utf8_lossy(&checked.stderr);
    assert!(checked.status.success(), "{said}");
}
