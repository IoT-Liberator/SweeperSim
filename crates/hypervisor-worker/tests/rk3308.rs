// SPDX-License-Identifier: MIT OR Apache-2.0
//! A bare guest (`rk3308_guest.S`) that uses the RK3308's peripherals at their
//! real addresses, on the real hypervisor. Ignored by default like `bare.rs`:
//! run through `sign-run.sh`.
//!
//! The guest sleeps in WFI between steps, where its time jumps to the deadline.
//! While it executes its counter follows host time, so the deadlines are far.

#![cfg(any(
    all(target_os = "macos", target_arch = "aarch64"),
    all(target_os = "linux", target_arch = "aarch64")
))]

use std::collections::BTreeMap;
use std::fs::File;
use std::io::{Seek, SeekFrom, Write};
use std::sync::{Arc, Mutex};
use sweepersim_chip_rockchip_rk3308::{I2cDevice, Nand, Pin, Pwm};
use sweepersim_hypervisor_worker::machine::{Machine, Stop};
use sweepersim_hypervisor_worker::{linux, rk3308, Native};

#[cfg(target_vendor = "apple")]
macro_rules! label {
    ($name:literal) => {
        concat!("_", $name)
    };
}
#[cfg(not(target_vendor = "apple"))]
macro_rules! label {
    ($name:literal) => {
        $name
    };
}

std::arch::global_asm!(
    ".text",
    ".p2align 11",
    concat!(".globl ", label!("rk3308_guest_start")),
    concat!(label!("rk3308_guest_start"), ":"),
    include_str!("rk3308_guest.S"),
    concat!(".globl ", label!("rk3308_guest_end")),
    concat!(label!("rk3308_guest_end"), ":"),
);

unsafe extern "C" {
    static rk3308_guest_start: u8;
    static rk3308_guest_end: u8;
}

fn image() -> &'static [u8] {
    // SAFETY: two labels around one block of the text section.
    unsafe {
        let start = std::ptr::addr_of!(rk3308_guest_start);
        let end = std::ptr::addr_of!(rk3308_guest_end);
        std::slice::from_raw_parts(start, end as usize - start as usize)
    }
}

const RESULTS: usize = 0x1_0000;
const ENTRY: u64 = rk3308::RAM_BASE + 0x2000;

#[derive(Clone, Default)]
struct Sensor {
    registers: Arc<Mutex<BTreeMap<u8, u8>>>,
    at: u8,
    addressed: bool,
}

impl I2cDevice for Sensor {
    fn start(&mut self, _read: bool) {
        self.addressed = false;
    }
    fn write(&mut self, byte: u8, _now: u64) -> bool {
        if self.addressed {
            self.registers.lock().unwrap().insert(self.at, byte);
        } else {
            self.at = byte;
            self.addressed = true;
        }
        true
    }
    fn read(&mut self, _now: u64) -> u8 {
        let registers = self.registers.lock().unwrap();
        registers.get(&self.at).copied().unwrap_or(0)
    }
    fn stop(&mut self) {}
}

fn result(machine: &mut Machine<Native>, index: usize) -> u64 {
    let at = RESULTS + index * 8;
    u64::from_le_bytes(machine.ram()[at..at + 8].try_into().unwrap())
}

/// A chip whose first page holds `data` and `spare` where the driver keeps its
/// own bytes; the rest of the file is a hole.
fn flash(data: &[u8], spare: &[u8]) -> Nand {
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("guest.nand");
    let mut file = File::options()
        .read(true)
        .write(true)
        .create(true)
        .truncate(true)
        .open(&path)
        .unwrap();
    file.set_len(2048 * 64 * (2048 + 64)).unwrap();
    file.write_all(data).unwrap();
    file.seek(SeekFrom::Start(2048 + 2)).unwrap();
    file.write_all(spare).unwrap();
    std::fs::remove_file(path).unwrap();
    Nand::new(file).unwrap()
}

#[test]
fn the_boot_loader_leaves_the_32_khz_clock_running() {
    let mut chip = sweepersim_chip_rockchip_rk3308::Rk3308::new();
    rk3308::boot_loader(&mut chip);
    // CLKSEL_CON2 bits 9:8 select the fractional divider, CON3 holds 64/46875.
    assert_eq!(chip.read(0xff50_0108, 4).map(|v| v >> 8 & 3), Some(2));
    assert_eq!(chip.read(0xff50_010c, 4), Some(64 << 16 | 46875));
}

#[test]
#[ignore = "creates a VM: run through sign-run.sh"]
fn a_guest_uses_gpio_pwm_adc_i2c_and_a_uart_at_their_real_addresses() {
    let (mut machine, chip) = rk3308::machine(
        Native::new().expect("a VM (run through sign-run.sh)"),
        2 << 20,
    )
    .unwrap();
    let sensor = Sensor::default();
    sensor.registers.lock().unwrap().insert(0x75, 0x71);
    let registers = sensor.registers.clone();
    let (input, output) = (Pin::new(0, 'A', 2), Pin::new(0, 'A', 5));
    {
        let mut chip = chip.lock().unwrap();
        chip.attach_i2c(0, 0x68, Box::new(sensor));
        chip.set_adc(3, 900);
        chip.attach_nand(flash(b"page", b"meta"));
        chip.drive(input, Some(false));
    }
    machine.load(ENTRY, image()).unwrap();
    linux::start(&mut machine.cpu, ENTRY, 0).unwrap();

    // Guest time to reach the next WFI in. It costs no host time once there,
    // and a host that takes the CPU away for a while only uses some of it.
    let slice = machine.hz() * 10;
    let settle = |machine: &mut Machine<Native>| {
        let stop = machine.run_for(slice).unwrap();
        let fault = result(machine, 7);
        assert_eq!((stop, fault), (Stop::Idle, 0), "the guest is not waiting");
    };
    let sent = || -> String {
        let bytes = chip.lock().unwrap().uart_take(2);
        bytes.iter().map(|&(_, b)| char::from(b)).collect()
    };

    settle(&mut machine);
    assert_eq!(sent(), "ready\n");
    assert_eq!(result(&mut machine, 0), 0b101, "GPIO high, low, high");
    assert_eq!(result(&mut machine, 1), 512, "ADC, after an interrupt");
    assert_eq!(result(&mut machine, 2), 512, "ADC, while the guest spins");
    assert_eq!(result(&mut machine, 3), 0x71, "I2C register read");
    assert_eq!(
        result(&mut machine, 4) & 0x44,
        0x04,
        "I2C write acknowledged"
    );
    assert_eq!(registers.lock().unwrap().get(&0x20), Some(&0x5a));
    assert_eq!(
        result(&mut machine, 5),
        u64::from(u32::from_le_bytes(*b"page"))
    );
    assert_eq!(
        result(&mut machine, 6),
        u64::from(u32::from_le_bytes(*b"meta"))
    );
    assert_eq!(
        chip.lock().unwrap().pwm(5),
        Pwm {
            enabled: true,
            period_ns: 50_000,
            duty_ns: 12_500,
            inverted: false
        }
    );

    // The output follows the input, through the pin interrupt.
    for level in [false, true, false, true] {
        chip.lock().unwrap().drive(input, Some(level));
        settle(&mut machine);
        assert_eq!(chip.lock().unwrap().pin(output), Some(level));
    }

    assert!(chip.lock().unwrap().uart_listening(2));
    chip.lock().unwrap().uart_receive(2, b"robot");
    settle(&mut machine);
    assert_eq!(sent(), "robot");
    chip.lock().unwrap().uart_receive(2, b"q");
    assert_eq!(machine.run_for(slice).unwrap(), Stop::PowerOff);
}
