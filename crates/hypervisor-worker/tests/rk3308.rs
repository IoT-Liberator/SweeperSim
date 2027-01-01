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

use sweepersim_hypervisor_worker::{rk3308, Native};

#[path = "common/peripherals.rs"]
mod peripherals;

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
    let cpu = Native::new().expect("a VM (run through sign-run.sh)");
    peripherals::a_guest_uses_the_peripherals(cpu, image());
}
