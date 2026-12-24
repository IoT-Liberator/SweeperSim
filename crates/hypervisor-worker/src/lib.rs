// SPDX-License-Identifier: Apache-2.0
//! Virtualised ARM guests with the simulator's own devices and clock. No
//! Unicorn and no GPL code; see this crate's README.md.

pub mod devices;
pub mod fdt;
#[cfg(all(target_os = "macos", target_arch = "aarch64"))]
pub mod hvf;
#[cfg(all(target_os = "linux", target_arch = "aarch64"))]
pub mod kvm;
pub mod linux;
pub mod machine;
pub mod rk3308;
pub mod serve;
pub mod watchdog;
pub mod wired;
pub mod wiring;

fn watchdog_priority() {
    #[cfg(all(target_os = "macos", target_arch = "aarch64"))]
    hvf::watchdog_priority();
}

#[cfg(all(target_os = "macos", target_arch = "aarch64"))]
pub type Native = hvf::Hvf;
#[cfg(all(target_os = "linux", target_arch = "aarch64"))]
pub type Native = kvm::Kvm;

/// What this host's hypervisor offers this process.
pub fn host() -> sweepersim_cpu::Host {
    #[cfg(all(target_os = "macos", target_arch = "aarch64"))]
    let (present, el1_32) = (hvf::available(), false);
    #[cfg(all(target_os = "linux", target_arch = "aarch64"))]
    let (present, el1_32) = kvm::probe();
    #[cfg(not(any(
        all(target_os = "macos", target_arch = "aarch64"),
        all(target_os = "linux", target_arch = "aarch64")
    )))]
    let (present, el1_32) = (false, false);
    sweepersim_cpu::probe_host(present, el1_32)
}
