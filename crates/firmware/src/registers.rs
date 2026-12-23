// SPDX-License-Identifier: Apache-2.0
//! The types of `include/sweepersim_registers.h`. A register library drives the
//! registers of an emulated chip in place of that chip's firmware. The header
//! says what each function and field means.

use core::ffi::c_void;

/// `SWEEPERSIM_REGISTER_BUS_VERSION`.
pub const VERSION: u32 = 1;
/// `SWEEPERSIM_REGISTER_LIBRARY_READY`, returned by the step function.
pub const READY: i32 = 1;
/// `SWEEPERSIM_PROFILE_S50`.
pub const PROFILE_S50: u32 = 1;
/// `SWEEPERSIM_ROLE_MCU`.
pub const ROLE_MCU: u32 = 1;
/// `SWEEPERSIM_ROLE_AP`.
pub const ROLE_AP: u32 = 2;
/// `SWEEPERSIM_ROLE_DIRECT_AP`.
pub const ROLE_DIRECT_AP: u32 = 3;

structs! {
    "SweeperSimRegisterBus" RegisterBus {
        version: u32,
        size: u32,
        profile: u32,
        role: u32,
        hz: u32,
        budget: u32,
        ticks: u64,
        context: *mut c_void,
        read: unsafe extern "C" fn(*mut c_void, u32, u32, *mut u32) -> i32,
        write: unsafe extern "C" fn(*mut c_void, u32, u32, u32) -> i32,
    }
}
