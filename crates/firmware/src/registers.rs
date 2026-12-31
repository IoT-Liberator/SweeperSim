// SPDX-License-Identifier: Apache-2.0
//! The types of `include/sweepersim_registers.h`. A register library drives the
//! registers of an emulated chip in place of that chip's firmware. The header
//! says what each function and field means.

use core::ffi::c_void;
use core::ops::Deref;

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

/// The bus of one step, borrowed for that step: the caller of [`Bus::of`]
/// promises not to keep it.
pub struct Bus<'a>(&'a RegisterBus);

impl<'a> Bus<'a> {
    /// `None` for a null pointer or another version of the bus.
    ///
    /// # Safety
    /// `bus` is null or what the running step was given, and the `Bus` is not
    /// kept after that step.
    pub unsafe fn of(bus: *const RegisterBus) -> Option<Self> {
        // SAFETY: null, or the running step's bus by the caller's promise.
        let bus = unsafe { bus.as_ref() }?;
        (bus.version == VERSION && bus.size as usize >= size_of::<RegisterBus>())
            .then_some(Self(bus))
    }

    /// The register at `address`, `width` 1, 2 or 4 bytes wide.
    pub fn load(&self, address: u32, width: u32) -> Result<u32, i32> {
        let mut value = 0;
        // SAFETY: `of` was given the bus of the step that is still running.
        match unsafe { (self.0.read)(self.0.context, address, width, &mut value) } {
            0 => Ok(value),
            error => Err(error),
        }
    }

    pub fn store(&self, address: u32, width: u32, value: u32) -> Result<(), i32> {
        // SAFETY: as in `load`.
        match unsafe { (self.0.write)(self.0.context, address, width, value) } {
            0 => Ok(()),
            error => Err(error),
        }
    }
}

impl Deref for Bus<'_> {
    type Target = RegisterBus;
    fn deref(&self) -> &RegisterBus {
        self.0
    }
}
