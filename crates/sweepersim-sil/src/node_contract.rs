// SPDX-License-Identifier: Apache-2.0
//! Native processor bus, v1. The engine and device modules share it.
//! Calls are synchronous. Nothing borrowed from the host survives step().
use core::ffi::c_void;

pub const NODE_ABI: u32 = 1;
pub const READY: i32 = 1;
pub const MCU: u32 = 1;
pub const AP: u32 = 2;
pub const DIRECT_AP: u32 = 3;
pub const AUXILIARY: u32 = 4;
pub const S50: u32 = 1;
pub const K10_PLUS: u32 = 3;

/// One processor's local MMIO window during [ticks,ticks + budget).
/// Use byte widths 1, 2 or 4. The owner defines its own clock and registers.
#[repr(C)]
pub struct NodeBusV1 {
    pub abi: u32,
    pub size: u32,
    pub profile: u32,
    pub role: u32,
    pub hz: u32,
    pub budget: u32,
    pub ticks: u64,
    #[doc(hidden)]
    pub context: *mut c_void,
    #[doc(hidden)]
    pub read: unsafe extern "C" fn(*mut c_void, u32, u32, *mut u32) -> i32,
    #[doc(hidden)]
    pub write: unsafe extern "C" fn(*mut c_void, u32, u32, u32) -> i32,
}

impl NodeBusV1 {
    /// The caller of step guarantees a live bus throughout this borrow.
    pub fn load(&self, addr: u32, width: u32) -> Result<u32, i32> {
        let mut v = 0;
        match unsafe { (self.read)(self.context, addr, width, &mut v) } {
            0 => Ok(v),
            e => Err(e),
        }
    }

    pub fn store(&self, addr: u32, width: u32, v: u32) -> Result<(), i32> {
        match unsafe { (self.write)(self.context, addr, width, v) } {
            0 => Ok(()),
            e => Err(e),
        }
    }
}
