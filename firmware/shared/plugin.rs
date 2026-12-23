// SPDX-License-Identifier: Apache-2.0
// Three ABI v1 callbacks plus an optional board identity query.
use sweepersim_fw_kernel::abi::{Actuation, Sensors, ABI};
use std::ffi::c_void;
use std::panic::{catch_unwind, AssertUnwindSafe};

#[no_mangle]
pub extern "C" fn sweepersim_fw_profile_v1() -> u32 {
    BOARD.profile().id
}

#[no_mangle]
pub extern "C" fn s50_sil_v1_create(abi: u32, role: u32) -> *mut c_void {
    if abi != ABI {
        return std::ptr::null_mut();
    }
    catch_unwind(|| Controller::new(BOARD, role).map(|c| Box::into_raw(Box::new(c)).cast()))
        .ok()
        .flatten()
        .unwrap_or(std::ptr::null_mut())
}

/// # Safety
/// All arguments must denote valid, disjoint ABI v1 objects throughout the call.
/// A context has only one caller at a time.
#[no_mangle]
pub unsafe extern "C" fn s50_sil_v1_step(
    ctx: *mut c_void,
    sensors: *const Sensors,
    request: *const Actuation,
    result: *mut Actuation,
) -> i32 {
    if ctx.is_null() || sensors.is_null() || request.is_null() || result.is_null() {
        return 1;
    }
    catch_unwind(AssertUnwindSafe(|| {
        let context = unsafe { &mut *ctx.cast::<Controller>() };
        match context.step(unsafe { &*sensors }, unsafe { &*request }) {
            Ok(out) => {
                unsafe { result.write(out) };
                0
            }
            Err(_) => 2,
        }
    }))
    .unwrap_or(3)
}

/// The board I/O extension (`--features board-io`): the same controller,
/// which also turns the scanner and charges when the station is there. The
/// host calls this instead of `s50_sil_v1_step` when it is exported.
///
/// # Safety
/// As for `s50_sil_v1_step`, with the extension's objects.
#[cfg(feature = "board-io")]
#[no_mangle]
pub unsafe extern "C" fn s50_sil_io_v1_step(
    ctx: *mut c_void,
    sensors: *const Sensors,
    board: *const sweepersim_fw_kernel::abi::io::Board,
    request: *const Actuation,
    _requested: *const sweepersim_fw_kernel::abi::io::Outputs,
    result: *mut Actuation,
    outputs: *mut sweepersim_fw_kernel::abi::io::Outputs,
) -> i32 {
    use sweepersim_fw_kernel::abi::io::{CHARGE_ENABLE, DOCK_PILOT, DOCK_PRESENT};
    if board.is_null() || outputs.is_null() {
        return 1;
    }
    let status = unsafe { s50_sil_v1_step(ctx, sensors, request, result) };
    if status != 0 {
        return status;
    }
    let (board, outputs) = unsafe { (&*board, &mut *outputs) };
    // Read from the AP slot only.
    outputs.scanner = 0.7;
    // Acted on from the MCU slot only.
    if board.flags & (DOCK_PRESENT | DOCK_PILOT) != 0 {
        outputs.flags = CHARGE_ENABLE;
        outputs.charge_current_a = 1.472;
    }
    0
}

/// # Safety
/// Destroy a successful create exactly once after the last step completes.
#[no_mangle]
pub unsafe extern "C" fn s50_sil_v1_destroy(ctx: *mut c_void) {
    if !ctx.is_null() {
        unsafe {
            drop(Box::from_raw(ctx.cast::<Controller>()));
        }
    }
}
