//! A test library for both slots, using the board I/O extension. It drives
//! straight with every actuator on once Start is pressed; Dock stops the
//! wheels, and Spot enables charging.
#![allow(dead_code)]

#[path = "../../src/sil_contract.rs"]
mod abi;

use abi::io::{Board, Outputs, CHARGE_ENABLE};
use abi::{Actuation, Sensors, DUTY};
use std::ffi::c_void;

#[derive(Default)]
struct State {
    role: u32,
    keys: u32,
    drive: bool,
    charge: bool,
}

#[no_mangle]
pub extern "C" fn s50_sil_v1_create(_abi: u32, role: u32) -> *mut c_void {
    Box::into_raw(Box::new(State { role, ..State::default() })).cast()
}

#[no_mangle]
pub unsafe extern "C" fn s50_sil_v1_step(_: *mut c_void, _: *const Sensors, _: *const Actuation, _: *mut Actuation) -> i32 {
    1
}

#[no_mangle]
pub unsafe extern "C" fn s50_sil_io_v1_step(
    ctx: *mut c_void,
    sensors: *const Sensors,
    board: *const Board,
    _request: *const Actuation,
    requested: *const Outputs,
    result: *mut Actuation,
    outputs: *mut Outputs,
) -> i32 {
    let (state, s, board) = unsafe { (&mut *ctx.cast::<State>(), &*sensors, &*board) };
    let (result, outputs) = unsafe { (&mut *result, &mut *outputs) };
    assert_eq!(board.size as usize, std::mem::size_of::<Board>());
    let pressed = s.keys & !state.keys;
    state.keys = s.keys;
    if pressed & 1 != 0 {
        state.drive = true;
    }
    if pressed & 2 != 0 {
        state.drive = false;
    }
    if pressed & 4 != 0 {
        state.charge = true;
    }
    if state.role == 2 {
        outputs.scanner = 0.7;
        return 0;
    }
    assert_eq!(unsafe { (*requested).scanner }, 0.7);
    result.flags = DUTY;
    if state.drive {
        result.duty = [0.35; 2];
        (outputs.main_brush, outputs.side_brush, outputs.fan) = (0.5, -0.5, 0.6);
        outputs.led = [1.0, 0.5, 0.0, 0.0];
    }
    if state.charge {
        outputs.flags = CHARGE_ENABLE;
        outputs.charge_current_a = 1.472;
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn s50_sil_v1_destroy(ctx: *mut c_void) {
    drop(unsafe { Box::from_raw(ctx.cast::<State>()) });
}
