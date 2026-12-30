// SPDX-License-Identifier: GPL-2.0-only
//! ARM physical timer instruction hooks for the single-core R16 runner.
//! The worker and Unicorn access the shared state on the same emulation thread.

use std::ffi::{c_int, c_void};
use std::slice;

#[repr(C)]
pub struct TimerState {
    value: u64,
    control: u32,
    deadline: u64,
    calls: u64,
}

struct Hook {
    state: *mut TimerState,
    opcode: u32,
    r0: c_int,
    pc: c_int,
    handle: usize,
}

// The boxed slice never moves after its elements are handed to Unicorn.
struct TimerHooks {
    hooks: Box<[Hook]>,
}

extern "C" {
    fn uc_hook_add(
        uc: *mut c_void,
        handle: *mut usize,
        kind: c_int,
        callback: *mut c_void,
        data: *mut c_void,
        begin: u64,
        end: u64,
        ...
    ) -> c_int;
    fn uc_hook_del(uc: *mut c_void, handle: usize) -> c_int;
    fn uc_reg_read(uc: *mut c_void, reg: c_int, value: *mut u32) -> c_int;
    fn uc_reg_write(uc: *mut c_void, reg: c_int, value: *const u32) -> c_int;
    fn uc_emu_stop(uc: *mut c_void) -> c_int;
}

fn counter_read(op: u32) -> bool {
    op & 0xFFF00FFF == 0xEC500F0E
}

fn timer_opcode(op: u32) -> bool {
    counter_read(op) || matches!(op & 0xFFEFFFFF, 0xEE0E3F32 | 0xEE0E0F12)
}

unsafe extern "C" fn access(uc: *mut c_void, pc: u64, _size: u32, data: *mut c_void) {
    let hook = &*data.cast::<Hook>();
    let state = &mut *hook.state;
    let op = hook.opcode;
    state.calls = state.calls.wrapping_add(1);
    state.value = state.value.wrapping_add(48);

    let mut value = 0u32;
    let ok = if counter_read(op) {
        let low = hook.r0 + ((op >> 12) & 15) as c_int;
        let high = hook.r0 + ((op >> 16) & 15) as c_int;
        uc_reg_write(uc, low, &(state.value as u32)) == 0
            && uc_reg_write(uc, high, &((state.value >> 32) as u32)) == 0
    } else if op == 0xEE0E0F12 {
        let ok = uc_reg_read(uc, hook.r0, &mut value) == 0;
        if ok {
            state.deadline = state.value.wrapping_add(u64::from(value));
        }
        ok
    } else if op == 0xEE1E0F12 {
        // CNTP_TVAL: what is left to the deadline, negative once it has passed.
        uc_reg_write(uc, hook.r0, &(state.deadline.wrapping_sub(state.value) as u32)) == 0
    } else if op == 0xEE1E3F32 {
        value = state.control | if state.value >= state.deadline { 4 } else { 0 };
        uc_reg_write(uc, hook.r0 + 3, &value) == 0
    } else {
        let ok = uc_reg_read(uc, hook.r0 + 3, &mut value) == 0;
        if ok {
            state.control = value & 3;
        }
        ok
    };

    let next = (pc as u32).wrapping_add(4);
    if !ok || uc_reg_write(uc, hook.pc, &next) != 0 {
        uc_emu_stop(uc);
    }
}

/// Install exact-address code hooks without modifying guest text. The caller
/// supplies the enum values from the Python bindings for the pinned Unicorn.
/// The image is borrowed only during installation. State and the returned
/// allocation must remain alive until Unicorn has closed the engine.
#[no_mangle]
pub unsafe extern "C" fn install_timer(
    uc: *mut c_void,
    state: *mut TimerState,
    image: *const u8,
    len: usize,
    hook_code: c_int,
    r0: c_int,
    pc: c_int,
    out: *mut *mut c_void,
) -> c_int {
    let mut addresses = Vec::new();
    let mut hooks = Vec::new();
    for (index, word) in slice::from_raw_parts(image, len).chunks_exact(4).enumerate() {
        let opcode = u32::from_le_bytes([word[0], word[1], word[2], word[3]]);
        if timer_opcode(opcode) {
            addresses.push(0xC0008000u64 + index as u64 * 4);
            hooks.push(Hook {
                state,
                opcode,
                r0,
                pc,
                handle: 0,
            });
        }
    }

    let mut owner = Box::new(TimerHooks {
        hooks: hooks.into_boxed_slice(),
    });
    for (index, address) in addresses.into_iter().enumerate() {
        let hook = &mut owner.hooks[index];
        let data = (hook as *mut Hook).cast::<c_void>();
        let error = uc_hook_add(
            uc,
            &mut hook.handle,
            hook_code,
            access as *const () as *mut c_void,
            data,
            address,
            address,
        );
        if error != 0 {
            for installed in &owner.hooks[..index] {
                uc_hook_del(uc, installed.handle);
            }
            // Keep even partially installed contexts pinned until close in
            // case Unicorn deferred deletion or could not remove a hook.
            *out = Box::into_raw(owner).cast();
            return error;
        }
    }
    *out = Box::into_raw(owner).cast();
    0
}

/// Called once after uc_close has released all registered hooks. No engine
/// pointer is retained here, so cleanup cannot touch a closed Unicorn handle.
#[no_mangle]
pub unsafe extern "C" fn free_timer(contexts: *mut c_void) {
    if !contexts.is_null() {
        drop(Box::from_raw(contexts.cast::<TimerHooks>()));
    }
}
