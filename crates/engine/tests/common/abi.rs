// SPDX-License-Identifier: Apache-2.0
//! The C functions the apps call, as `register_library` and `same-call` do.
use std::ffi::{c_char, c_void};

pub type Ctx = *mut c_void;
pub type Text = *const c_char;
pub type Output = unsafe extern "C" fn(*mut c_void, *const u8, usize);

#[allow(dead_code)] // each user calls its own part
extern "C" {
    pub fn sweepersim_native_create_v1() -> Ctx;
    pub fn sweepersim_native_free_v1(ctx: Ctx);
    pub fn sweepersim_native_send_v1(ctx: Ctx, bytes: *const u8, len: usize) -> i32;
    #[cfg(unix)]
    pub fn sweepersim_native_record_v1(ctx: Ctx, fd: i32) -> i32;
    #[cfg(windows)]
    pub fn sweepersim_native_record_handle_v1(ctx: Ctx, handle: *mut c_void) -> i32;
    pub fn sweepersim_native_scene_command_v1(path: Text, output: Output, user: Ctx) -> i32;
    pub fn sweepersim_native_board_robot_v1(ctx: Ctx, name: Text) -> i32;
    pub fn sweepersim_native_firmware_robot_v1(ctx: Ctx, name: Text) -> i32;
    pub fn sweepersim_native_processor_v1(ctx: Ctx, role: u32, kind: u32, path: Text) -> i32;
    pub fn sweepersim_native_run_options_v1(ctx: Ctx, power: u32, worker: Text) -> i32;
    pub fn sweepersim_native_run_oem_v1(
        ctx: Ctx, root: Text, kernel: Text, firmware: Text, scene: Text, unicorn: Text, shim: Text,
        seconds: f64, auto_clean: i32, output: Output, user: Ctx,
    ) -> i32;
    pub fn sweepersim_native_run_firmware_v1(
        ctx: Ctx,
        slots: *const Text,
        libraries: *const Text,
        count: u32,
        scene: Text,
        seconds: f64,
        output: Output,
        user: Ctx,
    ) -> i32;
    pub fn sweepersim_native_run_bench_v1(
        ctx: Ctx, image: *const u8, len: usize, ram_kib: u32, output: Output, user: Ctx,
    ) -> i32;
}
