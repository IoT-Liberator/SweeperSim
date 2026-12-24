// SPDX-License-Identifier: Apache-2.0
//! One session through the C functions the apps call, on the engine this is
//! linked to, for `crates/compare-runs`. Text goes to stdout.
//!
//! same-call bench IMAGE SCENE
//! same-call firmware ROBOT LIBRARY SCENE SECONDS TELEMETRY     (the whole robot)
//! same-call board AP_LIBRARY MCU_LIBRARY_OR_BIN SCENE SECONDS TELEMETRY

#[path = "../tests/common/abi.rs"]
mod abi;
extern crate sweepersim_engine;

use abi::*;
use std::{ffi::CString, fs::File, io::Write, ptr::null};

unsafe extern "C" fn print(_: Ctx, bytes: *const u8, len: usize) {
    let bytes = unsafe { std::slice::from_raw_parts(bytes, len) };
    std::io::stdout().write_all(bytes).expect("stdout");
}

unsafe extern "C" fn collect(user: Ctx, bytes: *const u8, len: usize) {
    let out = unsafe { &mut *user.cast::<Vec<u8>>() };
    out.extend_from_slice(unsafe { std::slice::from_raw_parts(bytes, len) });
}

fn c(text: &str) -> CString {
    CString::new(text).expect("no NUL in an argument")
}

unsafe fn send(ctx: Ctx, commands: &[&str]) {
    for command in commands {
        assert_eq!(unsafe { sweepersim_native_send_v1(ctx, command.as_ptr(), command.len()) }, 0, "{command}");
    }
}

/// The returned file must stay open until the run has returned.
unsafe fn record(ctx: Ctx, path: &str) -> File {
    let file = File::create(path).expect("telemetry file");
    #[cfg(unix)]
    let status = unsafe { sweepersim_native_record_v1(ctx, std::os::fd::AsRawFd::as_raw_fd(&file)) };
    #[cfg(windows)]
    let status = unsafe {
        sweepersim_native_record_handle_v1(ctx, std::os::windows::io::AsRawHandle::as_raw_handle(&file))
    };
    assert_eq!(status, 0, "telemetry");
    file
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let words: Vec<&str> = args.iter().map(String::as_str).collect();
    let seconds = |text: &str| text.parse::<f64>().expect("SECONDS");
    // The scene becomes the engine's command as it does in the apps.
    let scene = |path: &str| {
        let mut out = Vec::<u8>::new();
        let status = unsafe {
            sweepersim_native_scene_command_v1(c(path).as_ptr(), collect, (&mut out as *mut Vec<u8>).cast())
        };
        let out = String::from_utf8(out).expect("scene command");
        assert_eq!(status, 0, "{out}");
        out
    };
    let status = unsafe {
        let ctx = sweepersim_native_create_v1();
        let status = match words[..] {
            ["bench", image, path] => {
                let image = std::fs::read(image).expect("IMAGE");
                let scene = scene(path);
                send(ctx, &[
                    &scene, "step 36000000", "version", "step 7200000", "state", "button 100", "step 14400000",
                    "drive 0.2 0.5", "step 360000000", "key B 50", "lds-bumper 20", "bin out", "step 7200000",
                    "bin in", "step 7200000", "quit",
                ]);
                sweepersim_native_run_bench_v1(ctx, image.as_ptr(), image.len(), 64, print, ctx)
            }
            ["firmware", robot, library, path, time, telemetry] => {
                assert_eq!(sweepersim_native_firmware_robot_v1(ctx, c(robot).as_ptr()), 0, "robot");
                send(ctx, &["speed 8", "trace on", "key A 250"]);
                let _file = record(ctx, telemetry);
                let (library, scene) = (c(library), c(&scene(path)));
                let (slot, library) = ([c("all").into_raw().cast_const()], [library.as_ptr()]);
                sweepersim_native_run_firmware_v1(ctx, slot.as_ptr(), library.as_ptr(), 1, scene.as_ptr(), seconds(time), print, ctx)
            }
            ["board", ap, mcu, path, time, telemetry] => {
                // With power, so that more is compared.
                assert_eq!(sweepersim_native_run_options_v1(ctx, 1, null()), 0, "options");
                let kind = if mcu.ends_with(".bin") { 1 } else { 2 };
                assert_eq!(sweepersim_native_processor_v1(ctx, 2, 2, c(ap).as_ptr()), 0, "AP");
                assert_eq!(sweepersim_native_processor_v1(ctx, 1, kind, c(mcu).as_ptr()), 0, "MCU");
                send(ctx, &["trace on"]);
                let _file = record(ctx, telemetry);
                sweepersim_native_run_oem_v1(
                    ctx, null(), null(), null(), c(&scene(path)).as_ptr(), null(), null(),
                    seconds(time), 0, print, ctx,
                )
            }
            _ => panic!("same-call bench|firmware|board ..., see the source"),
        };
        sweepersim_native_free_v1(ctx);
        status
    };
    std::io::stdout().flush().expect("stdout");
    std::process::exit(status);
}
