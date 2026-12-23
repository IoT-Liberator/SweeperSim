// SPDX-License-Identifier: Apache-2.0
//! Drive the synthetic GTK selector test on a fresh isolated Xvfb display.
//! Build with rustc --edition 2021 tools/diag/gtk-pointer.rs -o target/gtk-pointer.
use std::{
    ffi::c_void,
    io::{self, BufRead},
};

#[link(name = "libX11.so.6", kind = "dylib", modifiers = "+verbatim")]
extern "C" {
    fn XOpenDisplay(name: *const u8) -> *mut c_void;
    fn XCloseDisplay(d: *mut c_void) -> i32;
    fn XSync(d: *mut c_void, discard: i32) -> i32;
}
#[link(name = "libXtst.so.6", kind = "dylib", modifiers = "+verbatim")]
extern "C" {
    fn XTestFakeMotionEvent(d: *mut c_void, screen: i32, x: i32, y: i32, delay: u64) -> i32;
    fn XTestFakeButtonEvent(d: *mut c_void, button: u32, pressed: i32, delay: u64) -> i32;
}
fn main() {
    let auth = std::env::var("XAUTHORITY").unwrap_or_default();
    assert!(
        auth.contains("/xvfb-run.")
            && std::path::Path::new(&auth)
                .file_name()
                .is_some_and(|p| p.to_string_lossy().starts_with("Xauthority"))
    );
    assert_eq!(std::env::var("GDK_BACKEND").as_deref(), Ok("x11"));
    assert!(std::env::var("DISPLAY")
        .unwrap()
        .strip_prefix(':')
        .is_some_and(|s| s.parse::<u32>().is_ok_and(|n| n >= 90)));
    let display = unsafe { XOpenDisplay(std::ptr::null()) };
    assert!(!display.is_null());
    let mut clicks = 0;
    let mut passed = false;
    for line in io::stdin().lock().lines() {
        let line = line.unwrap();
        if let Some(position) = line.strip_prefix("GTK_PICK ") {
            let (x, y) = position.split_once(' ').unwrap();
            let x: i32 = x.parse().unwrap();
            let y: i32 = y.parse().unwrap();
            assert!((0..1700).contains(&x) && (0..1060).contains(&y));
            unsafe {
                assert_ne!(XTestFakeMotionEvent(display, 0, x, y, 0), 0);
                assert_ne!(XTestFakeButtonEvent(display, 1, 1, 5), 0);
                assert_ne!(XTestFakeButtonEvent(display, 1, 0, 10), 0);
                XSync(display, 0);
            }
            clicks += 1;
        } else {
            passed |= line.starts_with("PASS native GTK Rust");
            println!("{line}");
        }
    }
    unsafe {
        XCloseDisplay(display);
    }
    assert!(
        passed && clicks == 20,
        "GTK pointer regression failed with {clicks} clicks"
    );
    println!("PASS X11 pointer, 20 clicks, 10 model selections");
}
