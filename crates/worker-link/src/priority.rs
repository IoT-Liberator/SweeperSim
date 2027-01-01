// SPDX-License-Identifier: MIT OR Apache-2.0
//! The priority of a worker that emulates a processor, which a run waits for.

/// The quantum thread runs at least at user-initiated quality of service
/// (it keeps a higher class it inherited: a process started from a terminal
/// begins at user-interactive), and the process holds the same activity the
/// app holds, so that a parent the system naps or hides does not drag the
/// emulated CPU down with it.
#[cfg(target_os = "macos")]
pub fn raise(program: &str) {
    use std::ffi::{c_char, c_void};
    #[link(name = "Foundation", kind = "framework")]
    unsafe extern "C" {
        fn pthread_set_qos_class_self_np(qos: u32, relative: i32) -> i32;
        fn qos_class_self() -> u32;
        fn objc_getClass(name: *const c_char) -> *mut c_void;
        fn sel_registerName(name: *const c_char) -> *mut c_void;
        fn objc_msgSend();
        fn objc_autoreleasePoolPush() -> *mut c_void;
        fn objc_autoreleasePoolPop(pool: *mut c_void);
    }
    const QOS_CLASS_USER_INITIATED: u32 = 0x19;
    // NSActivityUserInitiatedAllowingIdleSystemSleep | NSActivityLatencyCritical,
    // as gui/SwiftUI/session/NativeRuntime.swift asks for the app.
    const OPTIONS: u64 = (0x00FF_FFFF & !(1 << 20)) | 0xFF_0000_0000;
    // SAFETY: each `objc_msgSend` is called as the signature of its selector, inside an autorelease
    // pool.
    unsafe {
        // QoS classes order by value: interactive 0x21 > initiated 0x19 > ...
        if qos_class_self() < QOS_CLASS_USER_INITIATED
            && pthread_set_qos_class_self_np(QOS_CLASS_USER_INITIATED, 0) != 0
        {
            eprintln!("{program}: cannot raise the thread's quality of service");
        }
        type Id = *mut c_void;
        let send0: unsafe extern "C" fn(Id, Id) -> Id =
            std::mem::transmute(objc_msgSend as unsafe extern "C" fn());
        let send_text: unsafe extern "C" fn(Id, Id, *const c_char) -> Id =
            std::mem::transmute(objc_msgSend as unsafe extern "C" fn());
        let begin: unsafe extern "C" fn(Id, Id, u64, Id) -> Id =
            std::mem::transmute(objc_msgSend as unsafe extern "C" fn());
        let pool = objc_autoreleasePoolPush();
        let info = send0(
            objc_getClass(c"NSProcessInfo".as_ptr()),
            sel_registerName(c"processInfo".as_ptr()),
        );
        let reason = send_text(
            objc_getClass(c"NSString".as_ptr()),
            sel_registerName(c"stringWithUTF8String:".as_ptr()),
            c"Processor emulation for the simulator".as_ptr(),
        );
        let activity = if info.is_null() || reason.is_null() {
            std::ptr::null_mut()
        } else {
            begin(
                info,
                sel_registerName(c"beginActivityWithOptions:reason:".as_ptr()),
                OPTIONS,
                reason,
            )
        };
        if activity.is_null() {
            eprintln!("{program}: no process activity; App Nap may throttle the worker");
        } else {
            // Held for the life of the process.
            send0(activity, sel_registerName(c"retain".as_ptr()));
        }
        objc_autoreleasePoolPop(pool);
    }
}

#[cfg(not(target_os = "macos"))]
pub fn raise(_program: &str) {}
