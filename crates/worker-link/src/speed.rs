// SPDX-License-Identifier: MIT OR Apache-2.0
//! What a thread of a run asks of the system: to run it as fast as an ordinary
//! program's thread may, while there is work for it. Each system is asked
//! through its own interface, for the calling thread only, without rights of
//! any kind; nothing is set system-wide, and a refusal (an older kernel, a
//! sandbox) changes nothing and is not told. None of it ranks a thread above
//! a user interface's, and none of it changes what is simulated.
//!
//! - Linux: a minimum utilisation clamp (`sched_setattr`), which keeps the
//!   frequency up although the thread often waits. Priority and affinity stay
//!   the system's.
//! - macOS: the quality of service "user-initiated", which belongs on the
//!   performance cores and ranks below a user interface.
//! - Windows: no power throttling of the thread's execution speed. The
//!   priority stays normal, a user interface's own.

use std::cell::Cell;

/// Ask for full speed (`true`) or give it back (`false`), for this thread. A
/// call that changes nothing costs next to nothing. A thread that ends gives
/// it back by ending.
pub fn full_speed(on: bool) {
    thread_local!(static ASKED: Cell<bool> = const { Cell::new(false) });
    if ASKED.replace(on) != on {
        system::ask(on);
    }
}

#[cfg(any(
    all(target_os = "linux", target_arch = "x86_64"),
    all(target_os = "linux", target_arch = "aarch64")
))]
mod system {
    use std::ffi::{c_int, c_long};

    /// `struct sched_attr` with the clamps of Linux 5.3.
    #[repr(C)]
    #[derive(Default)]
    pub struct Attr {
        pub size: u32,
        policy: u32,
        pub flags: u64,
        nice: i32,
        priority: u32,
        runtime: u64,
        deadline: u64,
        period: u64,
        pub util_min: u32,
        util_max: u32,
    }

    /// Keep the policy and its parameters, and take `util_min`.
    const FLAGS: u64 = 0x08 | 0x10 | 0x20;
    /// The whole of the fastest processor, of 1024.
    pub const FULL: u32 = 1024;
    /// Takes a clamp back (Linux 5.11). Before that it is refused, and the
    /// clamp ends with the thread.
    pub const NONE: u32 = u32::MAX;

    #[cfg(target_arch = "x86_64")]
    const SET: c_long = 314;
    #[cfg(target_arch = "aarch64")]
    const SET: c_long = 274;

    unsafe extern "C" {
        pub fn syscall(number: c_long, ...) -> c_long;
    }

    pub fn ask(on: bool) {
        let attr = Attr {
            size: std::mem::size_of::<Attr>() as u32,
            flags: FLAGS,
            util_min: if on { FULL } else { NONE },
            ..Attr::default()
        };
        let (thread, no_flags): (c_int, c_int) = (0, 0);
        // SAFETY: `attr` is a `sched_attr` of the size it states, read for the call only; thread 0
        // is the calling one.
        unsafe { syscall(SET, thread, &attr as *const Attr, no_flags) };
    }
}

#[cfg(target_os = "macos")]
mod system {
    use std::cell::Cell;

    pub const USER_INITIATED: u32 = 0x19;
    /// A thread that asked for none has this.
    const DEFAULT: u32 = 0x15;

    unsafe extern "C" {
        pub fn qos_class_self() -> u32;
        fn pthread_set_qos_class_self_np(class: u32, relative: i32) -> i32;
    }

    pub fn ask(on: bool) {
        // What the thread had before it was raised; zero: it was not.
        thread_local!(static BEFORE: Cell<u32> = const { Cell::new(0) });
        // SAFETY: both act on the calling thread only and take no pointer.
        unsafe {
            if on {
                // Classes order by value; a higher one is left as it is.
                let now = qos_class_self();
                if now < USER_INITIATED && pthread_set_qos_class_self_np(USER_INITIATED, 0) == 0 {
                    BEFORE.set(if now == 0 { DEFAULT } else { now });
                }
            } else if BEFORE.get() != 0 {
                pthread_set_qos_class_self_np(BEFORE.replace(0), 0);
            }
        }
    }
}

#[cfg(windows)]
mod system {
    use windows_sys::Win32::System::Threading::{
        GetCurrentThread, SetThreadInformation, ThreadPowerThrottling,
        THREAD_POWER_THROTTLING_CURRENT_VERSION, THREAD_POWER_THROTTLING_EXECUTION_SPEED,
        THREAD_POWER_THROTTLING_STATE,
    };

    pub fn ask(on: bool) {
        // The mechanism named in `ControlMask` and off in `StateMask`: never
        // throttle. Neither: the system decides again.
        let state = THREAD_POWER_THROTTLING_STATE {
            Version: THREAD_POWER_THROTTLING_CURRENT_VERSION,
            ControlMask: if on {
                THREAD_POWER_THROTTLING_EXECUTION_SPEED
            } else {
                0
            },
            StateMask: 0,
        };
        // SAFETY: the pseudo-handle of the calling thread, and a structure of the size passed,
        // read for the call only.
        unsafe {
            SetThreadInformation(
                GetCurrentThread(),
                ThreadPowerThrottling,
                (&state as *const THREAD_POWER_THROTTLING_STATE).cast(),
                std::mem::size_of::<THREAD_POWER_THROTTLING_STATE>() as u32,
            );
        }
    }
}

#[cfg(not(any(
    all(target_os = "linux", target_arch = "x86_64"),
    all(target_os = "linux", target_arch = "aarch64"),
    target_os = "macos",
    windows
)))]
mod system {
    pub fn ask(_on: bool) {}
}

#[cfg(all(
    test,
    any(target_os = "macos", all(target_os = "linux", target_arch = "x86_64"))
))]
mod tests {
    use super::*;

    #[cfg(target_os = "macos")]
    #[test]
    fn a_thread_is_raised_and_given_back() {
        std::thread::spawn(|| {
            // SAFETY: reads the calling thread's class.
            let class = || unsafe { system::qos_class_self() };
            let before = class();
            full_speed(true);
            assert_eq!(class(), before.max(system::USER_INITIATED));
            full_speed(true);
            full_speed(false);
            // A thread that had asked for no class gets the default one.
            assert_eq!(class(), if before == 0 { 0x15 } else { before });
        })
        .join()
        .unwrap();
    }

    #[cfg(all(target_os = "linux", target_arch = "x86_64"))]
    #[test]
    fn a_thread_is_clamped_and_released() {
        use system::{syscall, Attr, FULL};
        const GET: std::ffi::c_long = 315;
        std::thread::spawn(|| {
            let clamp = || {
                let mut attr = Attr::default();
                let size = std::mem::size_of::<Attr>() as u32;
                // SAFETY: `attr` is writable for the `size` given; thread 0 is this one.
                let got = unsafe { syscall(GET, 0i32, &mut attr as *mut Attr, size, 0u32) };
                (got == 0).then_some(attr.util_min)
            };
            full_speed(true);
            let asked = clamp();
            full_speed(false);
            // A kernel without clamps refuses, and reads zero.
            if asked.is_some_and(|min| min != 0) {
                assert_eq!(asked, Some(FULL));
                assert_ne!(clamp(), Some(FULL), "given back");
            }
        })
        .join()
        .unwrap();
    }
}
