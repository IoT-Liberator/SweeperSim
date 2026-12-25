// SPDX-License-Identifier: Apache-2.0
//! A library that does not finish loading holds the system's loader for as long
//! as the process lives: on Linux `exit` and `dlsym` wait for it, on Windows new
//! threads do not start and ending ones do not get through. So there is one
//! rule once a load has passed its limit: no run starts in this process, nothing
//! is unloaded, and the process leaves without running its exit handlers.

use crate::messages::Message;
use std::{
    path::Path,
    sync::{
        atomic::{AtomicU64, Ordering},
        OnceLock,
    },
    thread::{self, JoinHandle},
    time::Duration,
};

/// How long a library may take to load. A healthy one can be slow on a loaded
/// computer.
pub const LIBRARY_LOAD_LIMIT: Duration = Duration::from_secs(30);

static LIMIT_MS: AtomicU64 = AtomicU64::new(LIBRARY_LOAD_LIMIT.as_millis() as u64);
/// The sentence every start is refused with.
static STUCK: OnceLock<String> = OnceLock::new();

pub(crate) fn limit() -> Duration {
    Duration::from_millis(LIMIT_MS.load(Ordering::Relaxed))
}

/// For tests, which cannot wait for [`LIBRARY_LOAD_LIMIT`].
#[doc(hidden)]
pub fn set_library_load_limit(limit: Duration) {
    LIMIT_MS.store(limit.as_millis() as u64, Ordering::Relaxed);
}

/// Note that `file` has not finished loading, and give the sentence for it. The
/// first such file is the one named from then on. Public for tests, which cannot
/// hang the loader of every system.
#[doc(hidden)]
pub fn declare_stuck_library(file: &Path) -> &'static str {
    STUCK.get_or_init(|| {
        let file = &file.display().to_string();
        Message::LibraryLoading { file, seconds: limit().as_secs() }.text()
    })
}

/// Why no run can start in this process any more, if a library is stuck.
pub fn stuck_library() -> Option<&'static str> {
    STUCK.get().map(String::as_str)
}

/// Refuse what a stuck library rules out.
pub(crate) fn check() -> Result<(), String> {
    stuck_library().map_or(Ok(()), |why| Err(why.to_owned()))
}

/// End the process with `code` at once, without its exit handlers, if a library
/// is stuck: those would wait for the loader. What is being recorded has to be
/// closed before.
pub fn leave_if_library_stuck(code: i32) {
    if stuck_library().is_none() {
        return;
    }
    #[cfg(unix)]
    {
        extern "C" {
            fn _exit(code: i32) -> !;
        }
        // SAFETY: ends the process.
        unsafe { _exit(code) }
    }
    #[cfg(windows)]
    {
        #[link(name = "kernel32")]
        extern "system" {
            fn GetCurrentProcess() -> *mut std::ffi::c_void;
            fn TerminateProcess(process: *mut std::ffi::c_void, code: u32) -> i32;
        }
        // SAFETY: ends this process.
        unsafe { TerminateProcess(GetCurrentProcess(), code as u32) };
        std::process::abort();
    }
}

/// Wait until `thread` has done its work; `None` if its result cannot be had.
/// With a stuck library a thread that ends may never get through the loader, so
/// only its work is waited for and not its end.
pub(crate) fn join<T>(thread: JoinHandle<T>) -> Option<thread::Result<T>> {
    if stuck_library().is_none() {
        return Some(thread.join());
    }
    while !thread.is_finished() {
        thread::sleep(Duration::from_millis(1));
    }
    None
}
