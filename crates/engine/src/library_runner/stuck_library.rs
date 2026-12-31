// SPDX-License-Identifier: Apache-2.0
//! A library that does not finish loading holds the system's loader for as long
//! as the process lives: on Linux `exit` and `dlsym` wait for it, on Windows new
//! threads do not start and ending ones do not get through. So there is one
//! rule once a load has passed its limit: no run starts in this process, nothing
//! is unloaded, and the process leaves without running its exit handlers.
//!
//! glibc holds the loader's lock while a library's constructors run, and takes
//! it to register a thread-local destructor. Rust's std registers one as a
//! thread begins and another at a thread's first wait on a channel: a thread
//! which has yet to do either when a load hangs is stopped for good. So whoever
//! has to get on beside a load does both before the load begins.

use crate::messages::Message;
use std::{
    io,
    path::Path,
    sync::{
        atomic::{AtomicBool, AtomicU64, Ordering},
        mpsc, Arc, OnceLock,
    },
    thread::{self, JoinHandle},
    time::Duration,
};
use sweepersim_error::Error;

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
        Message::LibraryLoading {
            file,
            seconds: limit().as_secs(),
        }
        .text()
    })
}

/// Why no run can start in this process any more, if a library is stuck.
pub fn stuck_library() -> Option<&'static str> {
    STUCK.get().map(String::as_str)
}

/// Refuse what a stuck library rules out.
pub(crate) fn check() -> Result<(), Error> {
    stuck_library().map_or(Ok(()), |why| Err(Error::fault(why.to_owned())))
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

/// Ready this thread for going on while a library loads. It has to be called
/// before the load begins.
pub(crate) fn ready_for_a_load() {
    // A rendezvous with nobody there waits, however short the limit: the
    // thread's first wait on a channel is over here.
    let (_sender, receiver) = mpsc::sync_channel::<()>(0);
    let _ = receiver.recv_timeout(Duration::ZERO);
    #[cfg(test)]
    order::note(&format!(
        "ready {}",
        thread::current().name().unwrap_or_default()
    ));
}

/// Start a thread which lives beside a load, and give it once it is ready for
/// one. None is started, and none is waited for, where a library is stuck.
pub(crate) fn spawn_beside_load<T: Send + 'static>(
    builder: thread::Builder,
    work: impl FnOnce() -> T + Send + 'static,
) -> io::Result<JoinHandle<T>> {
    check().map_err(io::Error::other)?;
    let ready = Arc::new(AtomicBool::new(false));
    let (begun, starter) = (ready.clone(), thread::current());
    #[cfg(test)]
    let log = order::log();
    let handle = builder.spawn(move || {
        #[cfg(test)]
        order::follow_late(log);
        ready_for_a_load();
        begun.store(true, Ordering::Release);
        starter.unpark();
        work()
    })?;
    while !ready.load(Ordering::Acquire) {
        // Another session's load may hang meanwhile.
        check().map_err(io::Error::other)?;
        thread::park_timeout(Duration::from_millis(1));
    }
    #[cfg(test)]
    order::note(&format!(
        "started {}",
        handle.thread().name().unwrap_or_default()
    ));
    Ok(handle)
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

/// What the threads of a test do about a load, in order. A thread started by one
/// that is followed is followed too, and is late.
#[cfg(test)]
pub(crate) mod order {
    use std::{
        cell::RefCell,
        sync::{Arc, Mutex},
        thread,
        time::Duration,
    };

    pub(crate) type Log = Arc<Mutex<Vec<String>>>;

    thread_local!(static LOG: RefCell<Option<Log>> = const { RefCell::new(None) });

    pub(crate) fn log() -> Option<Log> {
        LOG.with(|log| log.borrow().clone())
    }

    pub(crate) fn follow(log: Option<Log>) {
        LOG.with(|own| *own.borrow_mut() = log);
    }

    pub(super) fn follow_late(log: Option<Log>) {
        if log.is_some() {
            follow(log);
            thread::sleep(Duration::from_millis(50));
        }
    }

    pub(crate) fn note(line: &str) {
        if let Some(log) = log() {
            log.lock().unwrap().push(line.into());
        }
    }
}

#[cfg(test)]
mod tests;
