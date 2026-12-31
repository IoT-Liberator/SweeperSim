// SPDX-License-Identifier: MIT OR Apache-2.0
//! The worker's half of the lifetime rule: it ends when its stdin reaches
//! end of file, whatever its main thread is doing.
//!
//! With the `pipe` channel, stdin also carries the host's wake-up bytes and
//! the main thread reads them; a second reader would steal them. The watcher
//! therefore never reads: on macOS it asks `kqueue` for read readiness with a
//! low-water mark no pipe can reach, which fires only at end of file
//! (`poll` reports no `POLLHUP` on a macOS pipe). With the `address` channel
//! nothing else reads stdin, and a thread simply reads it to the end.

use crate::endpoint::WakeKind;
use std::io::{self, Read};

/// Start the watcher. An error is one the worker must not run with: only the
/// Unix pipe shows a gone host to the main thread when it next waits for a
/// command, so there a watcher that cannot start is only reported.
pub fn exit_when_stdin_closes(wake: WakeKind) -> io::Result<()> {
    match start(wake) {
        Err(error) if cfg!(not(windows)) && wake == WakeKind::Pipe => {
            eprintln!(
                "worker: no stdin watcher ({error}); the end of stdin is noticed between commands"
            );
            Ok(())
        }
        started => started,
    }
}

fn start(wake: WakeKind) -> io::Result<()> {
    match wake {
        WakeKind::Address => {
            std::thread::Builder::new()
                .name("stdin-eof".into())
                .spawn(|| {
                    let mut sink = [0u8; 64];
                    loop {
                        match io::stdin().read(&mut sink) {
                            Ok(0) => std::process::exit(0),
                            Ok(_) => {}
                            Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                            Err(_) => std::process::exit(0),
                        }
                    }
                })?;
            Ok(())
        }
        #[cfg(windows)]
        WakeKind::Pipe => start(WakeKind::Address),
        #[cfg(not(windows))]
        WakeKind::Pipe => hangup::watch(),
    }
}

#[cfg(target_os = "macos")]
mod hangup {
    use std::ffi::{c_int, c_void};
    use std::io;

    #[repr(C)]
    struct KEvent {
        ident: usize,
        filter: i16,
        flags: u16,
        fflags: u32,
        data: isize,
        udata: *mut c_void,
    }

    unsafe extern "C" {
        fn kqueue() -> c_int;
        fn kevent(
            kq: c_int,
            changes: *const KEvent,
            nchanges: c_int,
            events: *mut KEvent,
            nevents: c_int,
            timeout: *const c_void,
        ) -> c_int;
    }

    const EVFILT_READ: i16 = -1;
    const EV_ADD: u16 = 0x0001;
    const EV_EOF: u16 = 0x8000;
    const NOTE_LOWAT: u32 = 0x0001;
    /// More than any pipe holds: readiness then means end of file only.
    const UNREACHABLE: isize = 1 << 30;
    const EINTR: i32 = 4;

    pub fn watch() -> io::Result<()> {
        // SAFETY: no arguments.
        let kq = unsafe { kqueue() };
        if kq < 0 {
            return Err(io::Error::last_os_error());
        }
        let change = KEvent {
            ident: 0,
            filter: EVFILT_READ,
            flags: EV_ADD,
            fflags: NOTE_LOWAT,
            data: UNREACHABLE,
            udata: std::ptr::null_mut(),
        };
        // SAFETY: one live change record and no output list.
        if unsafe { kevent(kq, &change, 1, std::ptr::null_mut(), 0, std::ptr::null()) } < 0 {
            return Err(io::Error::last_os_error());
        }
        std::thread::Builder::new()
            .name("stdin-hangup".into())
            .spawn(move || loop {
                let mut event = KEvent {
                    ident: 0,
                    filter: 0,
                    flags: 0,
                    fflags: 0,
                    data: 0,
                    udata: std::ptr::null_mut(),
                };
                // SAFETY: room for one event, and the count says one.
                let n = unsafe { kevent(kq, std::ptr::null(), 0, &mut event, 1, std::ptr::null()) };
                if n < 0 {
                    if io::Error::last_os_error().raw_os_error() == Some(EINTR) {
                        continue;
                    }
                    eprintln!(
                        "worker: stdin watcher stopped: {}",
                        io::Error::last_os_error()
                    );
                    return;
                }
                if n == 1 && event.flags & EV_EOF != 0 {
                    std::process::exit(0);
                }
            })?;
        Ok(())
    }
}

#[cfg(target_os = "linux")]
mod hangup {
    use std::ffi::{c_int, c_short};
    use std::io;

    #[repr(C)]
    struct PollFd {
        fd: c_int,
        events: c_short,
        revents: c_short,
    }

    unsafe extern "C" {
        fn poll(fds: *mut PollFd, n: std::ffi::c_ulong, timeout_ms: c_int) -> c_int;
    }

    const POLLHUP: c_short = 0x10;
    const EINTR: i32 = 4;

    /// Linux reports POLLHUP on a pipe whose writers are gone, with no
    /// events requested, so no byte is consumed.
    pub fn watch() -> io::Result<()> {
        std::thread::Builder::new()
            .name("stdin-hangup".into())
            .spawn(|| loop {
                let mut fd = PollFd {
                    fd: 0,
                    events: 0,
                    revents: 0,
                };
                // SAFETY: one `PollFd`, live for the call, and a count of 1.
                let n = unsafe { poll(&mut fd, 1, -1) };
                if n < 0 && io::Error::last_os_error().raw_os_error() == Some(EINTR) {
                    continue;
                }
                if n < 0 || fd.revents & POLLHUP != 0 {
                    std::process::exit(0);
                }
            })?;
        Ok(())
    }
}
