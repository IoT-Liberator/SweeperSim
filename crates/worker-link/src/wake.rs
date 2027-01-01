// SPDX-License-Identifier: MIT OR Apache-2.0
//! Cross-process wake-up behind one interface.
//!
//! A [`Bell`] is a 32-bit word in shared memory plus a count of sleepers. The
//! side that changes the word wakes the other; the side that waits spins for a
//! short, configurable time, then parks until the word changes. The waker
//! makes a system call only when somebody sleeps. How a process parks and
//! wakes is a [`Channel`], chosen in one place:
//!
//! - [`Channel::Address`]: `os_sync_wait_on_address_with_timeout` and
//!   `os_sync_wake_by_address_all` with their `SHARED` flags (macOS 14.4+).
//!   The kernel compares the word itself; there is no object to create or
//!   clean up and nothing a dead process can leave locked. A dead peer is
//!   noticed only by the caller's own liveness check between timeouts. On
//!   Linux the same with a shared `futex`.
//! - [`Channel::Pipe`]: one inherited pipe per direction; a wake-up is one
//!   byte, a parked side sleeps in `poll`. End of file says the peer is gone.
//!   On Windows the endpoints use paired auto-reset events instead.
//!
//! On other systems `Address` falls back to polling with short sleeps, so
//! the crate builds and its tests run.

#[cfg(windows)]
#[path = "windows_events.rs"]
pub mod windows_events;

use std::sync::atomic::{AtomicU32, Ordering::*};
use std::time::{Duration, Instant};

/// One wake-up word. It lives in shared memory, on its own cache line.
#[repr(C, align(64))]
pub struct Bell {
    word: AtomicU32,
    sleepers: AtomicU32,
    _pad: [u32; 14],
}

/// Outcome of [`Bell::wait`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// The word changed to this value.
    Changed(u32),
    TimedOut,
    /// The channel reports that the other process has gone.
    PeerGone,
}

/// How this process parks on its own bell and wakes the peer's.
#[derive(Debug)]
pub enum Channel {
    Address,
    #[cfg(unix)]
    Pipe(pipe::Pipe),
    #[cfg(windows)]
    Events(windows_events::Events),
}

impl Channel {
    pub fn name(&self) -> &'static str {
        match self {
            Self::Address => address::NAME,
            #[cfg(unix)]
            Self::Pipe(_) => "pipe",
            #[cfg(windows)]
            Self::Events(_) => "events",
        }
    }

    /// Sleep while `word` holds `expected`, at most `timeout`. May return
    /// early; the caller re-checks the word. `Err` means the peer is gone.
    fn park(&self, word: &AtomicU32, expected: u32, timeout: Option<Duration>) -> Result<(), ()> {
        match self {
            Self::Address => {
                address::park(word, expected, timeout);
                Ok(())
            }
            #[cfg(unix)]
            Self::Pipe(pipe) => pipe.park(timeout),
            #[cfg(windows)]
            Self::Events(events) => events.park(timeout),
        }
    }

    fn wake(&self, word: &AtomicU32) {
        match self {
            Self::Address => address::wake_all(word),
            #[cfg(unix)]
            Self::Pipe(pipe) => pipe.wake(),
            #[cfg(windows)]
            Self::Events(events) => events.wake(),
        }
    }
}

impl Bell {
    /// The word as published by the other side.
    pub fn value(&self) -> u32 {
        self.word.load(Acquire)
    }

    #[cfg(test)]
    pub(crate) fn has_sleeper(&self) -> bool {
        self.sleepers.load(SeqCst) != 0
    }

    /// Store `value` and wake the side parked on this bell, if any.
    pub fn publish(&self, value: u32, channel: &Channel) {
        self.word.store(value, SeqCst);
        self.wake(channel);
    }

    /// Add one to the word and wake the side parked on this bell, if any.
    pub fn bump(&self, channel: &Channel) -> u32 {
        let value = self.word.fetch_add(1, SeqCst).wrapping_add(1);
        self.wake(channel);
        value
    }

    fn wake(&self, channel: &Channel) {
        // SeqCst on both sides: either the sleeper saw the new word before
        // parking, or this load sees the sleeper. A wake-up sent to a side
        // that did not park after all is harmless: it returns once, finds
        // nothing new and parks again.
        if self.sleepers.load(SeqCst) != 0 {
            channel.wake(&self.word);
        }
    }

    /// Wait until the word differs from `seen`: spin for `spin`, then sleep,
    /// for at most `timeout` in total (`None`: no limit). The spin never
    /// outlasts the timeout, so a long spin cannot hide the caller's
    /// deadlines or its checks between waits.
    pub fn wait(
        &self,
        seen: u32,
        spin: Duration,
        timeout: Option<Duration>,
        channel: &Channel,
    ) -> Wait {
        let start = Instant::now();
        let spin = timeout.map_or(spin, |limit| spin.min(limit));
        let mut turns = 0u32;
        loop {
            let value = self.word.load(Acquire);
            if value != seen {
                return Wait::Changed(value);
            }
            turns = turns.wrapping_add(1);
            if turns % 64 == 0 && start.elapsed() >= spin {
                break;
            }
            std::hint::spin_loop();
        }
        loop {
            let remaining = match timeout {
                Some(limit) => match limit.checked_sub(start.elapsed()) {
                    Some(left) if !left.is_zero() => Some(left),
                    _ => return Wait::TimedOut,
                },
                None => None,
            };
            self.sleepers.fetch_add(1, SeqCst);
            let mut value = self.word.load(SeqCst);
            let parked = if value == seen {
                channel.park(&self.word, seen, remaining)
            } else {
                Ok(())
            };
            self.sleepers.fetch_sub(1, SeqCst);
            if value == seen {
                value = self.word.load(Acquire);
            }
            if value != seen {
                return Wait::Changed(value);
            }
            if parked.is_err() {
                return Wait::PeerGone;
            }
        }
    }
}

#[cfg(target_os = "macos")]
mod address {
    //! `os_sync_wait_on_address`, part of libSystem since macOS 14.4; the
    //! project's minimum is macOS 26.

    use std::ffi::{c_int, c_void};
    use std::sync::atomic::AtomicU32;
    use std::time::Duration;

    pub const NAME: &str = "os_sync_wait_on_address (shared)";
    const WAIT_SHARED: u32 = 1;
    const WAKE_SHARED: u32 = 1;
    const CLOCK_MACH_ABSOLUTE_TIME: u32 = 32;

    unsafe extern "C" {
        fn os_sync_wait_on_address(addr: *mut c_void, value: u64, size: usize, flags: u32)
            -> c_int;
        fn os_sync_wait_on_address_with_timeout(
            addr: *mut c_void,
            value: u64,
            size: usize,
            flags: u32,
            clock: u32,
            timeout_ns: u64,
        ) -> c_int;
        fn os_sync_wake_by_address_all(addr: *mut c_void, size: usize, flags: u32) -> c_int;
    }

    pub fn park(word: &AtomicU32, expected: u32, timeout: Option<Duration>) {
        let addr = word.as_ptr().cast::<c_void>();
        // EINTR, ETIMEDOUT and EFAULT all mean "look at the word again"; the
        // caller does, and keeps its own deadline.
        // SAFETY: `addr` is a live, aligned 4-byte word, the size passed.
        unsafe {
            match timeout {
                None => os_sync_wait_on_address(addr, u64::from(expected), 4, WAIT_SHARED),
                Some(limit) => {
                    let ns = u64::try_from(limit.as_nanos()).unwrap_or(u64::MAX).max(1);
                    os_sync_wait_on_address_with_timeout(
                        addr,
                        u64::from(expected),
                        4,
                        WAIT_SHARED,
                        CLOCK_MACH_ABSOLUTE_TIME,
                        ns,
                    )
                }
            };
        }
    }

    pub fn wake_all(word: &AtomicU32) {
        // ENOENT (nobody parked any more) is not an error here.
        // SAFETY: the address of a live 4-byte word, the size passed; it is only a key to wake on.
        unsafe { os_sync_wake_by_address_all(word.as_ptr().cast(), 4, WAKE_SHARED) };
    }
}

#[cfg(all(
    target_os = "linux",
    any(target_arch = "x86_64", target_arch = "aarch64")
))]
mod address {
    //! `futex`, without the private flag, as the word is shared by processes.

    use std::ffi::{c_int, c_long};
    use std::ptr;
    use std::sync::atomic::AtomicU32;
    use std::time::Duration;

    pub const NAME: &str = "futex (shared)";
    #[cfg(target_arch = "x86_64")]
    const SYS_FUTEX: c_long = 202;
    #[cfg(target_arch = "aarch64")]
    const SYS_FUTEX: c_long = 98;
    const FUTEX_WAIT: c_int = 0;
    const FUTEX_WAKE: c_int = 1;

    #[repr(C)]
    struct Timespec {
        seconds: i64,
        nanoseconds: i64,
    }

    unsafe extern "C" {
        fn syscall(number: c_long, ...) -> c_long;
    }

    pub fn park(word: &AtomicU32, expected: u32, timeout: Option<Duration>) {
        let limit = timeout.map(|limit| Timespec {
            seconds: i64::try_from(limit.as_secs()).unwrap_or(i64::MAX),
            nanoseconds: i64::from(limit.subsec_nanos()),
        });
        let limit = limit.as_ref().map_or(ptr::null(), ptr::from_ref);
        // EAGAIN, EINTR and ETIMEDOUT all mean "look at the word again"; the
        // caller does, and keeps its own deadline.
        // SAFETY: a live, aligned 4-byte word, and a time that is live for
        // the call, or none.
        unsafe { syscall(SYS_FUTEX, word.as_ptr(), FUTEX_WAIT, expected, limit) };
    }

    pub fn wake_all(word: &AtomicU32) {
        // SAFETY: the address of a live 4-byte word; it is only a key to wake on.
        unsafe { syscall(SYS_FUTEX, word.as_ptr(), FUTEX_WAKE, c_int::MAX) };
    }
}

#[cfg(not(any(
    target_os = "macos",
    all(
        target_os = "linux",
        any(target_arch = "x86_64", target_arch = "aarch64")
    )
)))]
mod address {
    use std::sync::atomic::{AtomicU32, Ordering::Acquire};
    use std::time::{Duration, Instant};

    pub const NAME: &str = "poll";

    pub fn park(word: &AtomicU32, expected: u32, timeout: Option<Duration>) {
        let start = Instant::now();
        while word.load(Acquire) == expected {
            if timeout.is_some_and(|limit| start.elapsed() >= limit) {
                return;
            }
            std::thread::sleep(Duration::from_micros(50));
        }
    }

    pub fn wake_all(_word: &AtomicU32) {}
}

#[cfg(unix)]
pub mod pipe {
    //! Byte-per-wake-up over two pipes inherited by the worker.

    use std::ffi::{c_int, c_short, c_void};
    use std::io;
    use std::time::Duration;

    #[repr(C)]
    struct PollFd {
        fd: c_int,
        events: c_short,
        revents: c_short,
    }

    unsafe extern "C" {
        fn read(fd: c_int, buf: *mut c_void, len: usize) -> isize;
        fn write(fd: c_int, buf: *const c_void, len: usize) -> isize;
        #[cfg(target_os = "linux")]
        fn poll(fds: *mut PollFd, n: std::ffi::c_ulong, timeout_ms: c_int) -> c_int;
        #[cfg(not(target_os = "linux"))]
        fn poll(fds: *mut PollFd, n: u32, timeout_ms: c_int) -> c_int;
        fn fcntl(fd: c_int, cmd: c_int, ...) -> c_int;
    }

    const POLLIN: c_short = 1;
    const F_GETFL: c_int = 3;
    const F_SETFL: c_int = 4;
    #[cfg(target_os = "macos")]
    const O_NONBLOCK: c_int = 4;
    #[cfg(not(target_os = "macos"))]
    const O_NONBLOCK: c_int = 0o4000;
    #[cfg(target_os = "macos")]
    const F_SETNOSIGPIPE: c_int = 73;
    const EINTR: i32 = 4;

    /// This process's ends: it parks reading `wait_fd` and wakes the peer by
    /// writing to `wake_fd`. The descriptors belong to the caller, which keeps
    /// them open for as long as the `Pipe` is used.
    #[derive(Debug)]
    pub struct Pipe {
        wait_fd: c_int,
        wake_fd: c_int,
    }

    impl Pipe {
        /// Both descriptors become non-blocking; writing to a closed pipe
        /// returns an error instead of raising `SIGPIPE` (which would end an
        /// application that does not ignore it).
        pub fn new(wait_fd: c_int, wake_fd: c_int) -> io::Result<Self> {
            for fd in [wait_fd, wake_fd] {
                // SAFETY: these `fcntl` commands take no pointer; a bad descriptor is only an
                // error.
                let flags = unsafe { fcntl(fd, F_GETFL) };
                // SAFETY: these `fcntl` commands take no pointer; a bad descriptor is only an
                // error.
                if flags < 0 || unsafe { fcntl(fd, F_SETFL, flags | O_NONBLOCK) } < 0 {
                    return Err(io::Error::last_os_error());
                }
            }
            #[cfg(target_os = "macos")]
            // SAFETY: these `fcntl` commands take no pointer; a bad descriptor is only an error.
            if unsafe { fcntl(wake_fd, F_SETNOSIGPIPE, 1 as c_int) } < 0 {
                return Err(io::Error::last_os_error());
            }
            Ok(Self { wait_fd, wake_fd })
        }

        pub(super) fn park(&self, timeout: Option<Duration>) -> Result<(), ()> {
            let ms = match timeout {
                None => -1,
                Some(limit) => c_int::try_from(limit.as_millis().max(1)).unwrap_or(c_int::MAX),
            };
            let mut fd = PollFd {
                fd: self.wait_fd,
                events: POLLIN,
                revents: 0,
            };
            // SAFETY: one `PollFd`, live for the call, and a count of 1.
            let ready = unsafe { poll(&mut fd, 1, ms) };
            if ready <= 0 {
                return Ok(());
            }
            // Take every pending wake-up byte: stale ones from wake-ups that
            // raced with our spin are harmless. End of file: the peer is gone.
            let mut buf = [0u8; 64];
            loop {
                // SAFETY: `buf` is writable for the `len` given.
                let n = unsafe { read(self.wait_fd, buf.as_mut_ptr().cast(), buf.len()) };
                match n {
                    0 => return Err(()),
                    n if n > 0 && (n as usize) < buf.len() => return Ok(()),
                    n if n > 0 => continue,
                    _ if io::Error::last_os_error().raw_os_error() == Some(EINTR) => continue,
                    _ => return Ok(()), // EAGAIN: nothing more
                }
            }
        }

        pub(super) fn wake(&self) {
            // EAGAIN (pipe full of unread wake-ups) needs no further byte;
            // EPIPE (peer gone) is reported by the peer's own end of file.
            let byte = 1u8;
            // SAFETY: one readable byte, and a length of 1.
            unsafe { write(self.wake_fd, (&byte as *const u8).cast(), 1) };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shm::Mapping;
    use std::sync::atomic::Ordering;

    fn bell(map: &Mapping, index: usize) -> &Bell {
        assert!((index + 1) * std::mem::size_of::<Bell>() <= map.len());
        // SAFETY: in bounds (asserted), aligned by the page; zeroed bytes are a valid `Bell` of
        // atomics.
        unsafe { &*map.as_ptr().cast::<Bell>().add(index) }
    }

    #[test]
    fn bell_is_one_cache_line() {
        assert_eq!(std::mem::size_of::<Bell>(), 64);
        assert_eq!(std::mem::align_of::<Bell>(), 64);
    }

    #[test]
    fn wait_times_out_when_nothing_changes() {
        let map = Mapping::anonymous(4096).unwrap();
        let bell = bell(&map, 0);
        let start = Instant::now();
        let outcome = bell.wait(
            0,
            Duration::from_micros(10),
            Some(Duration::from_millis(30)),
            &Channel::Address,
        );
        assert_eq!(outcome, Wait::TimedOut);
        assert!(start.elapsed() >= Duration::from_millis(30));
        assert_eq!(bell.sleepers.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn a_sleeping_thread_is_woken_by_publish_and_bump() {
        let map = Mapping::anonymous(4096).unwrap();
        let bell = bell(&map, 1);
        let channel = Channel::Address;
        std::thread::scope(|scope| {
            let waiter = scope.spawn(|| {
                bell.wait(
                    0,
                    Duration::ZERO,
                    Some(Duration::from_secs(10)),
                    &Channel::Address,
                )
            });
            while bell.sleepers.load(Ordering::SeqCst) == 0 {
                std::thread::yield_now();
            }
            bell.publish(7, &channel);
            assert_eq!(waiter.join().unwrap(), Wait::Changed(7));
            let waiter = scope.spawn(|| bell.wait(7, Duration::ZERO, None, &Channel::Address));
            while bell.sleepers.load(Ordering::SeqCst) == 0 {
                std::thread::yield_now();
            }
            assert_eq!(bell.bump(&channel), 8);
            assert_eq!(waiter.join().unwrap(), Wait::Changed(8));
        });
    }

    fn ping_pong(make: impl Fn() -> (Channel, Channel)) {
        let map = Mapping::anonymous(4096).unwrap();
        let (ping, pong) = (bell(&map, 2), bell(&map, 3));
        let (left, right) = make();
        const ROUNDS: u32 = 20_000;
        std::thread::scope(|scope| {
            scope.spawn(move || {
                let mut seen = 0;
                for _ in 0..ROUNDS {
                    match ping.wait(seen, Duration::from_micros(2), None, &right) {
                        Wait::Changed(value) => seen = value,
                        other => panic!("{other:?}"),
                    }
                    pong.publish(seen, &right);
                }
            });
            for round in 1..=ROUNDS {
                ping.publish(round, &left);
                let mut answer = pong.value();
                while answer != round {
                    match pong.wait(answer, Duration::from_micros(2), None, &left) {
                        Wait::Changed(value) => answer = value,
                        other => panic!("{other:?}"),
                    }
                }
            }
        });
    }

    #[test]
    fn ping_pong_between_threads_loses_no_wake_up() {
        ping_pong(|| (Channel::Address, Channel::Address));
    }

    #[cfg(unix)]
    fn pipes() -> ([i32; 2], [i32; 2]) {
        unsafe extern "C" {
            fn pipe(fds: *mut i32) -> i32;
        }
        let (mut a, mut b) = ([0; 2], [0; 2]);
        // SAFETY: `pipe` writes the two descriptors of a two-element array.
        assert_eq!(unsafe { pipe(a.as_mut_ptr()) }, 0);
        // SAFETY: `pipe` writes the two descriptors of a two-element array.
        assert_eq!(unsafe { pipe(b.as_mut_ptr()) }, 0);
        (a, b)
    }

    #[cfg(unix)]
    #[test]
    fn ping_pong_over_pipes_loses_no_wake_up() {
        // a: left -> right, b: right -> left.
        let (a, b) = pipes();
        ping_pong(|| {
            (
                Channel::Pipe(pipe::Pipe::new(b[0], a[1]).unwrap()),
                Channel::Pipe(pipe::Pipe::new(a[0], b[1]).unwrap()),
            )
        });
    }

    #[cfg(unix)]
    #[test]
    fn a_closed_pipe_reports_the_peer_gone() {
        unsafe extern "C" {
            fn close(fd: i32) -> i32;
        }
        let (a, b) = pipes();
        let map = Mapping::anonymous(4096).unwrap();
        let bell = bell(&map, 0);
        let mine = Channel::Pipe(pipe::Pipe::new(b[0], a[1]).unwrap());
        // SAFETY: descriptors this test opened and nothing else owns; `mine` only uses the other
        // two.
        unsafe {
            close(b[1]);
            close(a[0]);
        }
        // Waking a dead peer does not raise SIGPIPE.
        bell.bump(&mine);
        let start = Instant::now();
        assert_eq!(
            bell.wait(1, Duration::ZERO, Some(Duration::from_secs(5)), &mine),
            Wait::PeerGone
        );
        assert!(start.elapsed() < Duration::from_secs(1));
    }
}
