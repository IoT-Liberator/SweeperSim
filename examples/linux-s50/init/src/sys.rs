// SPDX-License-Identifier: Apache-2.0
//! The few Linux calls the standard library does not offer. The C library is
//! the one the standard library already links.

use std::ffi::{c_char, c_int, c_ulong, c_void, CStr};
use std::fs::File;
use std::io;
use std::os::fd::{AsRawFd, RawFd};
use std::os::unix::fs::OpenOptionsExt;

#[repr(C)]
pub struct PollFd {
    pub fd: c_int,
    pub events: i16,
    pub revents: i16,
}

pub const POLLIN: i16 = 1;
pub const B115200: u32 = 0o10002;
pub const B1152000: u32 = 0o10011;
pub const POWER_OFF: c_int = 0x4321_fedc;
const O_NOCTTY: i32 = 0o400;
const O_SYNC: i32 = 0o4010000;

/// Larger than any C library's `struct termios`.
#[repr(C, align(8))]
struct Termios([u8; 128]);

extern "C" {
    fn mount(source: *const c_char, target: *const c_char, kind: *const c_char, flags: c_ulong, data: *const c_void) -> c_int;
    fn poll(fds: *mut PollFd, count: c_ulong, timeout_ms: c_int) -> c_int;
    fn tcgetattr(fd: c_int, termios: *mut Termios) -> c_int;
    fn tcsetattr(fd: c_int, actions: c_int, termios: *const Termios) -> c_int;
    fn cfmakeraw(termios: *mut Termios);
    fn cfsetispeed(termios: *mut Termios, speed: u32) -> c_int;
    fn cfsetospeed(termios: *mut Termios, speed: u32) -> c_int;
    fn mmap(at: *mut c_void, len: usize, prot: c_int, flags: c_int, fd: c_int, offset: i64) -> *mut c_void;
    fn dup2(old: c_int, new: c_int) -> c_int;
    fn sync();
    fn tcdrain(fd: c_int) -> c_int;
    fn reboot(command: c_int) -> c_int;
}

fn check(result: c_int) -> io::Result<c_int> {
    if result < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(result)
    }
}

pub fn mount_on(kind: &CStr, target: &CStr) -> io::Result<()> {
    let _ = std::fs::create_dir(target.to_str().expect("ASCII path"));
    const EBUSY: i32 = 16;
    match check(unsafe { mount(kind.as_ptr(), target.as_ptr(), kind.as_ptr(), 0, std::ptr::null()) }) {
        // A kernel that mounted a root from disk has mounted devtmpfs itself.
        Err(error) if error.raw_os_error() != Some(EBUSY) => Err(error),
        _ => Ok(()),
    }
}

pub fn wait(fds: &mut [PollFd], timeout_ms: c_int) -> io::Result<()> {
    check(unsafe { poll(fds.as_mut_ptr(), fds.len() as c_ulong, timeout_ms) }).map(drop)
}

pub fn open(path: &str) -> io::Result<File> {
    std::fs::OpenOptions::new().read(true).write(true).custom_flags(O_NOCTTY).open(path)
}

/// A serial port as a byte pipe: no line discipline, no modem lines.
pub fn open_raw(path: &str, speed: u32) -> io::Result<File> {
    let port = open(path)?;
    let mut termios = Termios([0; 128]);
    let fd = port.as_raw_fd();
    unsafe {
        check(tcgetattr(fd, &mut termios))?;
        cfmakeraw(&mut termios);
        check(cfsetispeed(&mut termios, speed))?;
        check(cfsetospeed(&mut termios, speed))?;
        check(tcsetattr(fd, 0, &termios))?;
    }
    Ok(port)
}

/// Make `file` the standard input, output and error.
pub fn adopt_console(file: &File) -> io::Result<()> {
    for fd in 0..3 as RawFd {
        check(unsafe { dup2(file.as_raw_fd(), fd) })?;
    }
    Ok(())
}

/// Device registers at a physical address, through `/dev/mem`.
pub struct Registers {
    base: *mut u8,
    len: usize,
}

impl Registers {
    pub fn map(physical: u64, len: usize) -> io::Result<Self> {
        let memory = std::fs::OpenOptions::new().read(true).write(true).custom_flags(O_SYNC).open("/dev/mem")?;
        // PROT_READ | PROT_WRITE, MAP_SHARED. The mapping outlives the file.
        let base = unsafe { mmap(std::ptr::null_mut(), len, 3, 1, memory.as_raw_fd(), physical as i64) };
        if base as isize == -1 {
            return Err(io::Error::last_os_error());
        }
        Ok(Self { base: base.cast(), len })
    }

    pub fn write(&self, offset: usize, value: u32) {
        assert!(offset % 4 == 0 && offset + 4 <= self.len);
        // SAFETY: inside the mapping, aligned; the mapping is never removed.
        unsafe { self.base.add(offset).cast::<u32>().write_volatile(value) }
    }
}

pub fn power_off() -> io::Error {
    unsafe {
        // The console sends in the background; the last lines are the reason.
        tcdrain(1);
        sync();
        reboot(POWER_OFF);
    }
    io::Error::last_os_error()
}
