// SPDX-License-Identifier: MIT OR Apache-2.0
//! POSIX shared memory: a named object both processes map with `MAP_SHARED`.

use std::ffi::{c_char, c_int, c_void, CStr};
use std::io;
use std::ptr;

/// A shared mapping. It is unmapped on drop; the named object, if any, lives
/// until it is unlinked and its last mapping is gone.
pub struct Mapping {
    ptr: *mut u8,
    len: usize,
}

// SAFETY: the value owns its mapping; bytes are reached only through raw pointers, so each user
// synchronises its own reads and writes.
unsafe impl Send for Mapping {}
// SAFETY: as for `Send`: `&Mapping` gives only the pointer and the length.
unsafe impl Sync for Mapping {}

impl Mapping {
    /// Create, size and map a new object. Fails if the name already exists.
    pub fn create(name: &CStr, len: usize) -> io::Result<Self> {
        // SAFETY: `name` is NUL-terminated; the variadic mode is passed as an integer.
        let fd = unsafe {
            sys::shm_open(
                name.as_ptr(),
                sys::O_RDWR | sys::O_CREAT | sys::O_EXCL,
                0o600 as u32,
            )
        };
        if fd < 0 {
            return Err(io::Error::last_os_error());
        }
        let result = (|| {
            // SAFETY: `fd` is the descriptor opened above and still open.
            if unsafe { sys::ftruncate(fd, len as i64) } != 0 {
                return Err(io::Error::last_os_error());
            }
            Self::map(fd, len)
        })();
        // SAFETY: `fd` is ours and not used again; a mapping does not need it.
        unsafe { sys::close(fd) };
        if result.is_err() {
            let _ = unlink(name);
        }
        result
    }

    /// Map an existing object at its full size.
    pub fn open(name: &CStr) -> io::Result<Self> {
        // SAFETY: `name` is NUL-terminated; mode 0 is not used without O_CREAT.
        let fd = unsafe { sys::shm_open(name.as_ptr(), sys::O_RDWR, 0) };
        if fd < 0 {
            return Err(io::Error::last_os_error());
        }
        let result = sys::object_size(fd).and_then(|len| Self::map(fd, len));
        // SAFETY: `fd` is ours and not used again; a mapping does not need it.
        unsafe { sys::close(fd) };
        result
    }

    /// An anonymous shared mapping, for tests and for threads of one process.
    pub fn anonymous(len: usize) -> io::Result<Self> {
        Self::map(-1, len)
    }

    fn map(fd: c_int, len: usize) -> io::Result<Self> {
        if len == 0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "empty shared mapping",
            ));
        }
        let flags = if fd < 0 {
            sys::MAP_SHARED | sys::MAP_ANON
        } else {
            sys::MAP_SHARED
        };
        // SAFETY: a new mapping where the system chooses, so it replaces no memory in use.
        let p = unsafe {
            sys::mmap(
                ptr::null_mut(),
                len,
                sys::PROT_READ | sys::PROT_WRITE,
                flags,
                fd,
                0,
            )
        };
        if p as isize == -1 {
            return Err(io::Error::last_os_error());
        }
        Ok(Self { ptr: p.cast(), len })
    }

    pub fn as_ptr(&self) -> *mut u8 {
        self.ptr
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}

impl Drop for Mapping {
    fn drop(&mut self) {
        // SAFETY: `ptr` and `len` are of the mapping `map` made, unmapped only here.
        unsafe { sys::munmap(self.ptr.cast(), self.len) };
    }
}

/// Remove the name. Existing mappings stay valid.
pub fn unlink(name: &CStr) -> io::Result<()> {
    // SAFETY: `name` is NUL-terminated.
    if unsafe { sys::shm_unlink(name.as_ptr()) } != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

#[cfg(unix)]
#[allow(non_camel_case_types)]
mod sys {
    use super::*;

    unsafe extern "C" {
        pub fn shm_open(name: *const c_char, oflag: c_int, ...) -> c_int;
        pub fn shm_unlink(name: *const c_char) -> c_int;
        pub fn ftruncate(fd: c_int, len: i64) -> c_int;
        pub fn close(fd: c_int) -> c_int;
        pub fn mmap(
            addr: *mut c_void,
            len: usize,
            prot: c_int,
            flags: c_int,
            fd: c_int,
            off: i64,
        ) -> *mut c_void;
        pub fn munmap(addr: *mut c_void, len: usize) -> c_int;
    }

    pub const O_RDWR: c_int = 2;
    pub const PROT_READ: c_int = 1;
    pub const PROT_WRITE: c_int = 2;
    pub const MAP_SHARED: c_int = 1;

    #[cfg(target_os = "macos")]
    pub const O_CREAT: c_int = 0x200;
    #[cfg(target_os = "macos")]
    pub const O_EXCL: c_int = 0x800;
    #[cfg(target_os = "macos")]
    pub const MAP_ANON: c_int = 0x1000;

    #[cfg(target_os = "linux")]
    pub const O_CREAT: c_int = 0o100;
    #[cfg(target_os = "linux")]
    pub const O_EXCL: c_int = 0o200;
    #[cfg(target_os = "linux")]
    pub const MAP_ANON: c_int = 0x20;

    #[cfg(target_os = "macos")]
    pub fn object_size(fd: c_int) -> io::Result<usize> {
        // Darwin's 64-bit-inode `struct stat`: 144 bytes, st_size at 96. On
        // x86_64 plain `fstat` is the legacy layout; `fstat$INODE64` is not.
        unsafe extern "C" {
            #[cfg_attr(target_arch = "x86_64", link_name = "fstat$INODE64")]
            fn fstat(fd: c_int, buf: *mut u64) -> c_int;
        }
        let mut buf = [0u64; 18];
        // SAFETY: `buf` has the 144 bytes Darwin's 64-bit-inode `fstat` writes.
        if unsafe { fstat(fd, buf.as_mut_ptr()) } != 0 {
            return Err(io::Error::last_os_error());
        }
        let size = buf[12] as i64;
        usize::try_from(size)
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "negative object size"))
    }

    #[cfg(target_os = "linux")]
    pub fn object_size(fd: c_int) -> io::Result<usize> {
        unsafe extern "C" {
            fn lseek(fd: c_int, off: i64, whence: c_int) -> i64;
        }
        // SAFETY: `lseek` touches no memory of ours.
        let end = unsafe { lseek(fd, 0, 2) };
        usize::try_from(end).map_err(|_| io::Error::last_os_error())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::ffi::CString;

    #[test]
    fn named_object_is_shared_between_two_mappings_and_survives_unlink() {
        let name = CString::new(format!("/swst.{}.shm", std::process::id())).unwrap();
        let _ = unlink(&name);
        let first = Mapping::create(&name, 3 * 4096).unwrap();
        assert!(
            Mapping::create(&name, 4096).is_err(),
            "O_EXCL must refuse an existing name"
        );
        let second = Mapping::open(&name).unwrap();
        // macOS rounds the object up to its page size (16 KiB on arm64).
        assert!(
            second.len() >= 3 * 4096 && second.len() % 4096 == 0,
            "{}",
            second.len()
        );
        unlink(&name).unwrap();
        assert!(Mapping::open(&name).is_err());
        // SAFETY: both mappings are at least 3 pages, and no other thread has them.
        unsafe {
            first.as_ptr().add(5000).write(0x5a);
            assert_eq!(second.as_ptr().add(5000).read(), 0x5a);
            assert_eq!(
                second.as_ptr().add(5001).read(),
                0,
                "a new object reads as zeros"
            );
        }
    }
}
