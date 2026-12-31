// SPDX-License-Identifier: MIT OR Apache-2.0
//! Page-file mappings scoped to this Windows session. The last handle/view
//! disappearing removes the object, including after an abnormal process exit.
use std::ffi::CStr;
use std::io;
use std::os::windows::io::{AsRawHandle, FromRawHandle, OwnedHandle};
use std::ptr;
use windows_sys::Win32::Foundation::{GetLastError, ERROR_ALREADY_EXISTS, INVALID_HANDLE_VALUE};
use windows_sys::Win32::System::Memory::*;

pub struct Mapping {
    ptr: *mut u8,
    len: usize,
    _section: OwnedHandle,
}

// SAFETY: the value owns its view; bytes are reached only through raw pointers, so each user
// synchronises its own reads and writes.
unsafe impl Send for Mapping {}
// SAFETY: as for `Send`: `&Mapping` gives only the pointer and the length.
unsafe impl Sync for Mapping {}

fn local(name: &CStr) -> io::Result<Vec<u16>> {
    let name = name
        .to_str()
        .map_err(io::Error::other)?
        .trim_start_matches('/');
    if name.is_empty() || name.contains(['/', '\\']) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "invalid mapping name",
        ));
    }
    Ok(format!("Local\\{name}\0").encode_utf16().collect())
}

impl Mapping {
    pub fn create(name: &CStr, len: usize) -> io::Result<Self> {
        Self::new_section(local(name)?.as_ptr(), len)
    }

    pub fn anonymous(len: usize) -> io::Result<Self> {
        Self::new_section(ptr::null(), len)
    }

    fn new_section(name: *const u16, len: usize) -> io::Result<Self> {
        if len == 0 || len > isize::MAX as usize {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "invalid mapping size",
            ));
        }
        // SAFETY: `name` is null or NUL-terminated; the returned handle is checked, then owned
        // once.
        unsafe {
            let raw = CreateFileMappingW(
                INVALID_HANDLE_VALUE,
                ptr::null(),
                PAGE_READWRITE,
                ((len as u64) >> 32) as u32,
                len as u32,
                name,
            );
            if raw.is_null() {
                return Err(io::Error::last_os_error());
            }
            let existed = GetLastError() == ERROR_ALREADY_EXISTS;
            let section = OwnedHandle::from_raw_handle(raw);
            if !name.is_null() && existed {
                return Err(io::ErrorKind::AlreadyExists.into());
            }
            Self::map(section, len)
        }
    }

    pub fn open(name: &CStr) -> io::Result<Self> {
        // SAFETY: the name is NUL-terminated and lives through the call; the handle is checked,
        // then owned once.
        unsafe {
            let raw = OpenFileMappingW(FILE_MAP_WRITE | FILE_MAP_READ, 0, local(name)?.as_ptr());
            if raw.is_null() {
                return Err(io::Error::last_os_error());
            }
            Self::map(OwnedHandle::from_raw_handle(raw), 0)
        }
    }

    fn map(section: OwnedHandle, len: usize) -> io::Result<Self> {
        // SAFETY: `section` is a live mapping object; the view is checked, and `info` is writable
        // for its size.
        unsafe {
            let view = MapViewOfFile(
                section.as_raw_handle(),
                FILE_MAP_WRITE | FILE_MAP_READ,
                0,
                0,
                len,
            );
            if view.Value.is_null() {
                return Err(io::Error::last_os_error());
            }
            let mut map = Self {
                ptr: view.Value.cast(),
                len,
                _section: section,
            };
            if len == 0 {
                // Check the actual extent before examining any peer-supplied offsets.
                let mut info = std::mem::zeroed::<MEMORY_BASIC_INFORMATION>();
                if VirtualQuery(view.Value, &mut info, std::mem::size_of_val(&info)) == 0 {
                    return Err(io::Error::last_os_error());
                }
                map.len = info.RegionSize;
            }
            Ok(map)
        }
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
        // SAFETY: `ptr` is the view `map` made, unmapped only here.
        unsafe {
            UnmapViewOfFile(MEMORY_MAPPED_VIEW_ADDRESS {
                Value: self.ptr.cast(),
            });
        }
    }
}

// Windows has no separate unlink. Both peers retain a reference until drop.
pub fn unlink(_: &CStr) -> io::Result<()> {
    Ok(())
}

#[test]
fn section_lives_until_last_view_closes() {
    let name = std::ffi::CString::new(format!("/sws-test.{}", std::process::id())).unwrap();
    let a = Mapping::create(&name, 8192).unwrap();
    assert!(Mapping::create(&name, 4096).is_err());
    let b = Mapping::open(&name).unwrap();
    assert_eq!(b.len(), 8192);
    // SAFETY: byte 5000 is inside the 8192-byte view `a`.
    unsafe {
        a.as_ptr().add(5000).write(42);
    }
    drop(a);
    // SAFETY: byte 5000 is inside the view `b`, which keeps the section.
    assert_eq!(unsafe { b.as_ptr().add(5000).read() }, 42);
    drop(b);
    assert!(Mapping::open(&name).is_err());
}
