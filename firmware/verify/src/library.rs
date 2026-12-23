// SPDX-License-Identifier: Apache-2.0
//! Test-only dynamic loading. Runtime and SIL binaries produced by this build.
use std::{
    ffi::{c_char, c_void, CStr},
    path::Path,
};
#[cfg(unix)]
#[cfg_attr(target_os = "linux", link(name = "dl"))]
extern "C" {
    fn dlopen(name: *const c_char, flags: i32) -> *mut c_void;
    fn dlsym(lib: *mut c_void, name: *const c_char) -> *mut c_void;
    fn dlclose(lib: *mut c_void) -> i32;
}
#[cfg(windows)]
#[link(name = "kernel32")]
extern "system" {
    fn LoadLibraryW(name: *const u16) -> *mut c_void;
    fn GetProcAddress(lib: *mut c_void, name: *const c_char) -> *mut c_void;
    fn FreeLibrary(lib: *mut c_void) -> i32;
}

pub struct Library(*mut c_void);
impl Library {
    pub fn open(path: &Path) -> Self {
        #[cfg(unix)]
        let handle = unsafe {
            dlopen(
                std::ffi::CString::new(path.to_str().unwrap())
                    .unwrap()
                    .as_ptr(),
                2,
            )
        };
        #[cfg(windows)]
        let handle = {
            use std::os::windows::ffi::OsStrExt;
            let wide: Vec<_> = path.as_os_str().encode_wide().chain([0]).collect();
            unsafe { LoadLibraryW(wide.as_ptr()) }
        };
        assert!(!handle.is_null(), "Cannot open {}", path.display());
        Self(handle)
    }
    pub unsafe fn address(&self, name: &CStr) -> *mut c_void {
        #[cfg(unix)]
        let pointer = unsafe { dlsym(self.0, name.as_ptr()) };
        #[cfg(windows)]
        let pointer = unsafe { GetProcAddress(self.0, name.as_ptr()) };
        assert!(!pointer.is_null(), "missing {name:?}");
        pointer
    }
}
impl Drop for Library {
    fn drop(&mut self) {
        #[cfg(unix)]
        unsafe {
            dlclose(self.0);
        }
        #[cfg(windows)]
        unsafe {
            FreeLibrary(self.0);
        }
    }
}
