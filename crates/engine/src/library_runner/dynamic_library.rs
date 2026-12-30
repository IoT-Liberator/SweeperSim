// SPDX-License-Identifier: Apache-2.0
//! A library file opened by the system's loader, within the time limit of
//! [`stuck_library`], and closed when dropped.

use crate::library_runner::stuck_library;
use std::{
    ffi::c_void,
    path::Path,
    sync::mpsc::{self, RecvTimeoutError},
};

#[cfg(unix)]
use std::{ffi::{c_char, CStr, CString}, os::unix::ffi::OsStrExt};

#[cfg(unix)]
#[cfg_attr(target_os = "linux", link(name = "dl"))]
extern "C" {
    fn dlopen(path: *const c_char, flags: i32) -> *mut c_void;
    fn dlsym(handle: *mut c_void, name: *const c_char) -> *mut c_void;
    fn dlclose(handle: *mut c_void) -> i32;
    fn dlerror() -> *const c_char;
}

#[cfg(unix)]
fn loader_error() -> String {
    unsafe {
        let p = dlerror();
        if p.is_null() {
            "dynamic loader failure".into()
        } else {
            CStr::from_ptr(p).to_string_lossy().into_owned()
        }
    }
}

impl Library {
    /// Load the file at `path`, which the user knows as `shown`; `refused` words
    /// why the loader would not. A load that does not end within the limit of
    /// [`stuck_library`] is left to its thread.
    pub(crate) fn open(path: &Path, shown: &Path, refused: impl FnOnce(String) -> String) -> Result<Self, String> {
        stuck_library::check()?;
        // The wait below has a limit only on a thread that is ready.
        stuck_library::ready_for_a_load();
        let (done, loaded) = mpsc::channel();
        let path = path.to_owned();
        #[cfg(test)]
        stuck_library::order::note("load");
        std::thread::Builder::new()
            .name("sweepersim-loader".into())
            .spawn(move || done.send(Self::load(&path)))
            .map_err(|e| e.to_string())?;
        match loaded.recv_timeout(stuck_library::limit()) {
            Ok(loaded) => loaded.map_err(refused),
            Err(RecvTimeoutError::Timeout) => Err(stuck_library::declare_stuck_library(shown).to_owned()),
            Err(RecvTimeoutError::Disconnected) => Err(refused("the loader thread ended".into())),
        }
    }
}

#[cfg(unix)]
pub(crate) struct Library(*mut c_void);

// SAFETY: a handle of the loader is good on any thread.
#[cfg(unix)]
unsafe impl Send for Library {}

#[cfg(unix)]
impl Library {
    fn load(path: &Path) -> Result<Self, String> {
        let path = std::fs::canonicalize(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let name = CString::new(path.as_os_str().as_bytes()).map_err(|e| e.to_string())?;
        let handle = unsafe { dlopen(name.as_ptr(), 2) }; // RTLD_NOW | RTLD_LOCAL
        if handle.is_null() {
            Err(format!("{}: {}", path.display(), loader_error()))
        } else {
            Ok(Self(handle))
        }
    }

    pub(crate) fn symbol(&self, name: &[u8]) -> Result<*mut c_void, String> {
        unsafe {
            dlerror();
            let symbol = dlsym(self.0, name.as_ptr().cast());
            if symbol.is_null() { Err(loader_error()) } else { Ok(symbol) }
        }
    }
}

#[cfg(windows)]
pub(crate) struct Library(std::mem::ManuallyDrop<libloading::Library>);

#[cfg(windows)]
impl Library {
    fn load(path: &Path) -> Result<Self, String> {
        let path = path.canonicalize().map_err(|e| format!("{}: {e}", path.display()))?;
        // Only the libraries the user chose are loaded here.
        unsafe { libloading::Library::new(&path) }.map(|library| Self(std::mem::ManuallyDrop::new(library)))
            .map_err(|e| format!("{}: {e}", path.display()))
    }

    pub(crate) fn symbol(&self, name: &[u8]) -> Result<*mut c_void, String> {
        unsafe { self.0.get::<*mut c_void>(name) }.map(|s| *s)
            .map_err(|e| format!("{}: {e}", String::from_utf8_lossy(name)))
    }
}

impl Drop for Library {
    fn drop(&mut self) {
        if stuck_library::stuck_library().is_some() {
            return;
        }
        #[cfg(unix)]
        // SAFETY: the handle that load made, closed once.
        unsafe {
            dlclose(self.0);
        }
        #[cfg(windows)]
        // SAFETY: dropped once, here.
        unsafe {
            std::mem::ManuallyDrop::drop(&mut self.0);
        }
    }
}
