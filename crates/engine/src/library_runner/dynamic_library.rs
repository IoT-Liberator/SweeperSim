// SPDX-License-Identifier: Apache-2.0
//! A library file opened by the system's loader, within the time limit of
//! [`stuck_library`], and closed when dropped.

use crate::library_runner::stuck_library;
use std::{
    ffi::c_void,
    path::Path,
    sync::mpsc::{self, RecvTimeoutError},
};
use sweepersim_error::{Context, Error};

#[cfg(unix)]
use std::{
    ffi::{c_char, CStr, CString},
    os::unix::ffi::OsStrExt,
};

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
    // SAFETY: dlerror gives null or a string that stays until this thread's next
    // call of the loader; it is copied here.
    unsafe {
        let p = dlerror();
        if p.is_null() {
            "dynamic loader failure".into()
        } else {
            CStr::from_ptr(p).to_string_lossy().into_owned()
        }
    }
}

#[cfg(unix)]
pub(crate) struct Library(*mut c_void);

// SAFETY: a handle of the loader is good on any thread.
#[cfg(unix)]
unsafe impl Send for Library {}

#[cfg(windows)]
pub(crate) struct Library(std::mem::ManuallyDrop<libloading::Library>);

impl Library {
    /// Load the file at `path`, which the user knows as `shown`; `refused` words
    /// why the loader would not. A load that does not end within the limit of
    /// [`stuck_library`] is left to its thread.
    pub(crate) fn open(
        path: &Path,
        shown: &Path,
        refused: impl FnOnce(String) -> String,
    ) -> Result<Self, Error> {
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
            .map_err(|e| Error::fault(e.to_string()).caused_by(e))?;
        match loaded.recv_timeout(stuck_library::limit()) {
            Ok(loaded) => loaded.map_err(|why| Error::damaged(refused(why.to_string()))),
            Err(RecvTimeoutError::Timeout) => Err(Error::unsupported(
                stuck_library::declare_stuck_library(shown).to_owned(),
            )),
            Err(RecvTimeoutError::Disconnected) => {
                Err(Error::fault(refused("the loader thread ended".into())))
            }
        }
    }
}

#[cfg(unix)]
impl Library {
    fn load(path: &Path) -> Result<Self, Error> {
        let path = std::fs::canonicalize(path).context(path.display())?;
        let name = CString::new(path.as_os_str().as_bytes())
            .map_err(|e| Error::fault(e.to_string()).caused_by(e))?;
        // SAFETY: `name` is a CString. The file's own start-up code runs: it is a
        // library the user chose to run.
        let handle = unsafe { dlopen(name.as_ptr(), 2) }; // RTLD_NOW | RTLD_LOCAL
        if handle.is_null() {
            Err(Error::fault(format!(
                "{}: {}",
                path.display(),
                loader_error()
            )))
        } else {
            Ok(Self(handle))
        }
    }

    /// `name` ends in its only zero byte.
    pub(crate) fn symbol(&self, name: &[u8]) -> Result<*mut c_void, Error> {
        let name = CStr::from_bytes_with_nul(name)
            .map_err(|e| Error::fault(e.to_string()).caused_by(e))?;
        // SAFETY: a handle that is open while `self` is, and a NUL-terminated
        // name; dlerror only clears this thread's last failure.
        unsafe {
            dlerror();
            let symbol = dlsym(self.0, name.as_ptr());
            if symbol.is_null() {
                Err(Error::fault(loader_error()))
            } else {
                Ok(symbol)
            }
        }
    }
}

#[cfg(windows)]
impl Library {
    fn load(path: &Path) -> Result<Self, Error> {
        let path = path.canonicalize().context(path.display())?;
        // SAFETY: only the libraries the user chose are loaded here; their
        // start-up code runs with the user's trust.
        unsafe { libloading::Library::new(&path) }
            .map(|library| Self(std::mem::ManuallyDrop::new(library)))
            .context(path.display())
    }

    pub(crate) fn symbol(&self, name: &[u8]) -> Result<*mut c_void, Error> {
        // SAFETY: the symbol is taken as a plain address and not used here.
        unsafe { self.0.get::<*mut c_void>(name) }
            .map(|s| *s)
            .context(String::from_utf8_lossy(name))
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

#[cfg(all(test, unix))]
mod tests {
    use super::*;

    #[test]
    fn a_name_without_its_zero_byte_is_refused() {
        let path = crate::library_runner::firmware::test_library("counter");
        let library = Library::open(&path, &path, |why| why).unwrap();
        let name = crate::library_runner::loaded::EXPORT;
        assert!(library.symbol(name).is_ok());
        // The zero byte lies just past the slice: only the slice may be read.
        assert!(library.symbol(&name[..name.len() - 1]).is_err());
    }
}
