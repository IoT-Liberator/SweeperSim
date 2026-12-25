// SPDX-License-Identifier: Apache-2.0
//! A flash image that a run writes to is that run's alone: another run, of this
//! program or of another, is refused.

use crate::messages::Message;
use std::{fs::File, io, path::Path};

/// Held for as long as the image is open for writing.
pub(super) struct ImageLock(#[allow(dead_code)] File);

impl ImageLock {
    pub(super) fn take(image: &Path) -> Result<Self, String> {
        let failed = |e: io::Error| format!("{}: {e}", image.display());
        let file = File::open(image).map_err(failed)?;
        if !lock(&file).map_err(failed)? {
            return Err(Message::ImageInUse { file: &image.display().to_string() }.text());
        }
        Ok(Self(file))
    }
}

/// Lock `file` for this handle; false if another has it.
#[cfg(not(windows))]
fn lock(file: &File) -> io::Result<bool> {
    match file.try_lock() {
        Ok(()) => Ok(true),
        Err(std::fs::TryLockError::WouldBlock) => Ok(false),
        Err(std::fs::TryLockError::Error(e)) => Err(e),
    }
}

/// Lock one byte far beyond the image. A lock on Windows bars every other
/// handle from the bytes it covers, and the worker process reads and writes the
/// image through its own.
#[cfg(windows)]
fn lock(file: &File) -> io::Result<bool> {
    use std::{ffi::c_void, os::windows::io::AsRawHandle};
    #[repr(C)]
    struct Overlapped {
        internal: usize,
        internal_high: usize,
        offset: u32,
        offset_high: u32,
        event: *mut c_void,
    }
    #[link(name = "kernel32")]
    extern "system" {
        fn LockFileEx(file: *mut c_void, flags: u32, reserved: u32, low: u32, high: u32, at: *mut Overlapped) -> i32;
    }
    const EXCLUSIVE_WITHOUT_WAITING: u32 = 2 | 1;
    const LOCK_VIOLATION: i32 = 33;
    let mut at = Overlapped { internal: 0, internal_high: 0, offset: 0, offset_high: 1 << 30, event: std::ptr::null_mut() };
    // SAFETY: the handle is open while `file` lives, and `at` outlives the call,
    // which does not wait.
    if unsafe { LockFileEx(file.as_raw_handle().cast(), EXCLUSIVE_WITHOUT_WAITING, 0, 1, 0, &mut at) } != 0 {
        return Ok(true);
    }
    let error = io::Error::last_os_error();
    if error.raw_os_error() == Some(LOCK_VIOLATION) {
        Ok(false)
    } else {
        Err(error)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_second_run_is_refused_until_the_first_ends() {
        let image = std::env::temp_dir().join(format!("sweepersim-image-{}", std::process::id()));
        std::fs::write(&image, [1; 16]).unwrap();
        let first = ImageLock::take(&image).unwrap();
        let refused = ImageLock::take(&image).err().expect("two runs hold one image");
        assert!(refused.contains(image.to_str().unwrap()), "{refused}");
        // Whoever holds it, the run's own processes read and write it.
        std::fs::write(&image, [2; 16]).unwrap();
        assert_eq!(std::fs::read(&image).unwrap(), [2; 16]);
        drop(first);
        ImageLock::take(&image).unwrap();
        std::fs::remove_file(&image).unwrap();
    }
}
