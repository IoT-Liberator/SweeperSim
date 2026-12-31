// SPDX-License-Identifier: Apache-2.0
//! A flash image that a run writes to is that run's alone: another run, of this
//! program or of another, is refused.
//!
//! The image may lie on a network system, whose locks can bar others from the
//! bytes they cover, or which has none. So one byte far beyond the image is
//! locked, and where that cannot be done the run goes on without a lock.
//!
//! The image is written by the worker process that runs the guest, through its
//! own handle: `unicorn-worker` for the S50 (its `flash` disk), or
//! `hypervisor-worker` for the K10+ (`open_rk3308`, the NAND). The person is
//! told before the run that it changes the image: `description/choices.rs`
//! gives each such image's form that warning.

use crate::messages::Message;
use std::{
    fs::{File, OpenOptions},
    io,
    path::Path,
};
use sweepersim_error::Error;

/// The byte that stands for the whole image.
const LOCKED_BYTE: u64 = 1 << 62;

/// Held for as long as the image is open for writing.
pub(super) struct ImageLock(#[allow(dead_code)] File);

impl ImageLock {
    pub(super) fn take(image: &Path) -> Result<Self, Error> {
        Self::take_with(image, lock)
    }

    /// `lock` answers false if another has the image.
    fn take_with(image: &Path, lock: impl Fn(&File) -> io::Result<bool>) -> Result<Self, Error> {
        let name = image.display().to_string();
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .open(image)
            .map_err(|e| match e.kind() {
                io::ErrorKind::PermissionDenied | io::ErrorKind::ReadOnlyFilesystem => {
                    Error::refused(Message::ImageReadOnly { file: &name }.text())
                }
                _ => Error::io(format!("{name}: {e}"), e),
            })?;
        if matches!(lock(&file), Ok(false)) {
            return Err(Error::fault(Message::ImageInUse { file: &name }.text()));
        }
        Ok(Self(file))
    }
}

/// Lock [`LOCKED_BYTE`] for this handle; false if another has it.
#[cfg(unix)]
fn lock(file: &File) -> io::Result<bool> {
    use std::os::fd::AsRawFd;
    // SAFETY: `flock` is plain data.
    let mut range: libc::flock = unsafe { std::mem::zeroed() };
    range.l_type = libc::F_WRLCK as _;
    range.l_start = LOCKED_BYTE as _;
    range.l_len = 1;
    // A lock of the open file, not of the process: a second run in this one is
    // refused too.
    // SAFETY: the descriptor is open while `file` lives, and `range` outlives
    // the call, which does not wait.
    if unsafe { libc::fcntl(file.as_raw_fd(), libc::F_OFD_SETLK, &range) } == 0 {
        return Ok(true);
    }
    let error = io::Error::last_os_error();
    match error.raw_os_error() {
        Some(libc::EAGAIN | libc::EACCES) => Ok(false),
        _ => Err(error),
    }
}

/// Lock [`LOCKED_BYTE`] for this handle; false if another has it.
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
        fn LockFileEx(
            file: *mut c_void,
            flags: u32,
            reserved: u32,
            low: u32,
            high: u32,
            at: *mut Overlapped,
        ) -> i32;
    }
    const EXCLUSIVE_WITHOUT_WAITING: u32 = 2 | 1;
    const LOCK_VIOLATION: i32 = 33;
    let mut at = Overlapped {
        internal: 0,
        internal_high: 0,
        offset: LOCKED_BYTE as u32,
        offset_high: (LOCKED_BYTE >> 32) as u32,
        event: std::ptr::null_mut(),
    };
    // SAFETY: the handle is open while `file` lives, and `at` outlives the call,
    // which does not wait.
    if unsafe {
        LockFileEx(
            file.as_raw_handle().cast(),
            EXCLUSIVE_WITHOUT_WAITING,
            0,
            1,
            0,
            &mut at,
        )
    } != 0
    {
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

    struct Image(std::path::PathBuf);

    impl Image {
        fn new(name: &str) -> Self {
            let path = std::env::temp_dir()
                .join(format!("sweepersim-image-{name}-{}", std::process::id()));
            std::fs::write(&path, [1; 16]).unwrap();
            Self(path)
        }

        fn writable(&self, writable: bool) {
            let mut permissions = std::fs::metadata(&self.0).unwrap().permissions();
            permissions.set_readonly(!writable);
            std::fs::set_permissions(&self.0, permissions).unwrap();
        }
    }

    impl Drop for Image {
        fn drop(&mut self) {
            self.writable(true);
            let _ = std::fs::remove_file(&self.0);
        }
    }

    #[test]
    fn a_second_run_is_refused_until_the_first_ends() {
        let image = Image::new("held");
        let first = ImageLock::take(&image.0).unwrap();
        let refused = ImageLock::take(&image.0)
            .err()
            .expect("two runs hold one image");
        assert!(
            refused.to_string().contains(image.0.to_str().unwrap()),
            "{refused}"
        );
        // Whoever holds it, the run's own processes read and write it.
        std::fs::write(&image.0, [2; 16]).unwrap();
        assert_eq!(std::fs::read(&image.0).unwrap(), [2; 16]);
        drop(first);
        ImageLock::take(&image.0).unwrap();
    }

    /// A network system may enforce a lock: it must cover none of the image.
    #[cfg(unix)]
    #[test]
    fn a_free_image_stays_free_to_lock_within_its_bytes() {
        use std::os::fd::AsRawFd;
        let image = Image::new("free");
        let _held = ImageLock::take(&image.0).unwrap();
        let other = File::open(&image.0).unwrap();
        // SAFETY: `flock` is plain data.
        let mut range: libc::flock = unsafe { std::mem::zeroed() };
        range.l_type = libc::F_RDLCK as _;
        range.l_len = 1 << 40;
        assert_eq!(
            // SAFETY: the descriptor is open and `range` outlives the call.
            unsafe { libc::fcntl(other.as_raw_fd(), libc::F_OFD_GETLK, &mut range) },
            0
        );
        assert_eq!(i32::from(range.l_type), i32::from(libc::F_UNLCK));
    }

    #[test]
    fn where_locking_is_not_supported_the_run_goes_on_without_a_lock() {
        let image = Image::new("unsupported");
        ImageLock::take_with(&image.0, |_| Err(io::ErrorKind::Unsupported.into())).unwrap();
    }

    #[test]
    fn an_image_that_can_only_be_read_is_refused_by_name() {
        let image = Image::new("read-only");
        image.writable(false);
        // Whoever may write it all the same (root) has nothing to be refused.
        if std::fs::OpenOptions::new()
            .write(true)
            .open(&image.0)
            .is_ok()
        {
            return;
        }
        let refused = ImageLock::take(&image.0)
            .err()
            .expect("an image that cannot be written is taken");
        assert!(
            refused.to_string().contains(image.0.to_str().unwrap()),
            "{refused}"
        );
        assert!(
            refused.to_string().contains("can only be read"),
            "{refused}"
        );
    }
}
