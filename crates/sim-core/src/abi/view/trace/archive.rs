// SPDX-License-Identifier: Apache-2.0
//! Raw session bytes accompany the existing native TLM recorder. This module
//! owns only the two exclusive files and never decodes or samples the stream.
#[cfg(unix)]
use std::os::unix::{
    fs::{DirBuilderExt, OpenOptionsExt},
    io::AsRawFd,
};
#[cfg(windows)]
use std::os::windows::io::AsRawHandle;
use std::{
    ffi::{c_char, CStr},
    fs::{self, DirBuilder, File, OpenOptions},
    io::{self, Write},
    path::{Path, PathBuf},
    ptr, slice,
};

pub struct Archive {
    path: PathBuf,
    raw: File,
    tlm: Option<File>,
    started: bool,
}

fn exclusive(path: &Path) -> io::Result<File> {
    let mut options = OpenOptions::new();
    options.write(true).create_new(true);
    #[cfg(unix)]
    options.mode(0o600);
    options.open(path)
}

/// The recordings directory is created on first use, private to the user. A
/// symbolic link in its place is refused; the caller resolves a chosen link.
fn directory(path: &Path) -> io::Result<PathBuf> {
    let mut builder = DirBuilder::new();
    builder.recursive(true);
    #[cfg(unix)]
    builder.mode(0o700);
    builder.create(path)?;
    let info = path.symlink_metadata()?;
    if !info.is_dir() || info.is_symlink() {
        return Err(io::ErrorKind::PermissionDenied.into());
    }
    Ok(path.to_path_buf())
}

fn open(recordings: &Path, stem: &str, telemetry: bool) -> io::Result<Archive> {
    if stem.is_empty() || stem.contains(['/', '\\', ':']) || recordings.as_os_str().is_empty() {
        return Err(io::ErrorKind::InvalidInput.into());
    }
    let dir = directory(recordings)?;
    let path = dir.join(format!("{stem}.stdout"));
    let raw = exclusive(&path)?;
    let tlm = if telemetry {
        match exclusive(&path.with_extension("tlm")) {
            Ok(f) => Some(f),
            Err(e) => {
                drop(raw);
                let _ = fs::remove_file(path);
                return Err(e);
            }
        }
    } else {
        None
    };
    Ok(Archive {
        path,
        raw,
        tlm,
        started: false,
    })
}

#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_archive_open_v1(
    recordings: *const c_char,
    stem: *const c_char,
    telemetry: u32,
) -> *mut Archive {
    if recordings.is_null() || stem.is_null() {
        return ptr::null_mut();
    }
    let (Ok(root), Ok(id)) = (
        CStr::from_ptr(recordings).to_str(),
        CStr::from_ptr(stem).to_str(),
    ) else {
        return ptr::null_mut();
    };
    match open(Path::new(root), id, telemetry != 0) {
        Ok(a) => Box::into_raw(Box::new(a)),
        Err(_) => ptr::null_mut(),
    }
}

#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_archive_handle_v1(archive: *const Archive) -> isize {
    let Some(file) = archive.as_ref().and_then(|a| a.tlm.as_ref()) else {
        return -1;
    };
    #[cfg(unix)]
    {
        file.as_raw_fd() as isize
    }
    #[cfg(windows)]
    {
        file.as_raw_handle() as isize
    }
}

#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_archive_write_v1(
    archive: *mut Archive,
    data: *const u8,
    bytes: u32,
) -> i32 {
    let Some(a) = archive.as_mut() else {
        return -1;
    };
    if bytes == 0 {
        return 0;
    }
    if data.is_null() {
        return -1;
    }
    a.started = true;
    match a.raw.write_all(slice::from_raw_parts(data, bytes as usize)) {
        Ok(()) => 0,
        Err(_) => -1,
    }
}

#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_archive_close_v1(
    archive: *mut Archive,
    discard: u32,
) -> i32 {
    if archive.is_null() {
        return -1;
    }
    let Archive {
        path,
        raw,
        tlm,
        started,
    } = *Box::from_raw(archive);
    if discard != 0 && !started {
        let paired = tlm.is_some();
        drop((raw, tlm));
        let raw_ok = fs::remove_file(&path).is_ok();
        let tlm_ok = !paired || fs::remove_file(path.with_extension("tlm")).is_ok();
        return if raw_ok && tlm_ok { 0 } else { -1 };
    }
    if raw.sync_data().is_ok() && discard == 0 {
        0
    } else {
        -1
    }
}
