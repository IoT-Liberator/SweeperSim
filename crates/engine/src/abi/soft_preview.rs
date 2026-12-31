// SPDX-License-Identifier: Apache-2.0
//! The soft bodies of a scene as they stand before a run, for the macOS app.

use super::WriteFn;
use std::{
    ffi::{c_char, c_int, c_void, CStr},
    panic::{catch_unwind, AssertUnwindSafe},
    path::Path,
};
use sweepersim_error::Error;

const MAX_PATH: usize = 4096;

/// # Safety
/// `p` is null or a NUL-terminated string that stays unchanged for `'a`.
unsafe fn file<'a>(p: *const c_char) -> Result<&'a str, Error> {
    if p.is_null() {
        return Err(Error::refused("no soft file is named"));
    }
    // SAFETY: not null, and NUL-terminated and unchanged for 'a by the caller's
    // promise.
    let bytes = unsafe { CStr::from_ptr(p) }.to_bytes();
    if bytes.is_empty() || bytes.len() > MAX_PATH {
        return Err(Error::refused(format!(
            "invalid soft path length (expected 1..={MAX_PATH} bytes)"
        )));
    }
    std::str::from_utf8(bytes).map_err(|_| Error::refused("the soft path is not UTF-8"))
}

/// Undeformed geometry of a soft XML file. Returns the triangle count (0 for
/// an empty scene); -1 for a path or load error, whose reason goes once as
/// UTF-8 to the optional error callback, for null or misaligned output or a
/// panic; -2 for a capacity above 32768 triangles. Ignore the buffer after a
/// negative result. One triangle is ten native floats: kind (1 sack,
/// 2 upholstery), then three xyz vertices in scene metres. Starts no worker
/// and changes no scene.
///
/// # Safety
/// `path` is a readable NUL-terminated string, `out` separate, aligned and
/// exclusively writable storage for `capacity * 10` floats, and the callback
/// takes `user`.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_soft_preview_v1(
    path: *const c_char,
    out: *mut f32,
    capacity: u32,
    error: Option<WriteFn>,
    user: *mut c_void,
) -> c_int {
    // A bad pointer is refused before a slice is made of it, also for a
    // buffer of no length.
    if out.is_null() || !out.is_aligned() {
        return -1;
    }
    if capacity as usize > crate::physics::soft::MAX_TRIANGLES {
        return -2;
    }
    catch_unwind(AssertUnwindSafe(|| {
        let len = capacity as usize * crate::observe::soft_skin::STRIDE;
        // SAFETY: `out` is not null and aligned, `len` cannot overflow below the
        // triangle limit, and the caller lends that many floats, only written.
        let dst = unsafe { std::slice::from_raw_parts_mut(out, len) };
        // SAFETY: `path` is what this function's caller promised for it.
        match unsafe { file(path) }.and_then(|p| crate::physics::soft::load(Path::new(p))) {
            Ok(specs) => {
                let skins: Vec<_> = specs.iter().map(crate::physics::soft::Skin::rest).collect();
                crate::observe::soft_skin::preview(&skins, dst)
            }
            Err(reason) => {
                if let Some(callback) = error {
                    let reason = reason.to_string();
                    // SAFETY: the caller's callback takes `user`; `reason` lives through the call.
                    unsafe { callback(user, reason.as_ptr(), reason.len()) };
                }
                -1
            }
        }
    }))
    .unwrap_or(-1)
}

#[cfg(test)]
mod tests;
