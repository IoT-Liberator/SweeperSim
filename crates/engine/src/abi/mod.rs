// SPDX-License-Identifier: Apache-2.0
//! The C interface: the robots (`catalog`), a run for other programs
//! (`session`, documented in `session.h`), the soft bodies of a scene before
//! its run (`soft_preview`) and the presentation state the apps share (`view`).

mod asked;
mod catalog;
mod session;
mod soft_preview;
pub(crate) mod view;

use std::{
    ffi::{c_int, c_void},
    panic::{catch_unwind, AssertUnwindSafe},
};
use sweepersim_error::Error;

/// The callback that takes text or bytes out of the engine: `sweepersim_write`
/// of `session.h`.
type WriteFn = unsafe extern "C" fn(*mut c_void, *const u8, usize);

/// The status codes of the calls that answer through a [`WriteFn`].
const OK: c_int = 0;
const FAILED: c_int = 1;
const PANIC: c_int = -1;
/// The sentence of a call that panicked.
const PANICKED: &str = "the engine panicked";

/// Give `write` the outcome and return its status.
///
/// # Safety
/// `write` is callable with `user`.
unsafe fn answer(
    write: Option<WriteFn>,
    user: *mut c_void,
    run: impl FnOnce() -> Result<String, Error>,
) -> c_int {
    let (status, text) = match catch_unwind(AssertUnwindSafe(run)) {
        Ok(Ok(text)) => (OK, text),
        Ok(Err(why)) => (FAILED, why.to_string()),
        Err(_) => (PANIC, PANICKED.into()),
    };
    if let Some(write) = write {
        // SAFETY: the caller's callback and its pointer.
        unsafe { write(user, text.as_ptr(), text.len()) };
    }
    status
}
