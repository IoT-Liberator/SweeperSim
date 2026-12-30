// SPDX-License-Identifier: Apache-2.0
//! How a function of `words.h` or `app.h` takes its arguments and answers.
use serde_json::Value;
use std::{
    ffi::{c_char, c_void, CStr},
    panic::{catch_unwind, AssertUnwindSafe},
};

/// `sweepersim_write` of session.h.
pub type Write = unsafe extern "C" fn(*mut c_void, *const u8, usize);

/// The text at `text`, empty for NULL.
///
/// # Safety
/// `text` is NULL or a NUL-terminated string that outlives the answer.
pub unsafe fn text<'a>(text: *const c_char) -> &'a str {
    if text.is_null() {
        return "";
    }
    // SAFETY: not NULL, so NUL-terminated and alive for `'a`, as the caller promised.
    unsafe { CStr::from_ptr(text) }.to_str().unwrap_or("")
}

/// Hands what `answer` gives to `out`.
///
/// # Safety
/// `out` takes `user` and a run of bytes, and does not unwind.
pub unsafe fn answer(
    out: Option<Write>,
    user: *mut c_void,
    answer: impl FnOnce() -> Result<Value, String>,
) -> i32 {
    let (status, said) = match catch_unwind(AssertUnwindSafe(answer)) {
        Ok(Ok(value)) => (0, value.to_string()),
        Ok(Err(refused)) => (1, refused),
        Err(_) => (-1, "the app's words panicked".into()),
    };
    if let Some(out) = out {
        // SAFETY: the caller's `out` takes `user` and these bytes.
        unsafe { out(user, said.as_ptr(), said.len()) };
    }
    status
}

/// Does `act`; `out` hears only why it was not done.
///
/// # Safety
/// As [`answer`].
pub unsafe fn status(
    out: Option<Write>,
    user: *mut c_void,
    act: impl FnOnce() -> Result<(), String>,
) -> i32 {
    let (status, said) = match catch_unwind(AssertUnwindSafe(act)) {
        Ok(Ok(())) => return 0,
        Ok(Err(refused)) => (1, refused),
        Err(_) => (-1, "the app panicked".into()),
    };
    if let Some(out) = out {
        // SAFETY: the caller's `out` takes `user` and the bytes for the call.
        unsafe { out(user, said.as_ptr(), said.len()) };
    }
    status
}

/// Hands the text `make` gives to `out`, or why there is none.
///
/// # Safety
/// As [`answer`].
pub unsafe fn answer_text(
    out: Option<Write>,
    user: *mut c_void,
    make: impl FnOnce() -> Result<String, String>,
) -> i32 {
    let (status, said) = match catch_unwind(AssertUnwindSafe(make)) {
        Ok(Ok(text)) => (0, text),
        Ok(Err(refused)) => (1, refused),
        Err(_) => (-1, "the app panicked".into()),
    };
    if let Some(out) = out {
        // SAFETY: the caller's `out` takes `user` and the bytes for the call.
        unsafe { out(user, said.as_ptr(), said.len()) };
    }
    status
}
