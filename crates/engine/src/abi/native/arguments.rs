// SPDX-License-Identifier: Apache-2.0
//! Checked conversion of what a caller passes.

use super::*;

pub(super) fn command_line(value: &str) -> Result<&str, String> {
    let line = value.trim_end_matches(['\r', '\n']);
    if line.trim().is_empty() || line.contains(['\r', '\n', '\0']) {
        return Err("expected a single nonempty command".into());
    }
    Ok(line)
}

pub(super) fn duration(seconds: f64) -> Result<Option<f64>, String> {
    if !seconds.is_finite() || seconds < 0.0 {
        return Err("seconds must be finite and nonnegative".into());
    }
    Ok((seconds > 0.0).then_some(seconds))
}

// The caller supplies a valid NUL-terminated C string. Check its length and
// encoding before making an owned copy; null is handled explicitly by callers.
pub(super) unsafe fn text<'a>(p: *const c_char, name: &str, limit: usize) -> Result<&'a str, String> {
    if p.is_null() {
        return Err(format!("missing {name}"));
    }
    let bytes = unsafe { CStr::from_ptr(p) }.to_bytes();
    if bytes.is_empty() || bytes.len() > limit {
        return Err(format!("invalid {name} length (expected 1..={limit} bytes)"));
    }
    std::str::from_utf8(bytes).map_err(|_| format!("{name} is not UTF-8"))
}
