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

pub(super) unsafe fn path(p: *const c_char, name: &str) -> Result<PathBuf, String> {
    unsafe { text(p, name, MAX_PATH) }.map(PathBuf::from)
}

/// Per-session AP options. None explicitly inherits the launch defaults.
/// The record descriptor remains an independent, caller-supplied resource.
#[derive(Clone, Default)]
pub(super) struct RunOptions {
    pub(super) power: Option<bool>,
    pub(super) worker: Option<PathBuf>,
}

impl RunOptions {
    pub(super) fn board_power(&self) -> bool {
        self.power.unwrap_or_else(|| std::env::var_os("SWEEPERSIM_TELEMETRY_POWER").is_some_and(|v| v == "1"))
    }
}

/// Inheriting preserves the launch argument for this processor alone.
#[derive(Clone, Default)]
pub(super) enum Processor {
    #[default]
    Inherit,
    Image(PathBuf),
    Library(PathBuf),
}

#[derive(Clone, Default)]
pub(super) struct BoardOverrides {
    pub(super) ap: Processor,
    pub(super) mcu: Processor,
}

impl BoardOverrides {
    pub(super) fn require_unset(&self) -> Result<(), String> {
        match (&self.ap, &self.mcu) {
            (Processor::Inherit, Processor::Inherit) => Ok(()),
            _ => Err("per-processor selections require a board session".into()),
        }
    }

    pub(super) fn registers(&self) -> crate::library_runner::register_library::Selection {
        let local = |slot: &Processor| match slot {
            Processor::Library(path) => Some(path.clone()),
            _ => None,
        };
        let ap = local(&self.ap);
        let custom_serial = ap.is_some() && matches!(self.mcu, Processor::Image(_));
        crate::library_runner::register_library::Selection { ap, mcu: local(&self.mcu), custom_serial }
    }
}
