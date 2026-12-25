// SPDX-License-Identifier: Apache-2.0
//! Portable desktop session and view adapters for Rust frontends.
mod assets;
pub mod background;
mod bench;
pub mod catalog;
pub mod choices;
pub mod diagrams;
mod engine_run;
mod engine_view;
mod ffi;
pub mod geometry;
mod paths;
pub mod readouts;
pub mod reference;
pub mod refresh;
pub mod robot_model;
pub mod scene;
pub mod scene_overlay;
pub mod scene_view;
pub mod self_test;
pub mod session;
pub mod settings;
pub mod setup;
pub mod shortcuts;
mod speed;
mod stream;
pub mod strings;
#[cfg(test)]
mod test_libraries;
pub mod timeline;
mod trace;
mod units;
pub use ffi::{Electrical, Live, Map, Mark, Physics, Signals, Truth};
pub use paths::{check_output, example, library, output, root};
pub use session::{Event, Opened, Opening, Ray, Session};
pub use settings::{scenes, Settings};
use std::{ffi::CString, path::Path};
// The declarations of `ffi` are found in the engine linked here.
use sweepersim_engine as _;
pub use timeline::{channel_name, CHANNEL_COUNT};
pub const HZ: f64 = 72_000_000.;
pub type Result<T> = std::result::Result<T, String>;
use paths::{beside, EXAMPLES};
pub(crate) use session::{bounded, collect};
use strings as s;
pub(crate) fn err(e: impl ToString) -> String {
    e.to_string()
}
pub(crate) fn cpath(p: &Path) -> Result<CString> {
    CString::new(p.to_str().ok_or(s::fault_path_is_not_utf_8())?).map_err(err)
}
