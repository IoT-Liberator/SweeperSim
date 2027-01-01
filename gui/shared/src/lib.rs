// SPDX-License-Identifier: Apache-2.0
//! Portable desktop session and view adapters for Rust frontends.
pub mod background;
pub mod board;
pub mod brush_floor;
pub mod catalog;
pub mod channels;
pub mod chip_id;
pub mod choices;
pub mod chosen;
pub mod chunks;
pub mod column;
pub mod consoles;
pub mod cpu_engine;
pub mod drawing;
mod electrical;
mod engine_inputs;
mod engine_run;
pub mod file_dialog;
mod first_run_hint;
pub mod geometry;
pub mod inspector;
mod joined_meshes;
pub mod layers;
pub mod map;
pub mod mcu_diagram;
pub mod mcu_fit;
pub mod mcu_live;
pub mod mcu_readouts;
pub mod motion;
pub mod next_session;
mod opened_file;
mod opening;
mod own_recordings;
pub mod parts;
mod paths;
pub mod physics;
pub mod point_cloud;
pub mod preferences;
mod reading;
pub mod readouts;
mod recording;
pub mod reference;
pub mod refresh;
pub mod robot_model;
pub mod scene;
pub mod scene_overlay;
pub mod scene_view;
pub mod self_test;
pub mod session;
mod session_host;
pub mod setup;
pub mod shortcuts;
pub mod speed;
pub mod strings;
pub mod sync;
#[cfg(test)]
mod test_libraries;
pub mod timeline;
pub mod transfers;
pub mod units;
pub use next_session::{scenes, Settings};
pub use opened_file::OpenedFile;
pub use opening::{standing, Opened, Opening, StandingWords};
use paths::{beside, examples};
pub use paths::{
    check_output, example, library, notices, output, present, root, set_places, viewer, Places,
    Recordings,
};
pub(crate) use paths::{libraries, places};
pub use reading::Watch;
pub use session::Session;
pub use session_host::SessionHost;
pub use speed::fixed_speed;
pub use sweepersim_engine::host::{leave_if_library_stuck, PhysicsRow};
pub use sweepersim_engine::VERSION;
/// Where the program's source and issues are, as the About boxes link it.
pub const REPOSITORY: &str = "https://github.com/IoT-Liberator/SweeperSim";

/// The getting-started guide as this version has it.
pub fn guide_url() -> String {
    format!("{REPOSITORY}/blob/v{VERSION}/docs/getting-started.md")
}

/// The MCU's ticks in a second.
pub const HZ: f64 = 72_000_000.;
pub type Result<T> = std::result::Result<T, String>;

/// The MCU tick at or after `ns` nanoseconds of virtual time: the tick a row's
/// time came from.
pub(crate) fn ticks(ns: u64) -> u64 {
    (u128::from(ns) * HZ as u128).div_ceil(1_000_000_000) as u64
}

/// The text of a row's field, which a zero byte ends.
pub(crate) fn text(field: &[u8]) -> std::borrow::Cow<'_, str> {
    String::from_utf8_lossy(field.split(|&b| b == 0).next().unwrap_or_default())
}

pub(crate) fn err(e: impl ToString) -> String {
    e.to_string()
}
