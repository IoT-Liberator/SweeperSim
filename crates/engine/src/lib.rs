// SPDX-License-Identifier: Apache-2.0
//! The simulation engine: the MCU bench, the R16 board, firmware libraries,
//! physics and the C interface of the desktop apps. The programs `sweepersim` and `sweepersim-slam-replay` are thin callers of this library.

#[cfg(not(any(target_os = "macos", target_os = "linux", windows)))]
compile_error!("the simulator runs on macOS, Linux and Windows");

// The desktop apps' C interface.
mod abi;
pub mod derived;
mod description;
mod dock;
/// The engine's sentences, generated from `gui/strings`.
#[allow(dead_code)]
mod messages {
    include!(concat!(env!("OUT_DIR"), "/messages.rs"));
}
// Runs sessions.
pub mod host;
mod observe;
mod physics;
mod pins;
mod processor;
mod robot_classes;
mod scene;
mod sensors;
// What a session takes and says: types and traits.
pub mod session;
mod library_runner;
pub mod slam;
mod tick;
mod warmup;
mod world;
#[cfg(test)]
#[path = "../tests/common/files.rs"]
#[allow(dead_code)]
mod test_files;

/// What a drawing of a run takes beside its rows.
pub mod view {
    pub use crate::abi::view::*;
}
pub(crate) use robot_classes::roborock_s50::mcu::{McuHalf, Options, CHAR_TICKS};
#[cfg(test)]
pub(crate) use robot_classes::roborock_s50::mcu::USART2;
#[cfg(test)]
pub(crate) use processor::stm32f103::FLASH;

// The library's Rust interface keeps its short paths.
pub use scene::packaged::{PackagedScene, PACKAGED_SCENES};
pub use observe::latest_io as robot_live;
pub use observe::physics_history;
pub use observe::readouts::Readouts;
pub use observe::true_pose as truth;
pub use library_runner::names::is_board_signal;
pub use sweepersim_parts::bmi160::counts as imu_counts;
pub use library_runner::register_library as registers;
pub use slam::record as slam_record;
pub use physics::duty_replay::replay_s50 as replay_duty;

/// The version of this SweeperSim, as the file `VERSION` says: what every
/// program and package shows.
pub const VERSION: &str = include_str!("../../../VERSION").trim_ascii();

/// FNV-1a 64, the identity of files named in a recording. Not a security hash.
pub(crate) fn fnv1a64(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |hash, byte| (hash ^ u64::from(*byte)).wrapping_mul(0x100_0000_01b3))
}
