// SPDX-License-Identifier: Apache-2.0
//! The simulation engine: the MCU bench, the R16 board, software in the loop,
//! physics and the C interface of the desktop apps. The programs `sweepersim-bench`,
//! `sweepersim` and `sweepersim-slam-replay` are thin callers of this library.

// The desktop apps' C interface.
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
mod abi;
mod bench;
mod dock;
// Sessions behind the shared contract; desktop targets with a board runtime.
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
pub mod host;
mod observe;
mod physics;
// The emulated R16 board.
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
mod allwinner_r16;
mod robot;
mod scene;
mod sensors;
pub mod session;
mod sil;
pub mod slam;

pub use bench::commands;
pub(crate) use bench::{Bench, Options, CHAR_TICKS, FLASH_SIZE, MS};
#[cfg(test)]
pub(crate) use bench::{FLASH, USART2};

// The library's Rust interface keeps its short paths.
pub use observe::latest_io as robot_live;
pub use observe::physics_history;
pub use observe::true_pose as truth;
#[cfg(any(unix, windows))]
pub use sil::processor_nodes as nodes;
pub use sweepersim_sil::tape as sil_tape;
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
pub use slam::record as slam_record;

/// Portable synthetic driver transport for native sessions.
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
pub mod sil_stream {
    pub use crate::sil::native::{run_direct, run_direct_at};
    pub use sweepersim_sil::{Actuation, Ray, Sensors, stream::*};
}
