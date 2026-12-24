// SPDX-License-Identifier: Apache-2.0
//! The simulation engine: the MCU bench, the R16 board, software in the loop,
//! physics and the C interface of the desktop apps. The programs `sweepersim-bench`,
//! `sweepersim` and `sweepersim-slam-replay` are thin callers of this library.

#[cfg(not(any(target_os = "macos", target_os = "linux", windows)))]
compile_error!("the simulator runs on macOS, Linux and Windows");

// The desktop apps' C interface.
mod abi;
mod bench;
mod dock;
/// The engine's sentences, generated from `gui/strings`.
#[allow(dead_code)]
mod messages {
    include!(concat!(env!("OUT_DIR"), "/messages.rs"));
}
// Sessions behind the shared contract.
pub mod host;
mod observe;
mod physics;
mod processor;
// The S50's board around its Linux chip.
mod s50_board;
mod robot;
mod s50_wiring;
mod scene;
mod sensors;
pub mod session;
mod sil;
pub mod slam;
mod tick;

pub use bench::commands;
pub(crate) use bench::{Bench, Options, CHAR_TICKS};
pub(crate) use processor::stm32f103::FLASH_SIZE;
#[cfg(test)]
pub(crate) use bench::USART2;
#[cfg(test)]
pub(crate) use processor::stm32f103::FLASH;

// The library's Rust interface keeps its short paths.
pub use observe::latest_io as robot_live;
pub use observe::physics_history;
pub use observe::true_pose as truth;
pub use sil::processor_nodes as nodes;
pub use sweepersim_sil::tape as sil_tape;
pub use slam::record as slam_record;

/// Portable synthetic driver transport for native sessions.
pub mod sil_stream {
    pub use crate::sil::native::{run_direct, run_direct_at};
    pub use sweepersim_sil::{Actuation, Ray, Sensors, stream::*};
}
