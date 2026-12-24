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
mod pins;
// The emulated R16 board.
mod allwinner_r16;
mod robot;
mod s50_wiring;
mod scene;
mod sensors;
pub mod session;
mod sil;
pub mod slam;
mod tick;

pub use bench::commands;
pub(crate) use bench::{Bench, Options, CHAR_TICKS, FLASH_SIZE};
#[cfg(test)]
pub(crate) use bench::{FLASH, USART2};

// The library's Rust interface keeps its short paths.
pub use observe::latest_io as robot_live;
pub use observe::physics_history;
pub use observe::true_pose as truth;
pub use sil::names::is_board_signal;
pub use sil::register_library as registers;
pub use slam::record as slam_record;

/// FNV-1a 64, the identity of files named in a recording. Not a security hash.
pub(crate) fn fnv1a64(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |hash, byte| (hash ^ u64::from(*byte)).wrapping_mul(0x100_0000_01b3))
}
