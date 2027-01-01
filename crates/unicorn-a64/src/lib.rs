// SPDX-License-Identifier: GPL-2.0-only
//! An emulated Cortex-A53 behind [`sweepersim_cpu::vcpu::Vcpu`], on the
//! patched Unicorn that `tools/unicorn/build.sh` (`build.ps1`) builds. The
//! machine around it is that of `sweepersim-hypervisor-worker`.
//!
//! The guest's counter is its only clock and advances with the instructions it
//! executes, at [`Settings::rate`] of them a second. Nothing is read from the
//! host's clock: one image, one seed and one build give one run.

mod engine;
mod library;

pub use engine::{Engine, Settings};
pub use library::Unicorn;

/// Added to the command line of a Linux kernel on this CPU. Linux loads every
/// program at a random address, and Unicorn keeps its translations by virtual
/// address: a guest that starts 120 short processes a second then translates
/// 335 000 blocks a second instead of under 300, and takes 2.2 times as long.
pub const KERNEL_ARGUMENTS: &str = "norandmaps";
