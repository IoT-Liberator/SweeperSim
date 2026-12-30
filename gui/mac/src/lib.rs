// SPDX-License-Identifier: Apache-2.0
//! The library the macOS app loads: the engine's C functions, exported from it
//! under their own names; the session of `gui/shared` behind the handle of
//! `app.h`, which also words the run as the Linux and Windows apps do; and the
//! two answers of `words.h` that need no run.
#![cfg(target_os = "macos")]

mod abi;
mod app;
mod column;
mod mcu;
mod names;
mod pages;
mod run;
mod shell;
mod taken;

use sweepersim_engine as _;
