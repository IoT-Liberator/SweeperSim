// SPDX-License-Identifier: Apache-2.0
//! The library the macOS app loads: the engine's C functions, exported from it
//! under their own names, and those of `words.h`, which hand the app the rows
//! `gui/shared` words for the Linux and Windows apps.
#![cfg(target_os = "macos")]

mod abi;
mod app;
mod column;
mod mcu;
mod names;
mod pages;
mod run;
mod shell;

use sweepersim_engine as _;
