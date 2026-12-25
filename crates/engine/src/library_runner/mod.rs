// SPDX-License-Identifier: Apache-2.0
//! The library runner: firmware libraries as a robot's processors, with no
//! emulated chip, against the shared physics in 1 ms steps.
//! `docs/firmware-interface.md` is the contract of the libraries.
//!
//! The same [`engine::Engine`] backs headless sessions, which step it at any
//! pace and read its typed results, and the apps, whose sessions also write the
//! robot's `POSE x=... y=... yaw=... rays=...` (200 ms) and `SCAN_RAYS [...]`
//! (40 ms) as text, which show the truth to the observer.

pub(crate) mod engine;
pub(crate) mod io_board;
pub(crate) mod firmware;
pub(crate) mod link;
pub(crate) mod loaded;
mod outdated;
pub mod names;
pub mod register_library;
pub(crate) mod recording;
