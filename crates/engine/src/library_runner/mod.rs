// SPDX-License-Identifier: Apache-2.0
//! The library runner: firmware libraries as a robot's processors, with no
//! emulated chip, against the shared physics in 1 ms steps.
//! `docs/firmware-interface.md` is the contract of the libraries.
//!
//! The same [`engine::Engine`] backs headless sessions, which step it at any
//! pace and read its typed results, and the apps, which are also posted the
//! latest scanner rays every 40 ms.

pub(crate) mod dynamic_library;
pub(crate) mod engine;
pub(crate) mod firmware;
pub(crate) mod io_board;
pub(crate) mod link;
pub(crate) mod loaded;
pub mod names;
mod outdated;
pub(crate) mod recording;
pub mod register_library;
pub(crate) mod stuck_library;
