// SPDX-License-Identifier: Apache-2.0
//! Whether this process makes parts of its next run ready ahead. An app does:
//! it starts one run after another. The command line and MCP do no work for a
//! run that may never come.

use std::sync::atomic::{AtomicBool, Ordering};

static ON: AtomicBool = AtomicBool::new(false);

pub(crate) fn turn_on() {
    ON.store(true, Ordering::Relaxed);
}

pub(crate) fn on() -> bool {
    ON.load(Ordering::Relaxed)
}
