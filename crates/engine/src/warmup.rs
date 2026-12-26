// SPDX-License-Identifier: Apache-2.0
//! Process-wide switch for preparing resources for the next desktop session.
//! Opening an app session enables it. A command-line or MCP process leaves it off.

use std::sync::atomic::{AtomicBool, Ordering};

static ENABLED: AtomicBool = AtomicBool::new(false);

pub(crate) fn enable() {
    ENABLED.store(true, Ordering::Relaxed);
}

pub(crate) fn enabled() -> bool {
    ENABLED.load(Ordering::Relaxed)
}
