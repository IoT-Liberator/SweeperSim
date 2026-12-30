// SPDX-License-Identifier: Apache-2.0
//! Holds off the computer's sleep while a run goes on; the display may sleep.
use windows::Win32::System::Power::{SetThreadExecutionState, ES_CONTINUOUS, ES_SYSTEM_REQUIRED};

/// The request belongs to the thread that made it, so only the window's thread
/// holds one.
#[derive(Default)]
pub(crate) struct Awake {
    held: bool,
}

impl Awake {
    pub(crate) fn hold(&mut self, wanted: bool) {
        if wanted == self.held {
            return;
        }
        let required = if wanted {
            ES_SYSTEM_REQUIRED
        } else {
            Default::default()
        };
        // SAFETY: sets a flag of the calling thread.
        unsafe { SetThreadExecutionState(ES_CONTINUOUS | required) };
        self.held = wanted;
    }
}

impl Drop for Awake {
    fn drop(&mut self) {
        self.hold(false);
    }
}
