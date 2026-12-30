// SPDX-License-Identifier: Apache-2.0
//! The library the macOS app loads. The engine's C functions are exported from
//! it under their own names, beside those of the finished rows.
#![cfg(target_os = "macos")]

use sweepersim_engine as _;

#[no_mangle]
pub extern "C" fn sweepersim_words_trial_v1() -> u32 {
    sweepersim_gui_shared::VERSION.len() as u32
}
