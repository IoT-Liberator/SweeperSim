// SPDX-License-Identifier: Apache-2.0
//! What the menus and file panels share with the other apps: the guide's
//! address, what a file panel that saves asks for and the bench's step sizes.
use crate::abi::{answer, Write};
use serde_json::{json, Value};
use std::ffi::c_void;
use sweepersim_gui_shared::{choices, file_dialog::FileDialog, guide_url};

fn saved(dialog: FileDialog) -> Value {
    let pattern = dialog.filter().map(|(_, pattern)| pattern);
    let extension = pattern.as_deref().and_then(|p| p.strip_prefix("*."));
    json!({"extension": extension, "name": dialog.proposed_name()})
}

fn shell() -> Value {
    let steps = choices::STEPS.iter().zip(choices::step_labels());
    let steps = steps.map(|(ticks, title)| json!({"ticks": ticks, "title": title}));
    json!({
        "bench_steps": steps.collect::<Vec<_>>(),
        "guide": guide_url(),
        "recording": saved(FileDialog::Recording),
        "scan": saved(FileDialog::ScanCsv),
        "transfers": saved(FileDialog::TransfersCsv),
    })
}

/// # Safety
/// The arguments are as words.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_words_shell_v1(out: Option<Write>, user: *mut c_void) -> i32 {
    // SAFETY: `out` and `user` are the caller's, as words.h says.
    unsafe { answer(out, user, || Ok(shell())) }
}
