// SPDX-License-Identifier: Apache-2.0
//! The CSV files of a run, taken as a copy on the main thread and written out
//! on any other.
use super::{handle, App};
use crate::abi::{answer_text, text, Write};
use serde::Deserialize;
use std::{
    ffi::{c_char, c_void},
    panic::{catch_unwind, AssertUnwindSafe},
    ptr,
};

/// `sweepersim_job`.
pub struct Job(Box<dyn FnOnce() -> String + Send>);

#[derive(Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
enum Export {
    Scan,
    Transfers { mcu: bool, linux: bool, tick: u64 },
}

fn job(app: &App, asked: &str) -> Option<Job> {
    let asked = serde_json::from_str(asked).ok()?;
    let run = app.run.as_ref()?;
    Some(Job(match asked {
        Export::Scan => run.csv(true, false, false, 0),
        Export::Transfers { mcu, linux, tick } => run.csv(false, mcu, linux, tick),
    }))
}

/// # Safety
/// The arguments are as app.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_app_job_v1(app: *mut App, job_json: *const c_char) -> *mut Job {
    // SAFETY: app.h: the handle of the calling thread and a NUL-terminated text.
    let (app, asked) = unsafe { (handle(app), text(job_json)) };
    let made = catch_unwind(AssertUnwindSafe(|| job(app?, asked)));
    let made = made.ok().flatten();
    made.map_or(ptr::null_mut(), |job| Box::into_raw(Box::new(job)))
}

/// # Safety
/// The arguments are as app.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_job_finish_v1(
    job: *mut Job,
    out: Option<Write>,
    user: *mut c_void,
) -> i32 {
    if job.is_null() {
        return 1;
    }
    // SAFETY: app.h: the pointer `job` gave, finished once, by one thread.
    let job = unsafe { Box::from_raw(job) };
    // SAFETY: `out` is as app.h says.
    unsafe { answer_text(out, user, job.0) }
}
