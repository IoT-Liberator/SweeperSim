// SPDX-License-Identifier: Apache-2.0
//! Work on files: what it needs is taken as a copy on the main thread, and it
//! is finished on any other. The CSV files of a run, the saved board paths and
//! the reading of a robot's description.
use super::{handle, App};
use crate::abi::{answer_text, text, Write};
use serde::Deserialize;
use std::{
    ffi::{c_char, c_void},
    fs,
    panic::{catch_unwind, AssertUnwindSafe},
    path::PathBuf,
    ptr,
};
use sweepersim_gui_shared::{catalog, Settings};

/// `sweepersim_job`.
pub struct Job(Box<dyn FnOnce() -> Result<String, String> + Send>);

#[derive(Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
enum Asked {
    Scan,
    Transfers {
        mcu: bool,
        linux: bool,
        tick: u64,
    },
    /// Read a description of the person's own, for the session screen.
    ReadRobot(String),
    Board(Board),
    /// Read the disk for the chip ID field of the screen's draft; the form's
    /// "chip_id_looked" takes what was read.
    ChipId,
}

/// What is done with the saved paths of the emulated board.
#[derive(Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
enum Board {
    /// Whether there are any: `true` or `false`.
    Present,
    /// Keep those of the screen's draft, with this scene.
    Save {
        scene: PathBuf,
    },
    /// Give them as the screen takes them back.
    Load,
    Remove,
}

fn job(app: &App, asked: &str) -> Option<Job> {
    let asked = serde_json::from_str(asked).ok()?;
    let run = || app.run.as_ref();
    Some(match asked {
        Asked::Scan => {
            let csv = run()?.csv(true, false, false, 0);
            Job(Box::new(move || Ok(csv())))
        }
        Asked::Transfers { mcu, linux, tick } => {
            let csv = run()?.csv(false, mcu, linux, tick);
            Job(Box::new(move || Ok(csv())))
        }
        Asked::ReadRobot(file) => Job(Box::new(move || {
            catalog::read(&file).map(|()| String::new())
        })),
        Asked::Board(asked) => board(app, asked)?,
        Asked::ChipId => {
            let ask = app.draft.chip_id_ask(app.folder.as_deref()?)?;
            let into = app.looked.clone();
            Job(Box::new(move || {
                let looked = ask.look();
                *into.lock().unwrap_or_else(|e| e.into_inner()) = Some(looked);
                Ok(String::new())
            }))
        }
    })
}

fn board(app: &App, asked: Board) -> Option<Job> {
    let file = Settings::board_file(app.folder.as_deref()?);
    Some(match asked {
        Board::Present => Job(Box::new(move || Ok(file.is_file().to_string()))),
        Board::Save { scene } => {
            let settings = app.draft.run(&scene);
            Job(Box::new(move || {
                let settings = settings?;
                settings.check()?;
                settings.save(&file).map(|()| String::new())
            }))
        }
        Board::Load => Job(Box::new(move || {
            let settings = Settings::load_board(&file)?;
            serde_json::to_string(&settings).map_err(|e| e.to_string())
        })),
        Board::Remove => Job(Box::new(move || {
            fs::remove_file(&file)
                .map(|()| String::new())
                .map_err(|e| e.to_string())
        })),
    })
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
