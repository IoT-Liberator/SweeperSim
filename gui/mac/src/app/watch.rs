// SPDX-License-Identifier: Apache-2.0
//! The true place of the run in front, for a thread that draws by itself.
use super::{handle, App};
use std::{
    panic::{catch_unwind, AssertUnwindSafe},
    ptr,
    sync::{Arc, Mutex, MutexGuard},
};
use sweepersim_engine::host::TruthRow;
use sweepersim_gui_shared::Watch;

/// `sweepersim_watch`: the run's number and its watch, shared by the app and
/// every one who asks. Held only while one row is copied.
#[derive(Clone, Default)]
pub struct Watcher(Arc<Mutex<Option<(u64, Watch)>>>);

impl Watcher {
    fn held(&self) -> MutexGuard<'_, Option<(u64, Watch)>> {
        self.0.lock().unwrap_or_else(|e| e.into_inner())
    }

    pub(super) fn follow(&self, run: u64, watch: Watch) {
        *self.held() = Some((run, watch));
    }

    pub(super) fn clear(&self) {
        *self.held() = None;
    }

    fn truth(&self) -> Option<(u64, TruthRow)> {
        let held = self.held();
        let (run, watch) = held.as_ref()?;
        Some((*run, watch.truth()?))
    }
}

/// # Safety
/// The arguments are as app.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_app_watch_v1(app: *mut App) -> *mut Watcher {
    // SAFETY: app.h: the handle of the calling thread.
    let app = unsafe { handle(app) };
    app.map_or(ptr::null_mut(), |app| {
        Box::into_raw(Box::new(app.watch.clone()))
    })
}

/// # Safety
/// The arguments are as app.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_watch_truth_v1(
    watch: *const Watcher,
    run: *mut u64,
    out: *mut TruthRow,
) -> i32 {
    // SAFETY: app.h: a watch that is not freed, which any thread may read, and
    // room for a number and a row.
    let (watch, run, out) = unsafe { (watch.as_ref(), run.as_mut(), out.as_mut()) };
    let told = catch_unwind(AssertUnwindSafe(|| watch?.truth()));
    match (told.ok().flatten(), run, out) {
        (Some((of, truth)), Some(run), Some(out)) => {
            (*run, *out) = (of, truth);
            1
        }
        _ => 0,
    }
}

/// # Safety
/// The arguments are as app.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_watch_free_v1(watch: *mut Watcher) {
    if !watch.is_null() {
        // SAFETY: app.h: the pointer `watch` gave, freed once.
        drop(unsafe { Box::from_raw(watch) });
    }
}
