// SPDX-License-Identifier: Apache-2.0
//! The functions of `app.h`: one handle over the session of `gui/shared`,
//! which belongs to the main thread.
mod actions;
mod exports;
mod form;
mod read;
mod rows;
mod said;
mod state;
#[cfg(test)]
mod tests;
mod watch;

use crate::abi::{status, text, Write};
use form::Form;
use rows::Gap;
use said::Said;
use serde::Deserialize;
use state::State;
use std::{
    ffi::{c_char, c_void},
    panic::{catch_unwind, AssertUnwindSafe},
    path::PathBuf,
    ptr,
    sync::{Arc, Mutex},
};
use sweepersim_gui_shared::{
    chip_id,
    preferences::{Preferences, Saver},
    set_places, strings, Places, Recordings, Session, SessionHost, Settings,
};

/// The handle.
pub struct App {
    host: SessionHost,
    run: Option<Session>,
    /// Sessions opened so far: the number of the run.
    runs: u64,
    wants: actions::Wants,
    watch: watch::Watcher,
    /// The run as the last poll found it, in words.
    said: Said,
    /// The spans without transfers, as they are lent.
    gaps: Vec<Gap>,
    /// What the revisions of the handle's own counting were counted from.
    seen: state::Seen,
    /// The choices for the next run, and the session screen's draft of them.
    applied: Form,
    draft: Form,
    /// Counts the choices that differ from the ones before.
    revision: u64,
    /// The remembered robot that is gone is still to be named.
    gone_robot: bool,
    /// What is remembered, with the thread that writes it.
    kept: Option<(Preferences, Saver)>,
    /// The app's folder for what it keeps.
    folder: Option<PathBuf>,
    /// What the newest job for the chip ID field has read.
    looked: Arc<Mutex<Option<chip_id::Looked>>>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Config {
    resources: PathBuf,
    libraries: PathBuf,
    recordings: PathBuf,
    language: String,
    /// Where the robot and files last chosen and the board paths are kept;
    /// none keeps none.
    #[serde(default)]
    preferences: Option<PathBuf>,
    /// What `--robot` named.
    #[serde(default)]
    robot: String,
    /// The images a build of one's own brings.
    #[serde(default)]
    flash: PathBuf,
    #[serde(default)]
    boot: PathBuf,
}

/// The settings the app starts with: what `--robot` names, else what was last
/// chosen, else the images of the build where it brings both, else the
/// examples. It reads the robots.
fn first(config: &Config, kept: Option<&Preferences>) -> Settings {
    let base = Settings {
        robot: config.robot.clone(),
        ..Settings::default()
    };
    let chosen = kept.map(|kept| &kept.chosen);
    let mut cfg = chosen.map_or_else(|| base.clone(), |chosen| chosen.form(&base));
    // What is offered again is shown as it was: nothing is filled in beside it.
    let remembered = base.robot.is_empty()
        && cfg.gone_robot.is_none()
        && chosen.is_some_and(|chosen| chosen.remembers());
    if !remembered {
        if !config.flash.as_os_str().is_empty() && !config.boot.as_os_str().is_empty() {
            cfg.flash = config.flash.clone();
            cfg.boot = config.boot.clone();
        }
        cfg.offer = true;
        cfg.fill_offered();
    }
    cfg
}

impl App {
    fn new(config: Config) -> Self {
        set_places(Places {
            resources: config.resources.clone(),
            libraries: config.libraries.clone(),
            recordings: Recordings {
                folder: config.recordings.clone(),
                telemetry: true,
            },
        });
        strings::set_language(&config.language);
        let kept = config.preferences.as_deref().map(|folder| {
            let file = Preferences::file_in(folder);
            (Preferences::load(&file), Saver::new(file))
        });
        let applied = Form::or_default(&first(&config, kept.as_ref().map(|kept| &kept.0)));
        let mut host = SessionHost::new(Settings::default())
            .without_mesh()
            .with_built_in(Settings::default_scene());
        if let Some((kept, _)) = &kept {
            host.chosen = kept.chosen.clone();
        }
        if let Some(folder) = &config.preferences {
            host.keep_chip_ids_in(folder.clone());
        }
        let mut app = Self {
            host,
            draft: applied.clone(),
            applied,
            revision: 0,
            gone_robot: true,
            kept,
            folder: config.preferences,
            looked: Default::default(),
            run: None,
            runs: 0,
            wants: Default::default(),
            watch: Default::default(),
            said: Said::default(),
            gaps: Vec::new(),
            seen: Default::default(),
        };
        app.said = Said::of(&app.host, None);
        app
    }

    /// Take what has come and start what waits.
    fn take(&mut self) {
        if let Some(run) = &mut self.run {
            run.set_tracing(self.wants.transfers);
            run.show_cloud(self.wants.cloud);
            run.poll();
            if self.wants.power {
                run.electrical();
            }
        }
        match self.host.take_opened() {
            Some(Ok(opened)) => {
                self.runs += 1;
                self.watch.follow(self.runs, opened.session.watch());
                self.run = Some(opened.session);
                self.forget_counted();
            }
            // The host says why; the run before stays.
            Some(Err(_)) | None => {}
        }
        self.host.start_pending(self.run.as_ref());
        // A start clears what was said before: the writer's word comes after.
        if let Some(why) = self.kept.as_ref().and_then(|(_, saver)| saver.failure()) {
            self.host.problem = why;
        }
    }

    fn drop_run(&mut self) {
        self.watch.clear();
        self.run = None;
        self.forget_counted();
    }

    /// Nothing counted of one run stands for another.
    fn forget_counted(&mut self) {
        self.gaps.clear();
        self.seen.new_run();
    }

    /// Poll with `take`; its panic is a fault, and the run it left is dropped.
    fn survive(&mut self, state: &mut State, take: impl FnOnce(&mut Self)) {
        if catch_unwind(AssertUnwindSafe(|| take(self))).is_err() {
            // Nothing of a run that was half taken can be trusted.
            let _ = catch_unwind(AssertUnwindSafe(|| self.drop_run()));
            self.host.problem = strings::error_run_not_followed();
        }
        let _ = catch_unwind(AssertUnwindSafe(|| {
            self.note();
            *state = self.state();
        }));
    }
}

/// The handle behind `app`, if there is one.
///
/// # Safety
/// `app` is NULL or a handle of `sweepersim_app_open_v1` that is not freed, and
/// no other call with it is in progress.
unsafe fn handle<'a>(app: *mut App) -> Option<&'a mut App> {
    // SAFETY: the caller's promise, above: a live handle that nothing else uses.
    unsafe { app.as_mut() }
}

/// # Safety
/// The arguments are as app.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_app_open_v1(
    config_json: *const c_char,
    app: *mut *mut App,
    refusal: Option<Write>,
    user: *mut c_void,
) -> i32 {
    // SAFETY: app.h: a NUL-terminated text, and room for one pointer.
    let config = unsafe { text(config_json) };
    // SAFETY: as above; NULL is refused here.
    let Some(app) = (unsafe { app.as_mut() }) else {
        return 1;
    };
    *app = ptr::null_mut();
    // SAFETY: `refusal` is as app.h says.
    unsafe {
        status(refusal, user, || {
            let config = serde_json::from_str(config).map_err(|e| e.to_string())?;
            *app = Box::into_raw(Box::new(App::new(config)));
            Ok(())
        })
    }
}

/// # Safety
/// The arguments are as app.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_app_poll_v1(app: *mut App, state: *mut State) {
    // SAFETY: app.h: the handle of the calling thread and a state to fill.
    let (Some(app), Some(state)) = (unsafe { handle(app) }, unsafe { state.as_mut() }) else {
        return;
    };
    app.survive(state, App::take);
}

/// # Safety
/// The arguments are as app.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_app_free_v1(app: *mut App) {
    if !app.is_null() {
        // SAFETY: app.h: the pointer `open` gave, freed once.
        let app = unsafe { Box::from_raw(app) };
        let _ = catch_unwind(AssertUnwindSafe(move || drop(app)));
    }
}

impl Drop for App {
    fn drop(&mut self) {
        self.watch.clear();
    }
}
