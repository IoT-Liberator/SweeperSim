// SPDX-License-Identifier: Apache-2.0
//! What the window tells the app: `sweepersim_app_do_v1`.
use super::{form::FormChange, handle, said::removable, App};
use crate::abi::{status, text, Write};
use serde::Deserialize;
use std::{
    ffi::{c_char, c_void},
    path::PathBuf,
};
use sweepersim_gui_shared::{choices, cpu_engine::CpuEngine, parts::PanelKey, Settings};

/// What is on screen, which the run is asked to give.
#[derive(Clone, Copy, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub(super) struct Wants {
    pub transfers: bool,
    pub cloud: bool,
    pub power: bool,
}

/// What a session is asked to run.
#[derive(Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
struct Start {
    robot: String,
    scene: PathBuf,
    flash: PathBuf,
    boot: PathBuf,
    kernel: PathBuf,
    linux_image: PathBuf,
    linux_library: bool,
    map_saving: bool,
    cpu: CpuEngine,
    whole: PathBuf,
    mcu: PathBuf,
    nav: PathBuf,
    record: PathBuf,
    power: bool,
}

impl From<Start> for Settings {
    fn from(start: Start) -> Self {
        Settings {
            robot: start.robot,
            scene: start.scene,
            flash: start.flash,
            boot: start.boot,
            kernel: start.kernel,
            linux_image: start.linux_image,
            linux_library: start.linux_library,
            map_saving: start.map_saving,
            cpu: start.cpu,
            whole: start.whole,
            mcu: start.mcu,
            nav: start.nav,
            record: start.record,
            power: start.power,
            ..Settings::default()
        }
    }
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case")]
enum Action {
    Start(Box<Start>),
    /// Start with the choices applied, in this scene.
    Run(PathBuf),
    Form(FormChange),
    Play,
    Stop,
    Again,
    Close,
    Step(u64),
    Speed(usize),
    Key(String),
    Command(String),
    Fit(String, bool),
    Drive(f64, f64),
    Place(f64, f64, f64),
    Until(Goal),
    Type(String),
    Wants(Wants),
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case")]
enum Goal {
    McuReply,
    ImuRead,
}

impl App {
    /// Change the draft of the session screen, or what it is a draft of.
    fn form(&mut self, change: FormChange) -> Result<(), String> {
        match change {
            FormChange::Open => {
                self.draft = self.applied.clone();
                // A recording is one run's.
                self.draft.used();
                Ok(())
            }
            FormChange::Apply => {
                if !self.draft.same(&self.applied) {
                    self.revision += 1;
                }
                self.applied = self.draft.clone();
                Ok(())
            }
            FormChange::ChipIdLooked => {
                let looked = self.looked.lock().unwrap_or_else(|e| e.into_inner());
                if let Some(looked) = looked.clone() {
                    self.draft.chip_id_looked(looked);
                }
                Ok(())
            }
            change => self.draft.change(change),
        }
    }

    /// Start a run with the choices applied, and remember them.
    fn start_chosen(&mut self, scene: PathBuf) -> Result<(), String> {
        let settings = self.applied.run(&scene)?;
        self.applied.used();
        self.gone_robot = false;
        self.host.chosen.remember(&settings);
        if let Some((kept, saver)) = &mut self.kept {
            kept.chosen = self.host.chosen.clone();
            saver.save(kept);
        }
        self.host.restart(settings, self.run.as_mut());
        Ok(())
    }

    fn apply(&mut self, action: Action) -> Result<(), String> {
        let action = match action {
            Action::Run(scene) => return self.start_chosen(scene).map(|()| self.start_waiting()),
            Action::Form(change) => return self.form(change),
            other => other,
        };
        let run = self.run.as_mut();
        match action {
            Action::Start(start) => self.host.restart((*start).into(), run),
            Action::Play => self.host.play(run),
            Action::Stop => self.host.stop(run),
            Action::Again => self.host.again(run),
            Action::Close => {
                self.host.close(run);
                // The quit that follows would cut the writing off.
                if let Some((_, saver)) = &self.kept {
                    saver.finish();
                }
            }
            Action::Speed(index) => {
                if index >= choices::speeds().len() {
                    return Err(format!("there is no speed {index}"));
                }
                self.host.set_speed(index, run);
            }
            Action::Step(ticks) => {
                if let Some(run) = run {
                    run.advance(ticks);
                }
            }
            Action::Key(id) => {
                let key = PanelKey::ALL.into_iter().find(|key| key.button() == id);
                let key = key.ok_or_else(|| format!("there is no key {id}"))?;
                if let Some(run) = run {
                    run.key(key);
                }
            }
            Action::Command(id) => {
                if let Some(run) = run {
                    run.command(&id);
                }
            }
            Action::Fit(id, fitted) => {
                let part = removable(&id).ok_or_else(|| format!("there is no part {id}"))?;
                if let Some(run) = run {
                    run.fit(part, fitted);
                }
            }
            Action::Drive(forward, yaw) => {
                if let Some(run) = run {
                    run.drive(forward * 1000., yaw, false);
                }
            }
            Action::Place(x, y, yaw) => {
                if let Some(run) = run {
                    run.pause_for_pose();
                    run.place(x, y, yaw);
                }
            }
            Action::Until(goal) => {
                if let Some(run) = run {
                    run.until_next(matches!(goal, Goal::McuReply));
                }
            }
            Action::Type(line) => {
                if let Some(run) = run {
                    run.uart(&line);
                }
            }
            Action::Wants(wants) => self.wants = wants,
            Action::Run(_) | Action::Form(_) => {}
        }
        self.start_waiting();
        Ok(())
    }

    /// What waits for nothing starts now.
    fn start_waiting(&mut self) {
        self.host.start_pending(self.run.as_ref());
    }
}

/// # Safety
/// The arguments are as app.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_app_do_v1(
    app: *mut App,
    action_json: *const c_char,
    refusal: Option<Write>,
    user: *mut c_void,
) -> i32 {
    // SAFETY: app.h: the handle of the calling thread and a NUL-terminated text.
    let (app, action) = unsafe { (handle(app), text(action_json)) };
    // SAFETY: `refusal` is as app.h says.
    unsafe {
        status(refusal, user, || {
            let action = serde_json::from_str(action).map_err(|e| e.to_string())?;
            app.ok_or("no app")?.apply(action)
        })
    }
}
