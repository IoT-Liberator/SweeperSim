// SPDX-License-Identifier: Apache-2.0
//! What the run says of itself in words, and its consoles: `sweepersim_app_read_v1`.
use super::{handle, App};
use crate::abi::{answer, text, Write};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::ffi::{c_char, c_void};
use sweepersim_gui_shared::{
    parts::{command_title, PanelKey, Parts, Removable},
    strings as s, Session, SessionHost,
};

#[derive(Default, PartialEq, Serialize)]
pub(super) struct Said {
    phase: String,
    fault: String,
    log_file: Option<String>,
    recording: Option<String>,
    commands: Vec<Command>,
    parts: Option<Had>,
}

#[derive(PartialEq, Serialize)]
struct Command {
    id: String,
    title: String,
}

/// What of the window the run has.
#[derive(PartialEq, Serialize)]
struct Had {
    motor_controller: bool,
    mcu_console: bool,
    logic_analyzer: bool,
    robot_map: bool,
    console_input: bool,
    keys: Vec<&'static str>,
    keys_on_robot: bool,
    removable: Vec<Fitted>,
}

#[derive(PartialEq, Serialize)]
struct Fitted {
    id: &'static str,
    fitted: bool,
    enabled: bool,
}

fn had(run: &Session) -> Had {
    let parts: Parts = run.parts;
    let keys = PanelKey::ALL
        .into_iter()
        .filter(|&key| parts.keys[key as usize]);
    let removable = run.removable().into_iter().flatten().map(|item| Fitted {
        id: item.part.id(),
        fitted: item.fitted,
        enabled: item.enabled,
    });
    Had {
        motor_controller: parts.motor_controller,
        mcu_console: parts.mcu_console,
        logic_analyzer: parts.logic_analyzer,
        robot_map: parts.robot_map,
        console_input: parts.console_input,
        keys: keys.map(PanelKey::button).collect(),
        keys_on_robot: parts.keys_on_robot,
        removable: removable.collect(),
    }
}

/// The removable part named `id`.
pub(super) fn removable(id: &str) -> Option<Removable> {
    Removable::ALL.into_iter().find(|part| part.id() == id)
}

impl Said {
    pub(super) fn of(host: &SessionHost, run: Option<&Session>) -> Self {
        // What the app has to say comes ahead of the run's fault, which is of
        // the run before while another starts.
        let fault = match run {
            Some(run) if host.problem.is_empty() && !host.starting() => &run.error,
            _ => &host.problem,
        };
        let phase = match run {
            _ if host.starting() => s::phase_loading(),
            Some(run) if run.running() || fault.is_empty() => run.phase(),
            None if fault.is_empty() => s::phase_ready(),
            _ => s::phase_error(),
        };
        let shown = |path: std::path::PathBuf| path.display().to_string();
        let commands = run.map_or(&[][..], |run| run.parts.commands);
        Self {
            phase,
            fault: fault.clone(),
            log_file: run.and_then(Session::log_file).map(shown),
            recording: run
                .and_then(Session::recording_file)
                .map(|path| path.display().to_string()),
            commands: commands
                .iter()
                .map(|command| Command {
                    id: command.id.into(),
                    title: command_title(command),
                })
                .collect(),
            parts: run.map(had),
        }
    }
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
enum What {
    Said,
    /// The session screen's draft, as it is to be drawn.
    Form,
    /// What the window asks of the choices for the next run.
    Chosen,
    Console {
        linux: bool,
        after: u64,
    },
}

fn read(app: &App, what: &str) -> Result<Value, String> {
    let what = serde_json::from_str(what).map_err(|e| e.to_string())?;
    match what {
        What::Said => serde_json::to_value(&app.said).map_err(|e| e.to_string()),
        What::Form => Ok(app.draft.view(app.gone_robot)),
        What::Chosen => Ok(app.applied.chosen(app.revision)),
        What::Console { linux, after } => Ok(match &app.run {
            Some(run) => {
                let since = run.console_since(linux, after);
                json!({"total": since.total, "lines": since.lines, "waiting": since.waiting})
            }
            None => json!({"total": 0, "lines": [], "waiting": null}),
        }),
    }
}

/// # Safety
/// The arguments are as app.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_app_read_v1(
    app: *mut App,
    what_json: *const c_char,
    out: Option<Write>,
    user: *mut c_void,
) -> i32 {
    // SAFETY: app.h: the handle of the calling thread and a NUL-terminated text.
    let (app, what) = unsafe { (handle(app), text(what_json)) };
    // SAFETY: `out` is as app.h says.
    unsafe { answer(out, user, || read(app.ok_or("no app")?, what)) }
}
