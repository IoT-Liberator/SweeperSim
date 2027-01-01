// SPDX-License-Identifier: Apache-2.0
//! What the run says of itself in words.
use serde::Serialize;
use sweepersim_gui_shared::{
    parts::{command_title, PanelKey, Parts, Removable},
    strings as s, Session, SessionHost,
};

#[derive(Default, PartialEq, Serialize)]
pub(super) struct Said {
    phase: String,
    /// Which engine runs a processor that could be run either way.
    engine: Option<String>,
    fault: String,
    log_file: Option<String>,
    recording: Option<String>,
    /// The scene of the run, which the window is to show.
    scene: Option<String>,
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
            engine: run.and_then(Session::engine_name),
            fault: fault.clone(),
            log_file: run.and_then(Session::log_file).map(shown),
            recording: run
                .and_then(Session::recording_file)
                .map(|path| path.display().to_string()),
            scene: run.map(|run| run.config.scene.display().to_string()),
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
