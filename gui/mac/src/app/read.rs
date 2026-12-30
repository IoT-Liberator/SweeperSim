// SPDX-License-Identifier: Apache-2.0
//! What the views ask by name: `sweepersim_app_read_v1`, and the diagram,
//! which brings the app's measure of its texts. The window says which run it
//! shows and what it alone knows of the robot; the run's values are taken from
//! the session. Before the first run there are none, with or without a handle.
use super::{handle, App};
use crate::{
    abi::{answer, text, Write},
    column::{self, Column},
    mcu::{self, Ask, Frame, Part, Width},
    names, pages,
    run::{self, Map, Run},
    taken::Taken,
};
use serde::Deserialize;
use serde_json::{json, Value};
use std::{
    collections::BTreeMap,
    ffi::{c_char, c_void},
};
use sweepersim_gui_shared::{board::Board, Session};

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
    /// What a robot's channels and peripherals are called.
    Names {
        board: BTreeMap<String, String>,
        lidar: bool,
    },
    Column(Column),
    /// The joints at a step of the physics.
    Joints {
        run: u64,
        lidar: bool,
        tick: u64,
    },
    /// The sync chip, the status bar and the counters.
    Sync(Box<Run>),
    Map(Box<Map>),
    Page(Box<pages::Page>),
    Card(Box<Ask>),
    Detail(Box<Ask>),
    Latest(Box<Ask>),
    Dump(Box<Ask>),
    Registers(Box<Ask>),
}

impl What {
    /// What `run`, the one the window shows, holds of what is asked.
    fn take<'a>(&self, run: impl FnOnce(u64) -> Option<&'a Session>) -> Taken<'a> {
        match self {
            What::Column(ask) => Taken::of(run(ask.run), None, None),
            What::Joints { run: n, tick, .. } => Taken::of(run(*n), None, Some(*tick)),
            What::Page(ask) => Taken::of(run(ask.run), None, ask.tick.or(Some(u64::MAX))),
            What::Card(ask) | What::Detail(ask) | What::Dump(ask) | What::Registers(ask) => {
                Taken::of(run(ask.run), None, None)
            }
            What::Latest(ask) => Taken::of(run(ask.run), ask.row(), None),
            _ => Taken::default(),
        }
    }
}

/// The words of what is asked, from what was taken for it.
fn words(what: What, taken: &Taken) -> Result<Value, String> {
    let part = |part, ask: &Ask| mcu::worded(part, ask, taken, None);
    match what {
        What::Said | What::Form | What::Chosen | What::Console { .. } => {
            Err("not words of a run".into())
        }
        What::Names { board, lidar } => {
            let board: Board = board.into_iter().collect();
            Ok(names::names_of(&board, lidar))
        }
        What::Column(ask) => Ok(column::column_of(&ask, taken)),
        What::Joints { lidar, .. } => {
            let step = taken.physics.as_ref().ok_or("no sample")?;
            Ok(column::joints_of(step, lidar))
        }
        What::Sync(told) => Ok(run::run_of(*told)),
        What::Map(map) => Ok(run::map_of(*map)),
        What::Page(ask) => Ok(json!(pages::page_of(&ask, taken)?)),
        What::Card(ask) => part(Part::Card, &ask),
        What::Detail(ask) => part(Part::Detail, &ask),
        What::Latest(ask) => part(Part::Latest, &ask),
        What::Dump(ask) => part(Part::Dump, &ask),
        What::Registers(ask) => part(Part::Registers, &ask),
    }
}

impl App {
    /// The run numbered `number`, while it is the app's.
    fn shown(&self, number: u64) -> Option<&Session> {
        self.run
            .as_ref()
            .filter(|_| number != 0 && number == self.runs)
    }
}

fn read(app: Option<&App>, what: &str) -> Result<Value, String> {
    let what: What = serde_json::from_str(what).map_err(|e| e.to_string())?;
    match what {
        What::Said => {
            let said = &app.ok_or("no app")?.said;
            serde_json::to_value(said).map_err(|e| e.to_string())
        }
        What::Form => {
            let app = app.ok_or("no app")?;
            Ok(app.draft.view(app.gone_robot))
        }
        What::Chosen => {
            let app = app.ok_or("no app")?;
            Ok(app.applied.chosen(app.revision))
        }
        What::Console { linux, after } => Ok(match app.and_then(|app| app.run.as_ref()) {
            Some(run) => {
                let since = run.console_since(linux, after);
                json!({"total": since.total, "lines": since.lines, "waiting": since.waiting})
            }
            None => json!({"total": 0, "lines": [], "waiting": null}),
        }),
        what => {
            let taken = what.take(|number| app.and_then(|app| app.shown(number)));
            words(what, &taken)
        }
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
    // SAFETY: app.h: NULL or the handle of the calling thread, and a
    // NUL-terminated text.
    let (app, what) = unsafe { (handle(app), text(what_json)) };
    // SAFETY: `out` is as app.h says.
    unsafe { answer(out, user, || read(app.as_deref(), what)) }
}

/// # Safety
/// The arguments are as app.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_app_diagram_v1(
    app: *mut App,
    ask_json: *const c_char,
    measure: Option<Width>,
    measure_user: *mut c_void,
    out: Option<Write>,
    user: *mut c_void,
) -> i32 {
    // SAFETY: app.h: NULL or the handle of the calling thread, and a
    // NUL-terminated text.
    let (app, ask) = unsafe { (handle(app), text(ask_json)) };
    let diagram = || {
        let ask: Ask = serde_json::from_str(ask).map_err(|e| e.to_string())?;
        let run = app.as_deref().and_then(|app| app.shown(ask.run));
        let taken = Taken::of(run, None, None);
        // SAFETY: app.h: the measure takes `measure_user` during this call.
        let frame = measure.map(|width| unsafe { Frame::of(&ask, width, measure_user) });
        mcu::worded(Part::Diagram, &ask, &taken, frame)
    };
    // SAFETY: `out` is as app.h says.
    unsafe { answer(out, user, diagram) }
}

#[cfg(test)]
mod tests;
