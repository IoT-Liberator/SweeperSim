// SPDX-License-Identifier: Apache-2.0
//! A started run and the thread that commands the engine for it, so that the
//! thread that draws only hands over commands and takes what has come. Every run
//! has its own channels: nothing of one run reaches another.
use std::{
    sync::{
        mpsc::{channel, Receiver, RecvTimeoutError, Sender},
        Arc,
    },
    thread,
    time::Duration,
};
use sweepersim_engine::{
    host::{AppSession, MarkRow},
    session::{Input, Milestone, Pace, SessionState, VirtualDuration},
};

/// What the app asks of its run.
pub(crate) enum Command {
    Resume,
    Pause,
    /// End the run and say how it went.
    Stop,
    /// Run this long and pause.
    Step(VirtualDuration),
    /// Run until this comes and pause.
    RunUntil(Milestone),
    Pace(Pace),
    Trace(bool),
    Input(Input),
    /// Bytes for the console that takes them.
    Type(Vec<u8>),
    /// Take nothing more until the sender of this is gone.
    #[cfg(test)]
    Hold(Receiver<()>),
}

/// What the commands came to.
pub(crate) enum Update {
    Refused(String),
    /// The run has done what was asked of it.
    Done,
    /// The run has taken this drive: m/s forward and rad/s of turn.
    Drove([f64; 2]),
    /// A step is over; the run has reached this many nanoseconds.
    Stepped(u64),
    /// What a run was waiting for has come, or the run was paused first.
    Reached,
    /// The answer to `Pause` or `Resume`, ahead of `Done` or `Refused`: how
    /// many marks the run had told by then.
    Turned {
        pause: bool,
        marks: u64,
        refused: bool,
    },
    /// The run is over, with why it failed.
    Ended(Option<String>),
}

pub(crate) struct EngineRun {
    commands: Sender<Command>,
    pub(crate) updates: Receiver<Update>,
}

impl EngineRun {
    /// Start the thread that commands `run`, which is opened and not yet
    /// started, and do `first` on the calling thread.
    pub(crate) fn start(
        run: Arc<AppSession>,
        first: impl FnOnce(&AppSession) -> Result<(), String>,
    ) -> Result<Self, String> {
        let (commands, asked) = channel();
        let (told, updates) = channel();
        if let Err(why) = first(&run) {
            // Its reader ends with it.
            let _ = run.stop();
            return Err(why);
        }
        thread::Builder::new()
            .name("sweepersim-control".into())
            .spawn(move || control(&run, &asked, &told))
            .map_err(|e| e.to_string())?;
        Ok(Self { commands, updates })
    }

    /// Ask, after what was asked before. Never waits.
    pub(crate) fn send(&self, command: Command) {
        // The thread is gone only after the run is over.
        let _ = self.commands.send(command);
    }
}

fn control(run: &AppSession, asked: &Receiver<Command>, told: &Sender<Update>) {
    let mut awaiting = false;
    let mut marks = 0;
    loop {
        let command = if awaiting {
            match asked.recv_timeout(Duration::from_millis(10)) {
                Ok(command) => Some(command),
                Err(RecvTimeoutError::Timeout) => None,
                Err(RecvTimeoutError::Disconnected) => break,
            }
        } else {
            match asked.recv() {
                Ok(command) => Some(command),
                Err(_) => break,
            }
        };
        if let Some(command) = command {
            // The app asks for the transfers by itself, not on a user's behalf.
            let asked_by_user = !matches!(command, Command::Trace(_));
            let turn = match command {
                Command::Pause => Some(true),
                Command::Resume => Some(false),
                _ => None,
            };
            let done = match command {
                Command::Resume => run.resume(),
                Command::Pause => run.pause(),
                Command::Stop => {
                    let why = run
                        .stop()
                        .map_or_else(|e| Some(e.to_string()), |state| state.error);
                    let _ = told.send(Update::Ended(why));
                    return;
                }
                Command::Step(length) => {
                    let done = run.step(length);
                    let _ = told.send(Update::Stepped(run.state().map_or(0, |s| s.ns)));
                    done
                }
                Command::RunUntil(milestone) => {
                    let done = run.run_until(milestone);
                    awaiting = done.is_ok();
                    done
                }
                Command::Pace(pace) => run.set_pace(pace),
                Command::Trace(on) => run.set_trace(on),
                Command::Input(input) => {
                    let drive = match input {
                        Input::Drive {
                            forward_m_s,
                            yaw_rad_s,
                        } => Some([forward_m_s, yaw_rad_s]),
                        _ => None,
                    };
                    run.input(input).map(|()| {
                        if let Some(drive) = drive {
                            let _ = told.send(Update::Drove(drive));
                        }
                    })
                }
                Command::Type(bytes) => run.type_console(bytes),
                #[cfg(test)]
                Command::Hold(released) => {
                    let _ = released.recv();
                    Ok(())
                }
            };
            if let Some(pause) = turn {
                let _ = told.send(Update::Turned {
                    pause,
                    marks: marks_told(run, &mut marks),
                    refused: done.is_err(),
                });
            }
            match done {
                Ok(()) if asked_by_user => {
                    let _ = told.send(Update::Done);
                }
                Ok(()) => {}
                // A run that has ended takes nothing, and says why it ended.
                Err(why) => {
                    if run.state().is_ok_and(|s| {
                        !matches!(s.state, SessionState::Stopped | SessionState::Failed)
                    }) {
                        let _ = told.send(Update::Refused(why.to_string()));
                    }
                }
            }
        }
        if awaiting
            && run
                .state()
                .map_or(true, |s| s.state != SessionState::Running)
        {
            awaiting = false;
            let _ = told.send(Update::Reached);
        }
    }
    // The app let the run go.
    let _ = run.stop();
}

/// How many marks the run has told so far; `seen` was the count before.
fn marks_told(run: &AppSession, seen: &mut u64) -> u64 {
    let mut rows = [MarkRow::default(); 64];
    while let Some(taken) = run.marks(*seen, &mut rows) {
        *seen = taken.next;
        if taken.count < rows.len() {
            break;
        }
    }
    *seen
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{fs, path::Path};
    use sweepersim_engine::{
        host::Recording,
        session::{SlotId, SlotImage},
    };

    #[test]
    fn a_recording_that_does_not_close_on_stop_is_told_to_the_app() {
        let file = std::env::temp_dir().join(format!("unwritable-{}.tlm", std::process::id()));
        fs::write(&file, b"").unwrap();
        let scene = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../crates/engine/tests/fixtures/room.json");
        let slots = [(
            SlotId("all".into()),
            SlotImage::FirmwareLibrary {
                path: crate::test_libraries::built("minimal_universal"),
            },
        )];
        let config = AppSession::config("roborock_s50", scene, slots.into()).unwrap();
        // Opened for reading, so that nothing can be written into it.
        let record = Recording {
            file: fs::File::open(&file).unwrap(),
            power: false,
        };
        let run = AppSession::open(config, Default::default(), Some(record)).unwrap();
        let run =
            EngineRun::start(Arc::new(run), |run| run.start().map_err(|e| e.to_string())).unwrap();
        run.send(Command::Stop);
        let why = loop {
            match run
                .updates
                .recv_timeout(Duration::from_secs(60))
                .expect("the run did not end")
            {
                Update::Ended(why) => break why,
                _ => {}
            }
        };
        assert!(
            why.as_deref().is_some_and(|why| why.contains("telemetry")),
            "{why:?}"
        );
        fs::remove_file(file).unwrap();
    }
}
