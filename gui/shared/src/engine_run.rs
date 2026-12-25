// SPDX-License-Identifier: Apache-2.0
//! A started run and the two threads that talk to the engine for it, so that
//! the thread that draws only hands over commands and takes what has come.
//! Every run has its own channels: nothing of one run reaches another.
use std::{
    sync::{
        mpsc::{channel, Receiver, RecvTimeoutError, Sender},
        Arc,
    },
    thread,
    time::Duration,
};
use sweepersim_engine::{
    host::AppSession,
    session::{Input, Milestone, Pace, SessionState, VirtualDuration},
};

/// What the app asks of its run.
pub(crate) enum Command {
    Resume,
    Pause,
    Stop,
    /// Run this long and pause.
    Step(VirtualDuration),
    /// Run until this comes and pause.
    RunUntil(Milestone),
    Pace(Pace),
    Trace(bool),
    Input(Input),
    /// A panel key whose brush `code` the app shows once the run takes it.
    Key(Input, u32),
    /// Bytes for the console that takes them.
    Type(Vec<u8>),
    /// The text has ended: end the run and say how it went.
    Finish,
    /// Take nothing more until the sender of this is gone.
    #[cfg(test)]
    Hold(Receiver<()>),
}

/// What a run tells the app.
pub(crate) enum Update {
    Text(Vec<u8>),
    /// All of the text has been sent.
    TextEnded,
    Refused(String),
    Accepted(u32),
    Stepped,
    /// What a run was waiting for has come, or the run was paused first.
    Reached,
    /// The run is over, with why it failed.
    Ended(Option<String>),
}

pub(crate) struct EngineRun {
    commands: Sender<Command>,
    pub(crate) updates: Receiver<Update>,
}

impl EngineRun {
    /// Start the threads of `run`, which is opened and not yet started, and
    /// do `first` on the calling thread.
    pub(crate) fn start(
        run: AppSession,
        first: impl FnOnce(&AppSession) -> Result<(), String>,
    ) -> Result<Self, String> {
        let run = Arc::new(run);
        let (commands, asked) = channel();
        let (told, updates) = channel();
        let reader = (run.clone(), told.clone());
        thread::Builder::new()
            .name("sweepersim-text".into())
            .spawn(move || read(&reader.0, &reader.1))
            .map_err(|e| e.to_string())?;
        if let Err(why) = first(&run) {
            // Its text ends with it, and so does the thread that reads it.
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

fn read(run: &AppSession, told: &Sender<Update>) {
    let mut after = 0;
    let mut buffer = vec![0; 64 * 1024];
    while let Some(count @ 1..) = run.read(after, &mut buffer) {
        after += count as u64;
        // An app that let the run go takes nothing: the text is still read, so
        // that the run can end.
        let _ = told.send(Update::Text(buffer[..count].to_vec()));
    }
    let _ = told.send(Update::TextEnded);
}

fn control(run: &AppSession, asked: &Receiver<Command>, told: &Sender<Update>) {
    let mut awaiting = false;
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
            let done = match command {
                Command::Resume => run.resume(),
                Command::Pause => run.pause(),
                Command::Stop => run.stop().map(drop),
                Command::Step(length) => {
                    let done = run.step(length);
                    let _ = told.send(Update::Stepped);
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
                    awaiting &= !matches!(input, Input::Drive { .. });
                    run.input(input)
                }
                Command::Key(input, code) => run.input(input).map(|()| {
                    let _ = told.send(Update::Accepted(code));
                }),
                Command::Type(bytes) => run.type_console(bytes),
                #[cfg(test)]
                Command::Hold(released) => {
                    let _ = released.recv();
                    Ok(())
                }
                Command::Finish => {
                    let why = run.stop().map_or_else(Some, |state| state.error);
                    let _ = told.send(Update::Ended(why));
                    return;
                }
            };
            // A run that has ended takes nothing, and says why it ended.
            if let Err(why) = done {
                if run
                    .state()
                    .is_ok_and(|s| !matches!(s.state, SessionState::Stopped | SessionState::Failed))
                {
                    let _ = told.send(Update::Refused(why));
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
        let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/room.json");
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
        let run = EngineRun::start(run, |run| run.start()).unwrap();
        run.send(Command::Stop);
        let why = loop {
            match run
                .updates
                .recv_timeout(Duration::from_secs(60))
                .expect("the run did not end")
            {
                Update::TextEnded => run.send(Command::Finish),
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
