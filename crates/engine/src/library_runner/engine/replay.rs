// SPDX-License-Identifier: Apache-2.0
//! Feed a recording's inputs to new builds of the libraries, in the recorded
//! order, and find the first output that differs. Open loop: the world does
//! not react to what the new build commands.
use crate::library_runner::loaded::Loaded;
use crate::messages::Message;
use std::path::{Path, PathBuf};
use sweepersim_error::{Error, Kind};
use sweepersim_firmware::recording::{Recording, ReplayError};

/// The first output that is not what was recorded.
#[derive(Clone, Debug, PartialEq)]
pub struct Difference {
    pub step: u64,
    pub slot: String,
    pub field: String,
    pub recorded: String,
    pub replayed: String,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Report {
    /// Steps fed to the libraries.
    pub steps: u64,
    /// Outputs compared.
    pub compared: u64,
    pub first: Option<Difference>,
    pub header: Vec<(String, String)>,
    /// Things that limit what the answer means.
    pub warnings: Vec<String>,
}

/// The processors of a recording, the navigating one first; `None` if the file
/// is no recording.
pub fn recorded_processors(recording: &Path) -> Option<Vec<String>> {
    Some(
        Recording::open(recording)
            .ok()?
            .processors()
            .into_iter()
            .map(String::from)
            .collect(),
    )
}

/// Replay the recording into a library for each of its processors, given by
/// slot. An error means the replay could not be carried out; a difference is
/// a result, not an error.
pub fn replay(recording: &Path, libraries: &[(String, PathBuf)]) -> Result<Report, Error> {
    let shown = |e: std::io::Error| {
        let sentence = format!("{}: {e}", recording.display());
        Error::io(sentence, e)
    };
    if crate::library_runner::outdated::recording(recording) {
        return Err(Error::fault(Message::LibraryRecordingOutdated.text()));
    }
    let recording = Recording::open(recording).map_err(shown)?;
    let processors: Vec<String> = recording
        .processors()
        .into_iter()
        .map(String::from)
        .collect();
    let library = |processor: &String| libraries.iter().find(|(slot, _)| slot == processor);
    let given: Option<Vec<_>> = processors.iter().map(library).collect();
    let Some(given) = given.filter(|given| given.len() == libraries.len()) else {
        return Err(Error::fault(format!(
            "this recording has the processors {}; give one library for each",
            processors.join(", ")
        )));
    };
    let loaded = given
        .iter()
        .map(|(_, file)| Loaded::open(file))
        .collect::<Result<Vec<_>, _>>()?;
    let tables: Vec<_> = loaded.iter().map(|library| Some(&library.table)).collect();
    let header = recording.header().to_vec();
    let mut warnings = Vec::new();
    if recording.get("from_step").is_some_and(|step| step != "0") {
        warnings.push("the recording starts mid-run: the libraries start fresh, so a stateful core will differ".into());
    }
    // SAFETY: the tables are those of the loaded libraries, which live until the
    // replay has returned.
    let replay = unsafe { recording.replay(&tables) }.map_err(|e| {
        let kind = match e {
            ReplayError::Library(_) => Kind::Refused,
            ReplayError::Read(_) | ReplayError::Damaged(_) => Kind::Damaged,
        };
        Error::new(kind, e.to_string()).caused_by(e)
    })?;
    if replay.truncated {
        warnings.push("the recording was cut short by its size limit".into());
    }
    let first = replay.difference.map(|d| Difference {
        step: d.step,
        slot: d.processor,
        field: d.what,
        recorded: d.recorded,
        replayed: d.replayed,
    });
    Ok(Report {
        steps: replay.steps,
        compared: replay.compared,
        first,
        header,
        warnings,
    })
}
