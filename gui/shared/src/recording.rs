// SPDX-License-Identifier: Apache-2.0
//! The files a run is recorded into: the engine's telemetry where the settings
//! ask for it, and beside it the run's events, as the command line writes them.
use crate::{err, settings::Settings, strings as s, Result};
use std::{
    fs,
    io::{self, BufWriter, Read, Seek, SeekFrom},
    path::{Path, PathBuf},
};
use sweepersim_engine::host::{AppSession, Recording};

/// Where the events of a run recorded into `telemetry` go: `x.tlm` has `x.jsonl`
/// beside it, any other name gets `.jsonl` added.
fn events_file(telemetry: &Path) -> PathBuf {
    if telemetry.extension().is_some_and(|kind| kind == "tlm") {
        return telemetry.with_extension("jsonl");
    }
    let mut name = telemetry.as_os_str().to_owned();
    name.push(".jsonl");
    name.into()
}

fn there_already(file: &Path) -> String {
    s::error_recording_exists(&file.display().to_string())
}

/// Neither file of a recording into `telemetry` is there; none is asked for
/// where it is empty.
pub(crate) fn check_free(telemetry: &Path) -> Result<()> {
    if telemetry.as_os_str().is_empty() {
        return Ok(());
    }
    match [telemetry.to_owned(), events_file(telemetry)]
        .iter()
        .find(|file| file.exists())
    {
        Some(file) => Err(there_already(file)),
        None => Ok(()),
    }
}

/// The files of a run's recording, made before it starts and removed again if
/// it does not.
pub(crate) struct Capture {
    pub path: PathBuf,
    pub power: bool,
    /// The run has started: its files stay.
    pub started: bool,
    events: Option<fs::File>,
}

impl Drop for Capture {
    fn drop(&mut self) {
        if !self.started && !self.path.as_os_str().is_empty() {
            for file in [self.path.clone(), events_file(&self.path)] {
                let _ = fs::remove_file(file);
            }
        }
    }
}

fn create(path: &Path) -> Result<fs::File> {
    fs::OpenOptions::new()
        .create_new(true)
        .write(true)
        .open(path)
        .map_err(|e| match e.kind() {
            io::ErrorKind::AlreadyExists => there_already(path),
            _ => s::error_recording_not_made(&path.display().to_string(), &e.to_string()),
        })
}

impl Capture {
    /// Make the new files where ones are asked for.
    pub(crate) fn create(config: &Settings) -> Result<(Self, Option<Recording>)> {
        let power = config.board() && config.power;
        let path = config.record.clone();
        let (mut record, mut events) = (None, None);
        if !path.as_os_str().is_empty() {
            let file = create(&path)?;
            events = Some(create(&events_file(&path)).inspect_err(|_| {
                // Both files or none.
                let _ = fs::remove_file(&path);
            })?);
            record = Some(Recording { file, power });
        }
        Ok((
            Self {
                path,
                power,
                started: false,
                events,
            },
            record,
        ))
    }

    /// Where the run's events go, if it is recorded.
    pub(crate) fn events_path(&self) -> Option<PathBuf> {
        (!self.path.as_os_str().is_empty()).then(|| events_file(&self.path))
    }

    /// Ask the engine to write the run's events; before the start.
    pub(crate) fn record_events(&mut self, run: &AppSession) -> Result<()> {
        match self.events.take() {
            Some(file) => run.record_events(Box::new(BufWriter::new(file))),
            None => Ok(()),
        }
    }

    /// Check that the telemetry file of a finished run is whole.
    pub(crate) fn verify(&self) -> Result<()> {
        if self.path.as_os_str().is_empty() {
            return Err(s::fault_no_recording());
        }
        let mut f = fs::File::open(&self.path).map_err(err)?;
        let mut magic = [0; 8];
        let mut footer = [0; 8];
        let read = |e: io::Error| err(e);
        f.read_exact(&mut magic).map_err(read)?;
        f.seek(SeekFrom::End(-8)).map_err(read)?;
        f.read_exact(&mut footer).map_err(read)?;
        let expected: &[u8; 8] = if self.power { b"RSimTLM2" } else { b"RSimTLM1" };
        if &magic != expected || &footer != b"RSimIDX1" {
            return Err(s::fault_missing_recording_header_or_index());
        }
        Ok(())
    }
}
