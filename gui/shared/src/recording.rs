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

/// Where the events of a run recorded into `telemetry` go.
pub(crate) fn events_file(telemetry: &Path) -> PathBuf {
    telemetry.with_extension("jsonl")
}

/// The files of a run's recording, made before it starts.
pub(crate) struct Capture {
    pub path: PathBuf,
    pub power: bool,
    events: Option<fs::File>,
}

fn create(path: &Path) -> Result<fs::File> {
    fs::OpenOptions::new()
        .create_new(true)
        .write(true)
        .open(path)
        .map_err(err)
}

impl Capture {
    /// Make the new files where ones are asked for.
    pub(crate) fn create(config: &Settings) -> Result<(Self, Option<Recording>)> {
        let power = config.board() && config.power;
        let path = config.record.clone();
        let (mut record, mut events) = (None, None);
        if !path.as_os_str().is_empty() {
            record = Some(Recording {
                file: create(&path)?,
                power,
            });
            events = Some(create(&events_file(&path))?);
        }
        Ok((
            Self {
                path,
                power,
                events,
            },
            record,
        ))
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
