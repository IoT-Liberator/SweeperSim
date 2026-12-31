// SPDX-License-Identifier: Apache-2.0
//! The files a run is recorded into: the engine's telemetry where the settings
//! ask for it, and beside it the run's events, as the command line writes them.
//! Only the owner of the computer reads what is made here.
use crate::{err, next_session::Settings, own_recordings, strings as s, Result};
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

/// Make `folder` and what leads to it.
fn make_folder(folder: &Path) -> io::Result<()> {
    let mut builder = fs::DirBuilder::new();
    builder.recursive(true);
    #[cfg(unix)]
    std::os::unix::fs::DirBuilderExt::mode(&mut builder, 0o700);
    builder.create(folder)
}

/// The files of a run's recording, made before it starts and removed again if
/// it does not.
pub(crate) struct Capture {
    /// The telemetry file, empty where none was asked for.
    pub path: PathBuf,
    /// The file of the run's events: beside the telemetry, else one of the
    /// program's own, so that every run of a robot has a log to show.
    log: Option<PathBuf>,
    pub power: bool,
    /// The run has started: its files stay.
    started: bool,
    events: Option<fs::File>,
    /// The folder of the app's own recordings, where this is one of them.
    own: Option<PathBuf>,
    /// What keeps the files of this one while the run is there.
    held: Vec<fs::File>,
}

impl Drop for Capture {
    fn drop(&mut self) {
        if !self.started {
            self.held.clear();
            let telemetry = (!self.path.as_os_str().is_empty()).then_some(&self.path);
            for file in telemetry.into_iter().chain(&self.log) {
                let _ = fs::remove_file(file);
            }
        }
    }
}

/// A new file; never one that is there, or what a link points to.
fn create(path: &Path) -> Result<fs::File> {
    let mut options = fs::OpenOptions::new();
    options.create_new(true).write(true);
    #[cfg(unix)]
    std::os::unix::fs::OpenOptionsExt::mode(&mut options, 0o600);
    options.open(path).map_err(|e| match e.kind() {
        io::ErrorKind::AlreadyExists => there_already(path),
        _ => s::error_recording_not_made(&path.display().to_string(), &e.to_string()),
    })
}

impl Capture {
    /// Make the new files where ones are asked for, else those of the app.
    pub(crate) fn create(config: &Settings) -> Result<(Self, Option<Recording>)> {
        let power = config.board() && config.power;
        let kept = crate::paths::recordings();
        let mut path = config.record.clone();
        // No file was chosen, and the MCU alone records none.
        let by_itself = path.as_os_str().is_empty() && !config.bench();
        let mut own = None;
        if by_itself && kept.telemetry {
            make_folder(&kept.folder).map_err(|e| {
                let folder = kept.folder.display().to_string();
                s::error_recording_not_made(&folder, &e.to_string())
            })?;
            path = kept.folder.join(own_recordings::new_name(true));
            own = Some(kept.folder.clone());
        }
        let (mut record, mut events, mut log) = (None, None, None);
        if !path.as_os_str().is_empty() {
            let file = create(&path)?;
            events = Some(create(&events_file(&path)).inspect_err(|_| {
                // Both files or none.
                let _ = fs::remove_file(&path);
            })?);
            log = Some(events_file(&path));
            record = Some(Recording { file, power });
        } else if by_itself && make_folder(&kept.folder).is_ok() {
            // A run is not refused for want of a log nobody asked for.
            let file = kept.folder.join(own_recordings::new_name(false));
            if let Ok(made) = create(&file) {
                (log, events) = (Some(file), Some(made));
                own = Some(kept.folder.clone());
            }
        }
        let mut held = Vec::new();
        if own.is_some() {
            let telemetry = record.is_some().then_some(&path);
            let files = telemetry.into_iter().chain(&log);
            held.extend(files.filter_map(|file| own_recordings::hold(file)));
        }
        Ok((
            Self {
                path,
                log,
                power,
                started: false,
                events,
                own,
                held,
            },
            record,
        ))
    }

    /// The run has started: its files stay, and where the app named them, the
    /// oldest of its recordings go.
    pub(crate) fn run_started(&mut self) {
        self.started = true;
        if let Some(folder) = &self.own {
            own_recordings::prune(folder);
        }
    }

    /// The file of the run's events.
    pub(crate) fn events_path(&self) -> Option<PathBuf> {
        self.log.clone()
    }

    /// Ask the engine to write the run's events; before the start.
    pub(crate) fn record_events(&mut self, run: &AppSession) -> Result<()> {
        match self.events.take() {
            Some(file) => run
                .record_events(Box::new(BufWriter::new(file)))
                .map_err(|e| e.to_string()),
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
