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

/// How many logs of its own the program keeps; an hour's run fills some 100 MB.
const OWN_LOGS: usize = 10;

/// Removes the program's own logs in `folder` but the newest `count`.
fn keep_newest(folder: &Path, count: usize) {
    let Ok(entries) = fs::read_dir(folder) else {
        return;
    };
    let mut logs: Vec<_> = entries
        .flatten()
        .filter(|entry| {
            let name = entry.file_name();
            let name = name.to_string_lossy();
            name.starts_with("run-") && name.ends_with(".jsonl")
        })
        .filter_map(|entry| Some((entry.metadata().ok()?.modified().ok()?, entry.path())))
        .collect();
    logs.sort();
    let old = logs.len().saturating_sub(count);
    for (_, log) in &logs[..old] {
        let _ = fs::remove_file(log);
    }
}

/// A new events file of the program's own, if the folder takes one. A run is
/// not refused for want of a log nobody asked for.
fn own_log() -> Option<(PathBuf, fs::File)> {
    let folder = crate::paths::recordings();
    fs::create_dir_all(&folder).ok()?;
    keep_newest(&folder, OWN_LOGS - 1);
    let now = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .ok()?;
    let path = folder.join(format!(
        "run-{}-{}.jsonl",
        std::process::id(),
        now.as_nanos()
    ));
    let file = create(&path).ok()?;
    Some((path, file))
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
    pub started: bool,
    events: Option<fs::File>,
}

impl Drop for Capture {
    fn drop(&mut self) {
        if !self.started {
            let telemetry = (!self.path.as_os_str().is_empty()).then_some(&self.path);
            for file in telemetry.into_iter().chain(&self.log) {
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
        let (mut record, mut events, mut log) = (None, None, None);
        if !path.as_os_str().is_empty() {
            let file = create(&path)?;
            events = Some(create(&events_file(&path)).inspect_err(|_| {
                // Both files or none.
                let _ = fs::remove_file(&path);
            })?);
            log = Some(events_file(&path));
            record = Some(Recording { file, power });
        } else if !config.bench() {
            if let Some((path, file)) = own_log() {
                (log, events) = (Some(path), Some(file));
            }
        }
        Ok((
            Self {
                path,
                log,
                power,
                started: false,
                events,
            },
            record,
        ))
    }

    /// The file of the run's events.
    pub(crate) fn events_path(&self) -> Option<PathBuf> {
        self.log.clone()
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_newest_logs_of_its_own_are_kept() {
        let folder = std::env::temp_dir().join(format!("sweepersim-logs-{}", std::process::id()));
        fs::create_dir_all(&folder).unwrap();
        for (age, name) in ["run-1.jsonl", "run-2.jsonl", "run-3.jsonl", "mine.jsonl"]
            .iter()
            .enumerate()
        {
            let file = fs::File::create(folder.join(name)).unwrap();
            let at = std::time::UNIX_EPOCH + std::time::Duration::from_secs(age as u64);
            file.set_modified(at).unwrap();
        }
        keep_newest(&folder, 1);
        let mut left: Vec<_> = fs::read_dir(&folder)
            .unwrap()
            .map(|entry| entry.unwrap().file_name().into_string().unwrap())
            .collect();
        left.sort();
        assert_eq!(left, ["mine.jsonl", "run-3.jsonl"]);
        fs::remove_dir_all(&folder).unwrap();
    }
}
