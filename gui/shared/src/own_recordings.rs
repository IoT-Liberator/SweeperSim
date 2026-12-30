// SPDX-License-Identifier: Apache-2.0
//! The recordings the app names by itself in its own folder, and which of them
//! go: all but those of the newest ten runs. A file is the app's by the whole
//! form of its name, so one that a person named stays.
use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
    time::SystemTime,
};

/// The runs whose recordings stay; an hour's run fills some 100 MB.
const KEPT: usize = 10;

/// A name for the recording of a run nobody chose one for: `linux-UUID.tlm`,
/// as the macOS app has named them, where it is telemetry, else
/// `run-PROCESS-TIME.jsonl`.
pub(crate) fn new_name(telemetry: bool) -> String {
    if !telemetry {
        let now = SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap_or_default();
        return format!("run-{}-{}.jsonl", std::process::id(), now.as_nanos());
    }
    // Each new state has keys of its own, from the system's random numbers.
    let random = || std::hash::BuildHasher::hash_one(&std::hash::RandomState::new(), 0);
    let (a, b) = (random(), random());
    format!(
        "linux-{:08X}-{:04X}-4{:03X}-{:04X}-{:012X}.tlm",
        a >> 32,
        (a >> 16) & 0xffff,
        a & 0xfff,
        (b >> 48) & 0x3fff | 0x8000,
        b & 0xffff_ffff_ffff
    )
}

/// The recording that `file` is one of, if the app named it.
fn recording_of(file: &str) -> Option<&str> {
    let (name, kind) = file.rsplit_once('.')?;
    let digits = |part: &str| !part.is_empty() && part.bytes().all(|b| b.is_ascii_digit());
    let own = if let Some(uuid) = name.strip_prefix("linux-") {
        let hex = |b: u8| b.is_ascii_digit() || (b'A'..=b'F').contains(&b);
        let groups: Vec<&str> = uuid.split('-').collect();
        matches!(kind, "tlm" | "jsonl")
            && groups.iter().map(|group| group.len()).eq([8, 4, 4, 4, 12])
            && groups.iter().all(|group| group.bytes().all(hex))
    } else {
        let numbers = name.strip_prefix("run-").and_then(|n| n.split_once('-'));
        kind == "jsonl" && numbers.is_some_and(|(process, time)| digits(process) && digits(time))
    };
    own.then_some(name)
}

/// Keep `file` from being removed, by this or another copy of the app, for as
/// long as what this gives is kept. None where another keeps it already.
pub(crate) fn hold(file: &Path) -> Option<fs::File> {
    let mut options = fs::OpenOptions::new();
    options.read(true);
    // Windows removes no file that is open without sharing its removal.
    #[cfg(windows)]
    std::os::windows::fs::OpenOptionsExt::share_mode(&mut options, 1 | 2);
    let held = options.open(file).ok()?;
    #[cfg(unix)]
    held.try_lock().ok()?;
    Some(held)
}

/// Remove the files of one run together, unless a run holds them. What cannot
/// be removed stays.
fn remove(mut files: Vec<PathBuf>) {
    // The events first: where they cannot go, the telemetry stays with them.
    files.sort();
    let held: Option<Vec<_>> = files.iter().map(|file| hold(file)).collect();
    let Some(held) = held else { return };
    #[cfg(windows)]
    drop(held);
    for file in &files {
        if fs::remove_file(file).is_err() {
            break;
        }
    }
    #[cfg(not(windows))]
    drop(held);
}

/// Remove the app's recordings in `folder` but those of the newest runs.
pub(crate) fn prune(folder: &Path) {
    let Ok(entries) = fs::read_dir(folder) else {
        return;
    };
    // Each run's newest change and its files.
    let mut runs: BTreeMap<String, (SystemTime, Vec<PathBuf>)> = BTreeMap::new();
    for entry in entries.flatten() {
        let name = entry.file_name();
        let Some(run) = name.to_str().and_then(recording_of) else {
            continue;
        };
        // Only plain files: the app makes no links.
        let Some(changed) = entry
            .metadata()
            .ok()
            .filter(fs::Metadata::is_file)
            .and_then(|about| about.modified().ok())
        else {
            continue;
        };
        let (newest, files) = runs.entry(run.to_owned()).or_insert((changed, Vec::new()));
        *newest = changed.max(*newest);
        files.push(entry.path());
    }
    let mut runs: Vec<_> = runs.into_values().collect();
    runs.sort_by_key(|run| std::cmp::Reverse(run.0));
    for (_, files) in runs.into_iter().skip(KEPT) {
        remove(files);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_file_is_the_apps_by_the_whole_form_of_its_name() {
        let uuid = "linux-0F8E2A4C-1B2D-4E3F-8A9B-0C1D2E3F4A5B";
        for kind in ["tlm", "jsonl"] {
            assert_eq!(recording_of(&format!("{uuid}.{kind}")), Some(uuid));
        }
        assert_eq!(recording_of("run-12-345.jsonl"), Some("run-12-345"));
        for named in [
            "linux-kitchen.tlm",
            "run-kitchen.jsonl",
            "run-3.jsonl",
            "run-12-345.tlm",
            &format!("{uuid} copy.tlm"),
            &format!("{uuid}-kept.tlm"),
            &format!("{uuid}.tlm.bak"),
            &uuid.to_lowercase(),
        ] {
            assert_eq!(recording_of(named), None, "{named}");
        }
        for telemetry in [true, false] {
            assert!(recording_of(&new_name(telemetry)).is_some());
        }
    }
}
