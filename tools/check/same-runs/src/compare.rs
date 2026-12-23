// SPDX-License-Identifier: Apache-2.0
//! Whether two recordings are whole, and where they first differ.
use crate::rows::Run;
use std::{fs, path::Path};

/// The status lines that carry host times beside what must be the same.
const STATUS: [&str; 3] = ["CPU ", "IPC ", "SYNC "];
/// With the event counts, which the race below changes by one.
const HOST: [&str; 9] = [
    "wall",
    "host",
    "worker",
    "per_quantum",
    "waited",
    "pace_wait",
    "real_time_ratio",
    "_busy",
    "\"events",
];

fn whole(run: &Run, ext: &str, bytes: &[u8]) -> bool {
    match ext {
        // Silence is a fair thing for firmware to say.
        "err" => true,
        "tlm" => bytes.starts_with(b"RSimTLM") && bytes.ends_with(b"RSimIDX1"),
        "out" => bytes.strip_suffix(b"\n").is_some_and(|text| {
            let last = text.rsplit(|&b| b == b'\n').next().unwrap_or(text);
            String::from_utf8_lossy(last).contains(run.last)
        }),
        _ => !bytes.is_empty(),
    }
}

/// The line without what depends on the host, or `None` to leave it out.
fn kept(ext: &str, line: &[u8]) -> Option<Vec<u8>> {
    let starts = |head: &str| line.starts_with(head.as_bytes());
    let has = |part: &str| line.windows(part.len()).any(|w| w == part.as_bytes());
    if ext == "err" {
        return (!starts("sweepersim:")).then(|| line.to_vec());
    }
    // Board text prints the first two by wall clock. Whether the last state
    // event reaches `sweepersim run` before it ends is a race in the engine.
    if starts("CORE ") || starts("CLOCK ") || has(r#""type":"state","state":"stopped""#) {
        return None;
    }
    let mut line = line.to_vec();
    let mut separator = b' ';
    if starts("{\"record\":\"summary\"") {
        // The last interval is a span of wall time.
        let at = |key: &[u8]| line.windows(key.len()).position(|w| w == key);
        if let (Some(from), Some(to)) = (at(b"\"last_interval\""), at(b"\"events_written\"")) {
            line.drain(from..to);
        }
        separator = b',';
    } else if !STATUS
        .iter()
        .any(|head| starts(head) || has(&format!("\"text\":\"{head}")))
    {
        return Some(line);
    }
    let steady = |field: &&[u8]| {
        !HOST
            .iter()
            .any(|h| field.windows(h.len()).any(|w| w == h.as_bytes()))
    };
    Some(
        line.split(|&b| b == separator)
            .filter(steady)
            .collect::<Vec<_>>()
            .join(&separator),
    )
}

fn lines(ext: &str, bytes: &[u8]) -> Vec<(usize, Vec<u8>)> {
    let lines = bytes.split(|&b| b == b'\n').enumerate();
    lines
        .filter_map(|(n, line)| Some((n + 1, kept(ext, line)?)))
        .collect()
}

fn difference(ext: &str, before: &[u8], after: &[u8]) -> Option<String> {
    let same_until = |a: &[u8], b: &[u8]| a.iter().zip(b).take_while(|(x, y)| x == y).count();
    if ext == "tlm" || ext == "tape" {
        let at = same_until(before, after);
        return (before != after)
            .then(|| format!("at byte {at} ({} and {} bytes)", before.len(), after.len()));
    }
    let (old, new) = (lines(ext, before), lines(ext, after));
    let at = (0..old.len().max(new.len()))
        .find(|&i| old.get(i).map(|l| &l.1) != new.get(i).map(|l| &l.1))?;
    let number = old.get(at).or(new.get(at)).map_or(0, |l| l.0);
    let (a, b) = (
        old.get(at).map_or(&[][..], |l| &l.1),
        new.get(at).map_or(&[][..], |l| &l.1),
    );
    let from = same_until(a, b).saturating_sub(60);
    let show = |line: &[u8]| {
        String::from_utf8_lossy(&line[from.min(line.len())..])
            .chars()
            .take(160)
            .collect::<String>()
    };
    Some(format!(
        "at line {number}\n    before: {}\n    after:  {}",
        show(a),
        show(b)
    ))
}

/// `Ok(None)` when the run recorded the same, `Ok(Some)` with the first
/// difference, `Err` when a side has no whole recording.
pub fn compare(run: &Run, before: &Path, after: &Path) -> Result<Option<String>, String> {
    let mut first = None;
    for ext in run.files {
        let file = format!("{}.{ext}", run.name);
        let read = |side: &str, dir: &Path| {
            let bytes =
                fs::read(dir.join(&file)).map_err(|_| format!("{side}: {file} is missing"))?;
            whole(run, ext, &bytes)
                .then_some(bytes)
                .ok_or_else(|| format!("{side}: {file} is empty or cut short"))
        };
        let (old, new) = (read("before", before)?, read("after", after)?);
        first =
            first.or_else(|| difference(ext, &old, &new).map(|place| format!("{file} {place}")));
    }
    Ok(first)
}
