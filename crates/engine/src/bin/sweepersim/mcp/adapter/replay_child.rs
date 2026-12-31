// SPDX-License-Identifier: Apache-2.0
//! `sweepersim replay` in a child process, with a time limit.

use super::*;

pub(super) fn replay_child(
    mut command: std::process::Command,
    dir: &std::path::Path,
    limit: Duration,
    scrub: &Scrub,
) -> Answer<Value> {
    use std::process::Stdio;
    let failed = || Fail::new("backend_failure", "Cannot run the replay.");
    let (out, err) = (dir.join("replay.out"), dir.join("replay.err"));
    command
        .stdin(Stdio::null())
        .stdout(std::fs::File::create(&out).map_err(|_| failed())?)
        .stderr(std::fs::File::create(&err).map_err(|_| failed())?)
        .current_dir(dir);
    let mut child = command.spawn().map_err(|_| failed())?;
    let began = std::time::Instant::now();
    let status = loop {
        if let Some(status) = child.try_wait().map_err(|_| failed())? {
            break status;
        }
        if began.elapsed() > limit {
            let _ = child.kill();
            let _ = child.wait();
            return Err(Fail::new(
                "firmware_hung",
                "The replay did not finish in time.",
            ));
        }
        std::thread::sleep(Duration::from_millis(10));
    };
    let text = std::fs::read(&out)
        .map(|b| String::from_utf8_lossy(&b).into_owned())
        .unwrap_or_default();
    let report = text
        .lines()
        .rev()
        .find(|l| l.starts_with("{\"replay\""))
        .and_then(|l| serde_json::from_str::<Value>(l).ok());
    if let Some(report) = report {
        return Ok(report);
    }
    let errors = std::fs::read(&err)
        .map(|b| String::from_utf8_lossy(&b).into_owned())
        .unwrap_or_default();
    let tail: Vec<&str> = errors.lines().rev().take(10).collect();
    let tail = tail.into_iter().rev().collect::<Vec<_>>().join("\n");
    let code = if status.code() == Some(3) {
        "firmware_error"
    } else {
        "firmware_crashed"
    };
    Err(Fail::new(code, "The replay could not be carried out.")
        .details(json!({"console":scrub.known(&tail)})))
}
