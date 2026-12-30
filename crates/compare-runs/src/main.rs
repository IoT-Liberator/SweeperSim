// SPDX-License-Identifier: Apache-2.0
//! `sweepersim-compare-runs BEFORE AFTER [TRAILERS]`: record the reference runs
//! with two release builds and show where they differ (CONTRIBUTING.md).
//! `TRAILERS` holds the change's `Recordings-change:` trailers, which declare
//! the runs that may differ. Exit 0: no run differs, but for declared ones; 1:
//! one differs; 2: one did not run or recorded only part.

mod compare;
#[path = "../../engine/tests/common/echo.rs"]
mod echo;
#[path = "../../engine/tests/common/files.rs"]
#[allow(dead_code)] // the scratch directory is for the tests
mod files;
mod rows;

use rows::{rows, Run};
use std::{
    collections::BTreeSet, env, fs, path::Path, path::PathBuf, process::Command, process::ExitCode,
    time::Instant,
};

/// Run `run` with the programs of `build`, leaving its files in `dir`.
fn record(run: &Run, build: &Path, dir: &Path) -> Result<f64, String> {
    let file = dir.join(&run.name).to_string_lossy().into_owned();
    for ext in run.files {
        // An earlier call's recording must not stand in for this one.
        let _ = fs::remove_file(format!("{file}.{ext}"));
    }
    let create = |ext: &str| {
        fs::File::create(format!("{file}.{ext}")).map_err(|e| format!("{file}.{ext}: {e}"))
    };
    let mut command = Command::new(build.join(&run.program));
    let libraries = build.to_string_lossy();
    command.args(
        run.args
            .iter()
            .map(|a| a.replace("{}", &file).replace("{build}", &libraries)),
    );
    command.stdout(create("out")?).stderr(create("err")?);
    // Both builds must see the same settings: none from this shell.
    for (name, _) in env::vars_os() {
        if name.to_string_lossy().starts_with("SWEEPERSIM_") {
            command.env_remove(name);
        }
    }
    let began = Instant::now();
    let status = command
        .status()
        .map_err(|e| format!("did not start: {e}"))?;
    // A duty replay that differs from its trace exits 1 after all of it.
    if status.success() || (run.name.starts_with('D') && status.code() == Some(1)) {
        return Ok(began.elapsed().as_secs_f64());
    }
    let said = fs::read_to_string(format!("{file}.err")).unwrap_or_default();
    let why = said
        .lines()
        .rev()
        .find(|l| !l.is_empty() && !l.starts_with("note:"))
        .unwrap_or("");
    Err(format!("ended with {status}: {why}"))
}

/// The rows a change says it alters: the letters each `Recordings-change`
/// trailer names before its reason.
fn declared(trailers: &str) -> BTreeSet<char> {
    trailers
        .lines()
        .flat_map(|line| line.split('(').next().unwrap_or("").split_whitespace())
        .filter_map(|word| word.parse().ok())
        .filter(char::is_ascii_uppercase)
        .collect()
}

/// Whether a difference of `run` was declared.
fn accepted(run: &str, declared: &BTreeSet<char>) -> bool {
    run.chars()
        .next()
        .is_some_and(|row| declared.contains(&row))
}

fn compare_builds(
    before: &Path,
    after: &Path,
    declared: &BTreeSet<char>,
) -> Result<ExitCode, String> {
    let absolute =
        |dir: &Path| fs::canonicalize(dir).map_err(|e| format!("{}: {e}", dir.display()));
    let (before, after) = (absolute(before)?, absolute(after)?);
    let out = after.join("recordings"); // beside the tool, not on top of it
    let sides = [
        ("before", &before, out.join("before")),
        ("after", &after, out.join("after")),
    ];
    for (_, _, dir) in &sides {
        fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    let engine =
        |build: &Path| fs::read(build.join(format!("sweepersim{}", env::consts::EXE_SUFFIX))).ok();
    let itself = if engine(&before) == engine(&after) {
        " (one build against itself)"
    } else {
        ""
    };
    let (mut same, mut differ, mut failed, mut expected) = (0, 0, 0, 0);
    for run in rows(&out, 0).map_err(|e| e.to_string())? {
        let mut seconds = Vec::new();
        let verdict = sides.iter().try_for_each(|(side, build, dir)| {
            let took = record(&run, build, dir).map_err(|why| format!("{side}: {why}"))?;
            seconds.push(format!("{side} {took:.1} s"));
            Ok(())
        });
        match verdict.and_then(|()| compare::compare(&run, &sides[0].2, &sides[1].2)) {
            Ok(None) => {
                same += 1;
                println!("same    {}  ({})", run.name, seconds.join(", "));
            }
            Ok(Some(place)) if accepted(&run.name, declared) => {
                expected += 1;
                println!("CHANGED {}  {place}", run.name);
            }
            Ok(Some(place)) => {
                differ += 1;
                println!("DIFFERS {}  {place}", run.name);
            }
            Err(why) => {
                failed += 1;
                println!("FAILED  {}  {why}", run.name);
            }
        }
    }
    println!("recordings in {}", out.display());
    let total = same + differ + failed + expected;
    if differ + failed + expected > 0 && differ + failed == 0 {
        println!("AS DECLARED{itself}: {same} runs the same, {expected} changed");
        return Ok(ExitCode::SUCCESS);
    }
    if differ + failed == 0 {
        println!("SAME{itself}: {same} runs of L N M B D");
        return Ok(ExitCode::SUCCESS);
    }
    println!("NOT SAME{itself}: of {total} runs {differ} differ, {failed} failed");
    Ok(ExitCode::from(if failed == 0 { 1 } else { 2 }))
}

fn main() -> ExitCode {
    let args: Vec<PathBuf> = env::args_os().skip(1).map(PathBuf::from).collect();
    let result = match &args[..] {
        [before, after] => compare_builds(before, after, &BTreeSet::new()),
        [before, after, trailers] => compare_builds(before, after, &declared(&trailers.to_string_lossy())),
        _ => Err("usage: sweepersim-compare-runs BEFORE AFTER [TRAILERS] (two release build directories and \
             the Recordings-change trailers of the change, see CONTRIBUTING.md)"
            .into()),
    };
    result.unwrap_or_else(|error| {
        eprintln!("sweepersim-compare-runs: {error}");
        ExitCode::from(2)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{compare::compare, files::Scratch};

    /// Records the headless S50 room scenario with a native firmware library.
    fn record_s50_library_run(shared: &Scratch, seed: u64) -> (Run, Scratch) {
        let build = crate::files::build_dir();
        let run = rows(&shared.0, seed)
            .unwrap()
            .into_iter()
            .find(|run| run.name == "L-roborock_s50-room")
            .expect("the reference matrix includes a headless S50 library run in the room");
        let dir = Scratch::new();
        record(&run, &build, &dir.0).unwrap();
        (run, dir)
    }

    #[test]
    #[ignore = "needs a release build of the programs and example libraries"]
    fn a_changed_seed_is_reported() {
        let shared = Scratch::new();
        let ((mut run, a), (_, b), (_, c)) = (
            record_s50_library_run(&shared, 1),
            record_s50_library_run(&shared, 1),
            record_s50_library_run(&shared, 2),
        );
        // The event stream states the seed in its first line; the input recording shows
        // that the noise reached the run.
        run.files = &["rec"];
        assert_eq!(compare(&run, &a.0, &b.0), Ok(None));
        assert!(compare(&run, &a.0, &c.0).unwrap().is_some());
        let recording = |dir: &Scratch| fs::read(dir.0.join(format!("{}.rec", run.name))).unwrap();
        let (one, two) = (recording(&a), recording(&c));
        assert_ne!(one[one.len() / 2..], two[two.len() / 2..]);
    }

    #[test]
    #[ignore = "needs a release build of the programs and example libraries"]
    fn a_changed_missing_or_truncated_recording_is_never_the_same() {
        let shared = Scratch::new();
        let ((run, a), (_, b)) = (
            record_s50_library_run(&shared, 0),
            record_s50_library_run(&shared, 0),
        );
        let file = |dir: &Scratch| dir.0.join(format!("{}.out", run.name));
        let good = fs::read_to_string(file(&b)).unwrap();
        assert_eq!(compare(&run, &a.0, &b.0), Ok(None));
        // One event, far from the start.
        let at = good.lines().count() - 3;
        let line = good.lines().nth(at).unwrap();
        fs::write(
            file(&b),
            good.replacen(line, &line.replacen("\"t_ns\":", "\"t_ns\":1", 1), 1),
        )
        .unwrap();
        let place = compare(&run, &a.0, &b.0).unwrap().unwrap();
        assert!(place.contains(&format!("line {}", at + 1)), "{place}");
        // Cut short alike on both sides, and empty: never the same.
        for part in [&good[..good.len() / 2], ""] {
            fs::write(file(&a), part).unwrap();
            fs::write(file(&b), part).unwrap();
            assert!(compare(&run, &a.0, &b.0).is_err());
        }
        fs::write(file(&a), &good).unwrap();
        fs::remove_file(file(&b)).unwrap();
        assert!(compare(&run, &a.0, &b.0).unwrap_err().starts_with("after:"));
        // A build without the program did not run.
        assert!(record(&run, &shared.0, &b.0)
            .unwrap_err()
            .starts_with("did not start"));
    }
}

#[cfg(test)]
mod declarations {
    use super::*;

    /// One commit's declaration does not cover another row's change.
    #[test]
    fn a_trailer_accepts_only_the_rows_it_names() {
        let rows = declared("L (the S50 description's hash)\n\nN M (exact event times, A to Z)\n");
        assert_eq!(rows.iter().collect::<String>(), "LMN");
        assert!(accepted("N-serial", &rows));
        assert!(!accepted("B-mcu-alone", &rows));
        assert!(!accepted("N-app", &declared("L (the hash)")));
    }
}
