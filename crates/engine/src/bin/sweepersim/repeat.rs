// SPDX-License-Identifier: Apache-2.0
//! `sweepersim repeat`: one cleaning under several noise seeds, so that runs
//! are compared by their spread. Every figure comes from a run's recording,
//! so a recording from elsewhere in the same format stands beside them.

use super::run_evaluation::Record;
use super::scene::Scene;
use super::{exit, options::RunSpec, Exit};
use serde_json::Value;
use std::{
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::{
        atomic::{AtomicBool, AtomicUsize, Ordering},
        Arc, Mutex,
    },
};
use sweepersim_engine::host::{robot_facts, robot_model, scene_station, RobotFacts};
use sweepersim_error::{Context, Error};

/// What is compared of one run.
#[derive(Clone, Debug, PartialEq)]
struct Figures {
    /// Virtual length of the recording.
    length_s: f64,
    /// When the last phase began: the run's length is the `--for` given, so
    /// this says how long the robot took.
    end_at_s: Option<f64>,
    end: String,
    distance_m: f64,
    covered_m2: f64,
    pose_error_m: Option<f64>,
    bumps: f64,
}

fn figures(
    recording: &str,
    scene: Arc<Scene>,
    robot: &RobotFacts,
    start: [f64; 3],
) -> Result<Figures, Error> {
    let mut record = Record::new(scene, robot, start, Value::Null);
    let (mut last_ns, mut length_s) = (0, None);
    for line in recording.lines() {
        // A recording that was cut off is good up to there.
        let Ok(entry) = serde_json::from_str::<Value>(line) else {
            continue;
        };
        if entry["record"] == "summary" {
            length_s = entry["virtual_s"].as_f64();
        }
        let Some(t) = entry["t_ns"].as_u64() else {
            continue;
        };
        last_ns = last_ns.max(t);
        match entry["type"].as_str() {
            Some("truth") => {
                let pose = &entry["truth"]["pose"];
                if let (Some(x), Some(y), Some(yaw)) =
                    (pose["x"].as_f64(), pose["y"].as_f64(), pose["yaw"].as_f64())
                {
                    record.pose(t as f64 / 1e6, [x, y, yaw]);
                }
            }
            Some("console") => record.console_line(t, entry["text"].as_str().unwrap_or("")),
            Some("sensor") if entry["sensor"]["value"]["kind"] == "bumper" => {
                record.bumper(t, entry["sensor"]["value"]["active"] == true)
            }
            _ => {}
        }
    }
    if record.samples.is_empty() {
        return Err(Error::refused(
            "no true poses: not a recording of `sweepersim run`",
        ));
    }
    let length_s = length_s.unwrap_or(last_ns as f64 / 1e9);
    record.t_ns = (length_s * 1e9) as u64;
    let metrics = record.evaluate(record.radius);
    let number = |v: &Value| v.as_f64().unwrap_or(0.0);
    let last = record.phases.last();
    Ok(Figures {
        length_s,
        end_at_s: last.map(|(ms, _)| ms / 1e3),
        end: last.map_or_else(|| "-".into(), |(_, name)| name.clone()),
        distance_m: number(&metrics["distance_m"]),
        covered_m2: number(&metrics["coverage"]["covered_m2"]),
        pose_error_m: metrics["odometry"]["rms_m"].as_f64(),
        bumps: number(&metrics["collisions"]["count"]),
    })
}

/// Name, decimals and value of each numeric column.
type Column = (&'static str, usize, fn(&Figures) -> Option<f64>);
const COLUMNS: [Column; 6] = [
    ("length s", 0, |f| Some(f.length_s)),
    ("end at s", 0, |f| f.end_at_s),
    ("driven m", 2, |f| Some(f.distance_m)),
    ("covered m2", 2, |f| Some(f.covered_m2)),
    ("pose err m", 3, |f| f.pose_error_m),
    ("bumps", 0, |f| Some(f.bumps)),
];

fn row(name: &str, values: [Option<f64>; 6], end: &str) -> String {
    let mut line = format!("{name:<12}");
    for ((head, decimals, _), value) in COLUMNS.iter().zip(values) {
        // A median of two counts may fall between them.
        let decimals = if *decimals == 0 && value.is_some_and(|v| v.fract() != 0.0) {
            1
        } else {
            *decimals
        };
        let text = value.map_or_else(|| "-".into(), |v| format!("{v:.decimals$}"));
        line += &format!(" {text:>width$}", width = head.len().max(8));
    }
    format!("{line}  {end}\n")
}

/// `of` of the values that the runs have; None where none has one.
fn over(runs: &[(String, Figures)], of: fn(&[f64]) -> f64) -> [Option<f64>; 6] {
    COLUMNS.map(|(_, _, value)| {
        let mut values: Vec<f64> = runs.iter().filter_map(|(_, f)| value(f)).collect();
        values.sort_by(f64::total_cmp);
        (!values.is_empty()).then(|| of(&values))
    })
}

fn table(runs: &[(String, Figures)], beside: &[(String, Figures)]) -> String {
    let mut text = format!("{:<12}", "run");
    for (head, _, _) in COLUMNS {
        text += &format!(" {head:>width$}", width = head.len().max(8));
    }
    text += "  end\n";
    let one =
        |(name, f): &(String, Figures)| row(name, COLUMNS.map(|(_, _, value)| value(f)), &f.end);
    text.extend(runs.iter().map(one));
    let mut ends = std::collections::BTreeMap::new();
    for (_, f) in runs {
        *ends.entry(f.end.as_str()).or_insert(0) += 1;
    }
    let ends: Vec<_> = ends
        .iter()
        .map(|(end, n)| format!("{end} {n}/{}", runs.len()))
        .collect();
    let median = |v: &[f64]| (v[(v.len() - 1) / 2] + v[v.len() / 2]) / 2.0;
    text += &row("median", over(runs, median), &ends.join(", "));
    text += &row("smallest", over(runs, |v| v[0]), "");
    text += &row("largest", over(runs, |v| v[v.len() - 1]), "");
    if !beside.is_empty() {
        text += "beside:\n";
        text.extend(beside.iter().map(one));
    }
    text
}

struct Options {
    runs: u64,
    jobs: u64,
    keep: Option<PathBuf>,
    beside: Vec<PathBuf>,
    /// The options of every run.
    run: Vec<String>,
}

fn options(args: &[String]) -> Result<Options, Error> {
    let mut o = Options {
        runs: 0,
        jobs: 1,
        keep: None,
        beside: Vec::new(),
        run: Vec::new(),
    };
    let mut args = args.iter();
    while let Some(arg) = args.next() {
        let mut value = || {
            args.next()
                .ok_or_else(|| Error::refused(format!("{arg} needs a value")))
        };
        let count = |text: &String| {
            text.parse()
                .ok()
                .filter(|n| *n > 0)
                .ok_or_else(|| Error::refused(format!("{arg}: expected a count")))
        };
        match arg.as_str() {
            "--runs" => o.runs = count(value()?)?,
            "--jobs" => o.jobs = count(value()?)?,
            "--keep" => o.keep = Some(value()?.into()),
            "--beside" => o.beside.push(value()?.into()),
            // Each run has its own seed and recording, and none may hand
            // anything on to the next.
            "--seed" | "--output" | "--storage" | "--record-inputs" | "--record-slam" => {
                return Err(not_repeated(arg))
            }
            _ if arg.starts_with("--seed=") || arg.starts_with("--output=") => {
                return Err(not_repeated(arg))
            }
            _ => o.run.push(arg.clone()),
        }
    }
    if o.runs == 0 {
        return Err(Error::refused("--runs N is required"));
    }
    Ok(o)
}

fn not_repeated(option: &str) -> Error {
    Error::refused(format!("{option} is not for repeated runs"))
}

/// Where the runs share a file or a directory, however it was named: as a flag
/// of either spelling, or in the run file.
fn shared(spec: &RunSpec) -> Result<(), Error> {
    let written = [
        ("--storage", &spec.storage),
        ("--record-inputs", &spec.record_inputs),
        ("--record-slam", &spec.record_slam),
    ];
    written
        .iter()
        .find(|(_, path)| path.is_some())
        .map_or(Ok(()), |(option, _)| Err(not_repeated(option)))
}

/// Where the runs start: a robot that begins on its station is seated there.
fn start_of(
    spec: &RunSpec,
    file: &Path,
    scene: &Scene,
    robot: &RobotFacts,
) -> Result<[f64; 3], Error> {
    let station = scene_station(file).map_err(|e| Error::refused(e.to_string()).caused_by(e))?;
    Ok(spec
        .start
        .or(robot.seated_start(station.map(|(_, at)| at))?)
        .unwrap_or(scene.start))
}

/// One run in a process of its own, as `sweepersim run` does it.
fn child(run: &[String], seed: u64, output: &Path) -> Result<(i32, String), Error> {
    let program =
        std::env::current_exe().map_err(|e| Error::refused(e.to_string()).caused_by(e))?;
    let done = Command::new(program)
        .arg("run")
        .args(run)
        .args(["--seed", &seed.to_string(), "--output"])
        .arg(output)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .output()
        .context("starting a run")?;
    // A run ended by a signal has no code: a failed run.
    Ok((
        done.status.code().unwrap_or(3),
        String::from_utf8_lossy(&done.stderr).into_owned(),
    ))
}

pub fn run(args: &[String]) -> Exit {
    match repeat(args) {
        Ok(exit) => exit,
        Err(message) => exit(2, format!("configuration error: {message}")),
    }
}

fn repeat(args: &[String]) -> Result<Exit, Error> {
    let o = options(args)?;
    let spec = super::options::parse(&o.run)?;
    shared(&spec)?;
    if spec.duration.is_none() {
        return Err(Error::refused(
            "--for is required: the runs are compared over the same time",
        ));
    }
    let path = spec
        .scene
        .clone()
        .ok_or_else(|| Error::refused("--scene FILE is required"))?;
    let scene = Arc::new(Scene::from_file(&path).context(path.display())?);
    let value = match spec.robot.clone().or_else(super::environment_robot) {
        Some(value) => value,
        None => robot_model(None)?.id,
    };
    let robot = robot_facts(&value)?;
    let start = start_of(&spec, &path, &scene, &robot)?;
    let read = |name: String, file: &Path| -> Result<(String, Figures), Error> {
        let text = std::fs::read_to_string(file).context(file.display())?;
        let figures = figures(&text, scene.clone(), &robot, start).context(file.display())?;
        Ok((name, figures))
    };
    // Before the runs: a wrong file should not cost them.
    let beside = o
        .beside
        .iter()
        .map(|file| {
            read(
                file.file_stem()
                    .unwrap_or_default()
                    .to_string_lossy()
                    .into(),
                file,
            )
        })
        .collect::<Result<Vec<_>, _>>()?;

    let dir = o.keep.clone().unwrap_or_else(|| {
        std::env::temp_dir().join(format!("sweepersim-repeat-{}", std::process::id()))
    });
    std::fs::create_dir_all(&dir).context(dir.display())?;
    let outputs: Vec<PathBuf> = (1..=o.runs)
        .map(|seed| dir.join(format!("seed-{seed}.ndjson")))
        .collect();
    if let Some(taken) = outputs.iter().find(|file| file.exists()) {
        return Err(Error::refused(format!(
            "{} exists already",
            taken.display()
        )));
    }
    let (next, refused) = (AtomicUsize::new(0), AtomicBool::new(false));
    let done = Mutex::new(outputs.iter().map(|_| None).collect::<Vec<_>>());
    std::thread::scope(|scope| {
        for _ in 0..o.jobs.min(o.runs) {
            scope.spawn(|| {
                while !refused.load(Ordering::Relaxed) {
                    let index = next.fetch_add(1, Ordering::Relaxed);
                    let Some(output) = outputs.get(index) else {
                        break;
                    };
                    let result = child(&o.run, index as u64 + 1, output);
                    refused.fetch_or(!matches!(result, Ok((0 | 1 | 3, _))), Ordering::Relaxed);
                    eprintln!("sweepersim: seed {} of {} done", index + 1, o.runs);
                    done.lock().expect("not poisoned")[index] = Some(result);
                }
            });
        }
    });

    let finish = || -> Result<Exit, Error> {
        let (mut runs, mut worst) = (Vec::new(), 0);
        for (index, result) in done
            .into_inner()
            .expect("not poisoned")
            .into_iter()
            .enumerate()
        {
            let Some(result) = result else { continue };
            let (code, said) = result?;
            if code != 0 {
                eprint!("{said}");
            }
            // What one seed is refused, all are.
            if !matches!(code, 0 | 1 | 3) {
                return Err(Error::refused("a run was refused"));
            }
            worst = worst.max(code);
            let (name, mut figures) = match read(format!("seed {}", index + 1), &outputs[index]) {
                Ok(run) => run,
                // A failed run may have left nothing to read; the others count.
                Err(why) if code != 0 => {
                    eprintln!("sweepersim: seed {} is left out: {why}", index + 1);
                    continue;
                }
                Err(why) => return Err(why),
            };
            if code != 0 {
                figures.end = format!("{} (exit {code})", figures.end);
            }
            runs.push((name, figures));
        }
        print!("{}", table(&runs, &beside));
        Ok(exit(worst, "not every run succeeded"))
    };
    let result = finish();
    if o.keep.is_none() {
        let _ = std::fs::remove_dir_all(&dir);
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    fn measured(distance_m: f64, end: &str) -> Figures {
        Figures {
            length_s: 600.0,
            end_at_s: Some(distance_m * 10.0),
            end: end.into(),
            distance_m,
            covered_m2: 3.0,
            pose_error_m: None,
            bumps: 2.0,
        }
    }

    #[test]
    fn the_figures_are_those_the_recording_holds() {
        let truth = |ms: u64, x: f64| {
            format!(
                r#"{{"record":"event","type":"truth","t_ns":{ms}000000,"truth":{{"at_ns":{ms}000000,"pose":{{"x":{x},"y":1.0,"yaw":0.0}}}}}}"#
            )
        };
        let console = |ms: u64, text: &str| {
            format!(r#"{{"record":"event","type":"console","t_ns":{ms}000000,"text":"{text}"}}"#)
        };
        let bumper = r#"{"record":"event","type":"sensor","t_ns":1500000000,"sensor":{"sensor":"bumper.left","value":{"kind":"bumper","active":true}}}"#;
        let recording = [
            r#"{"record":"session","seed":1}"#.to_string(),
            truth(1000, 1.0),
            console(1000, "@phase clean"),
            bumper.into(),
            truth(2000, 1.5),
            console(2000, "@pose 0.8 0.0 0.0"),
            console(2500, "@phase docked"),
            r#"{"record":"summary","virtual_s":3.0}"#.into(),
        ]
        .join("\n");
        let scene = Scene::from_file(std::path::Path::new(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../scenes/bathroom/bathroom.json"
        )))
        .unwrap();
        let robot = robot_facts("switchbot_k10_plus").unwrap();
        let got = figures(&recording, Arc::new(scene), &robot, [1.0, 1.0, 0.0]).unwrap();
        assert_eq!(
            (got.length_s, got.end_at_s, got.end.as_str(), got.bumps),
            (3.0, Some(2.5), "docked", 1.0)
        );
        assert!((got.distance_m - 0.5).abs() < 1e-9 && got.covered_m2 > 0.0);
        // Believed 0.8 m ahead of the start, truly 0.5 m.
        assert!((got.pose_error_m.unwrap() - 0.3).abs() < 1e-3);
    }

    #[test]
    fn what_the_runs_would_share_is_refused_in_every_spelling() {
        let spec = |text: &str| {
            super::super::options::parse(&text.split(' ').map(String::from).collect::<Vec<_>>())
                .unwrap()
        };
        for given in ["--storage=d", "--record-inputs=f", "--record-slam f"] {
            assert!(shared(&spec(given)).is_err(), "{given}");
        }
        assert!(shared(&spec("--for 9s")).is_ok());
        assert!(options(&["--runs".into(), "2".into(), "--seed=1".into()]).is_err());
    }

    #[test]
    fn runs_of_a_robot_that_starts_docked_are_measured_from_its_seat() {
        let file = Path::new(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../scenes/default/house.json"
        ));
        let scene = Scene::from_file(file).unwrap();
        let robot = robot_facts("switchbot_k10_plus").unwrap();
        let start = start_of(&RunSpec::default(), file, &scene, &robot).unwrap();
        // Backed onto the house's station, not where a robot without one waits.
        assert_eq!(Some(start), robot.seated_start(scene.dock).unwrap());
        assert_ne!(start, scene.start);
    }

    #[test]
    fn every_run_gets_its_seed_and_recording_from_repeat() {
        let args = |text: &str| text.split(' ').map(String::from).collect::<Vec<_>>();
        let o = options(&args("--runs 3 --for 9s --beside a.ndjson --trace")).unwrap();
        assert_eq!((o.runs, o.jobs, o.run), (3, 1, args("--for 9s --trace")));
        for bad in [
            "--for 9s",
            "--runs 0",
            "--runs 2 --seed 4",
            "--runs 2 --output x",
        ] {
            assert!(options(&args(bad)).is_err(), "{bad}");
        }
    }

    #[test]
    fn the_table_gives_median_and_range_and_keeps_recordings_apart() {
        let runs = [3.0, 1.0, 5.0, 2.0].map(|d| (format!("seed {d}"), measured(d, "docked")));
        let text = table(&runs, &[("real".into(), measured(9.0, "stuck"))]);
        let row = |name: &str| {
            let line = text
                .lines()
                .find(|l| l.starts_with(name))
                .unwrap_or_else(|| panic!("no {name}:\n{text}"));
            line.split_whitespace()
                .map(String::from)
                .collect::<Vec<_>>()
        };
        assert_eq!(
            row("median")[1..],
            ["600", "25", "2.50", "3.00", "-", "2", "docked", "4/4"]
        );
        assert_eq!(row("smallest")[1..5], ["600", "10", "1.00", "3.00"]);
        assert_eq!(row("largest")[1..4], ["600", "50", "5.00"]);
        // Each figure ends where its column's heading does.
        let head = text.lines().next().unwrap();
        let first = text.lines().nth(1).unwrap();
        assert_eq!(head.find("  end"), first.find("  docked"), "{text}");
        // The recording is not one of the runs.
        assert_eq!(row("real")[1..4], ["600", "90", "9.00"]);
    }
}
