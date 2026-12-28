// SPDX-License-Identifier: Apache-2.0
//! Which configurations each row runs. A row is the first letter of a name.
use crate::{echo, files::library};
use std::{env::consts::EXE_SUFFIX, fs, io, path::Path};

pub struct Run {
    pub name: String,
    /// A program of the build under test.
    pub program: String,
    /// `{}` stands for this run's file in that build's output directory,
    /// `{build}` for the build.
    pub args: Vec<String>,
    /// The recordings compared, by extension. `out` is stdout, `ev` events
    /// that a program writes to its own file.
    pub files: &'static [&'static str],
    /// What the last line of a whole `out` or `ev` contains.
    pub last: &'static str,
}

fn run(
    name: String,
    program: &str,
    args: &[&str],
    files: &'static [&'static str],
    last: &'static str,
) -> Run {
    let program = format!("{program}{EXE_SUFFIX}");
    Run {
        name,
        program,
        args: args.iter().map(|a| a.to_string()).collect(),
        files,
        last,
    }
}

/// All rows. `out` receives the files the runs need. `{build}` in an argument
/// is the build under test, so that each loads the libraries it built.
pub fn rows(out: &Path, seed: u64) -> io::Result<Vec<Run>> {
    let repo = fs::canonicalize(Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."))?;
    let text = |path: &Path| path.to_string_lossy().into_owned();
    let lib = |name| text(&library(Path::new("{build}"), name));
    let room = text(&repo.join("crates/engine/tests/fixtures/room.json"));
    let echo_bin = text(&out.join("echo.bin"));
    fs::write(&echo_bin, echo::echo())?;
    // A walled 4 x 3 m room with the S50's station, the robot facing it.
    let dock = text(&out.join("dock.json"));
    let wall = "#".repeat(80);
    let grid = wall.clone() + &format!("#{}#", ".".repeat(78)).repeat(58) + &wall;
    let station = text(&repo.join("robots/s50/dock.sdf")).replace('\\', "/");
    fs::write(
        &dock,
        format!(
            r#"{{"width":80,"height":60,"cell":0.05,"grid":"{grid}","dock":[2.0,0.35,1.5708],"dockApproach":[2.0,0.9,-1.5708],"dockFile":"{station}"}}"#
        ),
    )?;

    let mut rows = Vec::new();
    let seed = seed.to_string();
    for (robot, dir) in [
        ("roborock_s50", "s50"),
        ("roborock_s6_pure", "s6-pure"),
        ("xiaomi_mijia_g1_mjstg1", "mjstg1"),
    ] {
        // The shipped models have an ideal IMU; with noise, the seed matters.
        let sdf = fs::read_to_string(repo.join(format!("robots/{dir}/robot.sdf")))?;
        let noisy = sdf.replace("<sim:noise_enabled>false", "<sim:noise_enabled>true");
        if noisy == sdf {
            return Err(io::Error::other(format!(
                "robots/{dir}/robot.sdf: no noise switch to turn on"
            )));
        }
        let model = text(&out.join(format!("noisy-{dir}.sdf")));
        fs::write(&model, noisy)?;
        for (kind, scene, seconds) in [("room", &room, "8"), ("dock", &dock, "12")] {
            let firmware = lib("sweepersim_reference_firmware");
            let time = format!("{seconds}s");
            let whole = format!("all=library:{firmware}");
            rows.push(run(
                format!("L-{robot}-{kind}"),
                "sweepersim",
                &[
                    "run",
                    "--robot",
                    &model,
                    "--scene",
                    scene,
                    "--processor",
                    &whole,
                    "--for",
                    &time,
                    "--pace",
                    "max",
                    "--trace",
                    "--press-start-at",
                    "200ms",
                    "--seed",
                    &seed,
                    "--record-inputs",
                    "{}.rec",
                ],
                &["out", "err", "rec"],
                "\"events_skipped\":0,",
            ));
            let args = [
                "firmware", robot, &firmware, scene, seconds, "{}.ev", "{}.tlm",
            ];
            rows.push(run(
                format!("L-{robot}-{kind}-app"),
                "examples/same-call",
                &args,
                &["ev", "err", "tlm"],
                "\"events_skipped\":0,",
            ));
        }
    }
    let ap = lib("s50_ap_registers");
    let registers = |slot: &str, file: &str| format!("{slot}=registers:{file}");
    for (row, flag, given, mcu) in [
        (
            "N",
            "--processor",
            registers("mcu", &lib("s50_mcu_registers")),
            lib("s50_mcu_registers"),
        ),
        ("M", "--custom-firmware", echo_bin.clone(), echo_bin.clone()),
    ] {
        for sync in ["serial", "parallel"] {
            rows.push(run(
                format!("{row}-{sync}"),
                "sweepersim",
                &[
                    "run",
                    "--scene",
                    &room,
                    "--processor",
                    &registers("ap", &ap),
                    flag,
                    &given,
                    "--sync",
                    sync,
                    "--for",
                    "2s",
                    "--pace",
                    "max",
                    "--trace",
                ],
                &["out"],
                "\"events_skipped\":0,",
            ));
        }
        let args = ["board", &ap, &mcu, &room, "2", "{}.ev", "{}.tlm"];
        rows.push(run(
            format!("{row}-app"),
            "examples/same-call",
            &args,
            &["ev", "tlm"],
            "\"events_skipped\":0,",
        ));
    }
    let args = ["bench", &echo_bin, &room, "{}.ev"];
    rows.push(run(
        "B-mcu-alone".into(),
        "examples/same-call",
        &args,
        &["ev", "out"],
        "\"events_skipped\":0,",
    ));
    let trace = text(&repo.join("crates/engine/testdata/duty-trace-bench.txt"));
    let args = [trace.as_str()];
    rows.push(run(
        "D-duty".into(),
        "examples/duty-replay",
        &args,
        &["out"],
        "REPLAY ",
    ));
    Ok(rows)
}
