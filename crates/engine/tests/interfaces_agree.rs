// SPDX-License-Identifier: Apache-2.0
//! One controller, built against the software-in-the-loop interface and against
//! the firmware interface, gives the same run: the same values in every step and
//! the same motion. Goes with the former.
#![cfg(any(target_os = "macos", target_os = "linux"))]

use std::{path::Path, path::PathBuf, process::Command};

fn build(directory: &Path, name: &str, include: &str, firmware: bool) -> PathBuf {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let out = directory.join(format!("{name}{}", std::env::consts::DLL_SUFFIX));
    let mut compiler = Command::new("cc");
    compiler.args(["-shared", "-fPIC", "-O1", "-include", "stdint.h", "-I"]).arg(root.join(include));
    if firmware {
        compiler.arg("-DFIRMWARE");
    }
    compiler.arg("-o").arg(&out).arg(root.join("tests/firmware/same_core.c"));
    assert!(compiler.status().unwrap().success());
    out
}

/// The hashes each processor printed, and the robot's path.
fn run(robot: &str, scene: &Path, directory: &Path, libraries: &[String]) -> Vec<String> {
    let text = directory.join("run.txt");
    let mut command = Command::new(env!("CARGO_BIN_EXE_sweepersim"));
    command.args(["run", "--robot", robot, "--for", "8s", "--pace", "max", "--press-start-at", "200ms"]);
    command.arg("--scene").arg(scene).args(libraries).arg("--legacy-text").arg(&text);
    if robot != "roborock_s50" {
        command.env("SAME_CORE_NO_CODES", "1");
    }
    let result = command.output().unwrap();
    let said = String::from_utf8_lossy(&result.stderr);
    assert!(result.status.success(), "{robot}: {said}");
    let mut lines: Vec<String> = said.lines().filter(|l| l.starts_with("hash ")).map(String::from).collect();
    lines.sort();
    let path = std::fs::read_to_string(text).unwrap();
    lines.extend(path.lines().filter(|l| l.starts_with("POSE ")).map(String::from));
    lines
}

#[test]
fn both_interfaces_give_the_same_run() {
    let directory = Path::new(env!("CARGO_TARGET_TMPDIR")).join("interfaces_agree");
    std::fs::create_dir_all(&directory).unwrap();
    let old = build(&directory, "old", "../sweepersim-sil/include", false);
    let new = build(&directory, "new", "../firmware/include", true);
    // A walled 4 x 3 m room with the S50's station, the robot facing it.
    let repo = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").canonicalize().unwrap();
    let wall = "#".repeat(80);
    let grid = wall.clone() + &format!("#{}#", ".".repeat(78)).repeat(58) + &wall;
    let scene = directory.join("dock.json");
    let station = repo.join("robots/s50/dock.sdf");
    std::fs::write(
        &scene,
        format!(
            r#"{{"width":80,"height":60,"cell":0.05,"grid":"{grid}","dock":[2.0,0.35,1.5708],"dockApproach":[2.0,0.9,-1.5708],"dockFile":"{}"}}"#,
            station.display()
        ),
    )
    .unwrap();
    for (robot, slots) in
        [("roborock_s50", &["ap", "mcu"]), ("roborock_s6_pure", &["ap", "mcu"]), ("xiaomi_mijia_g1_mjstg1", &["ap", "mcu"])]
    {
        let (mut before, mut after) = (Vec::new(), Vec::new());
        for slot in slots {
            let flag = if *slot == "mcu" { "--mcu-library" } else { "--navigation-library" };
            before.extend([flag.to_string(), old.display().to_string()]);
            after.extend(["--processor".into(), format!("{slot}=library:{}", new.display())]);
        }
        if slots.len() == 2 {
            before.push("--strict".into());
        }
        let first = run(robot, &scene, &directory, &before);
        assert!(first.iter().filter(|l| l.starts_with("hash ")).count() >= 8 * slots.len(), "{robot}: {first:?}");
        assert_eq!(first, run(robot, &scene, &directory, &after), "{robot}");
    }
}
