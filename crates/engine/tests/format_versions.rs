// SPDX-License-Identifier: Apache-2.0
//! The version of scene, robot and station files, and what is said of the
//! members nothing reads.

#[path = "common/files.rs"]
mod files;

use std::{
    path::{Path, PathBuf},
    process::Command,
};
use sweepersim_engine::host::{robot_model, scene_station, unread_members};

fn tree() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn written(name: &str, text: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("sweepersim-formats-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join(name);
    std::fs::write(&path, text).unwrap();
    path
}

const ROOM: &str =
    r######""width":4,"height":4,"cell":0.5,"grid":"#####..##..#####","dockApproach":[1,1,0]"######;

fn refused(error: impl std::fmt::Display, what: &str) {
    let error = error.to_string();
    assert!(
        error.contains(&format!("{what} is version 2")) && error.contains("reads version 1"),
        "{error}"
    );
}

/// The S50's description with `from` replaced by `to`.
fn s50(name: &str, from: &str, to: &str) -> String {
    let text = std::fs::read_to_string(tree().join("robots/s50/robot.sdf")).unwrap();
    assert!(text.contains(from), "{from}");
    written(name, &text.replacen(from, to, 1))
        .to_str()
        .unwrap()
        .into()
}

#[test]
fn a_newer_scene_is_refused_and_one_without_a_version_is_the_first() {
    for (name, version) in [("none.json", ""), ("one.json", r#""version":1,"#)] {
        assert_eq!(
            scene_station(&written(name, &format!("{{{version}{ROOM}}}"))).unwrap(),
            None
        );
    }
    let newer = written(
        "two.json",
        &format!(r#"{{"version":2,"somethingElse":{{}},{ROOM}}}"#),
    );
    refused(scene_station(&newer).unwrap_err(), "This scene");
    for bad in ["0", "1.5", "\"1\"", "-1", "null"] {
        let scene = written("bad.json", &format!(r#"{{"version":{bad},{ROOM}}}"#));
        let error = scene_station(&scene).unwrap_err().to_string();
        assert!(error.contains("version"), "{bad}: {error}");
    }
}

#[test]
fn a_newer_robot_or_station_is_refused() {
    let newer = s50(
        "newer.sdf",
        "<sim:version>1</sim:version>",
        "<sim:version>2</sim:version>",
    );
    refused(
        robot_model(Some(&newer)).err().unwrap(),
        "This robot description",
    );
    let none = s50("unversioned.sdf", "<sim:version>1</sim:version>", "");
    robot_model(Some(&none)).unwrap();
    let station = std::fs::read_to_string(tree().join("robots/s50/dock.sdf")).unwrap();
    let station = station.replacen(
        "<sim:version>1</sim:version>",
        "<sim:version>2</sim:version>",
        1,
    );
    written("dock2.sdf", &station);
    let scene = written(
        "station2.json",
        &format!(r#"{{{ROOM},"dock":[1,0.5,1.5707963],"dockFile":"dock2.sdf"}}"#),
    );
    let (code, stderr) = run(&scene, None);
    assert_ne!(code, 0, "{stderr}");
    refused(stderr, "This station description");
}

/// A short headless run of the example firmware, and its standard error and
/// events.
fn run(scene: &Path, robot: Option<&str>) -> (i32, String) {
    let programs = Path::new(env!("CARGO_BIN_EXE_sweepersim"))
        .parent()
        .unwrap();
    let library = format!(
        "all=library:{}",
        files::built(programs, "minimal_universal").display()
    );
    let mut command = Command::new(env!("CARGO_BIN_EXE_sweepersim"));
    command
        .args([
            "run",
            "--processor",
            &library,
            "--for",
            "1s",
            "--pace",
            "max",
            "--scene",
        ])
        .arg(scene);
    if let Some(robot) = robot {
        command.args(["--robot", robot]);
    }
    let output = command.output().unwrap();
    let text = [output.stdout, output.stderr].concat();
    (
        output.status.code().unwrap_or(-1),
        String::from_utf8_lossy(&text).into_owned(),
    )
}

#[test]
fn members_nothing_reads_are_named_once_by_a_run() {
    let scene = written(
        "typo.json",
        &format!(r#"{{{ROOM},"flor":1,"wall":[1,1,0],"stairs":[1,1,0]}}"#),
    );
    let robot = s50("typo.sdf", "<sim:profile>", "<sim:floorr/><sim:profile>");
    let (code, output) = run(&scene, Some(&robot));
    assert_eq!(code, 0, "{output}");
    // Once on standard error and once as an engine line among the events.
    let (events, errors): (Vec<_>, Vec<_>) = output.lines().partition(|line| line.starts_with('{'));
    for name in ["flor. ", "sim:floorr"] {
        for lines in [&events, &errors] {
            let told = lines
                .iter()
                .filter(|line| line.contains(name) && line.contains("nothing reads"))
                .count();
            assert_eq!(told, 1, "{name}: {output}");
        }
    }
    assert!(
        !output.contains("wall,") && !output.contains("stairs"),
        "{output}"
    );
}

#[test]
fn names_says_what_nothing_reads_in_a_description() {
    let robot = s50(
        "names.sdf",
        "<sim:mu_static>",
        "<sim:mu_statc>1</sim:mu_statc><sim:mu_static>",
    );
    let output = Command::new(env!("CARGO_BIN_EXE_sweepersim"))
        .args(["names", "--robot", &robot])
        .output()
        .unwrap();
    let errors = String::from_utf8_lossy(&output.stderr);
    assert!(output.status.success(), "{errors}");
    assert!(
        errors.contains("nothing reads") && errors.contains("sim:mu_statc"),
        "{errors}"
    );
}

/// Scene files of the tree: the JSON files with a grid, but for display files.
fn scenes(dir: &Path, found: &mut Vec<PathBuf>) {
    for entry in std::fs::read_dir(dir).unwrap().flatten() {
        let path = entry.path();
        if path.is_dir() {
            scenes(&path, found);
        } else if path.extension().is_some_and(|e| e == "json")
            && std::fs::read_to_string(&path).is_ok_and(|text| text.contains("\"cell\""))
        {
            found.push(path);
        }
    }
}

#[test]
fn the_files_of_the_tree_have_a_version_and_no_unread_member() {
    let mut files = Vec::new();
    for dir in [
        "scenes",
        "examples/own-room",
        "crates/engine/tests/fixtures",
    ] {
        scenes(&tree().join(dir), &mut files);
    }
    assert!(files.len() >= 5, "{files:?}");
    for scene in files {
        let text = std::fs::read_to_string(&scene).unwrap();
        assert!(
            text.contains("\"version\": 1") || text.contains("\"version\":1"),
            "{}",
            scene.display()
        );
        assert_eq!(
            unread_members(Some(&scene), None),
            [""; 0],
            "{}",
            scene.display()
        );
    }
    let mut robots: Vec<String> = sweepersim_robot_catalog_names();
    robots.push(
        tree()
            .join("examples/box-robot/robot.sdf")
            .to_str()
            .unwrap()
            .into(),
    );
    for robot in robots {
        robot_model(Some(&robot)).unwrap();
        assert_eq!(unread_members(None, Some(&robot)), [""; 0], "{robot}");
    }
    for sdf in [
        "robots/s50/robot.sdf",
        "robots/s50/dock.sdf",
        "robots/s6-pure/robot.sdf",
        "robots/mjstg1/robot.sdf",
        "robots/k10-plus/robot.sdf",
        "robots/k10-plus/dock.sdf",
        "examples/box-robot/robot.sdf",
    ] {
        let text = std::fs::read_to_string(tree().join(sdf)).unwrap();
        assert!(text.contains("<sim:version>1</sim:version>"), "{sdf}");
    }
}

fn sweepersim_robot_catalog_names() -> Vec<String> {
    let registry = std::fs::read_to_string(tree().join("robots/registry.tsv")).unwrap();
    registry
        .lines()
        .filter(|l| !l.is_empty() && !l.starts_with('#'))
        .map(|l| l.split('\t').nth(1).unwrap().to_string())
        .map(|dir| {
            tree()
                .join("robots")
                .join(dir)
                .join("robot.sdf")
                .to_str()
                .unwrap()
                .into()
        })
        .collect()
}
