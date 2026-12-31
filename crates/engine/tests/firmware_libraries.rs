// SPDX-License-Identifier: Apache-2.0
//! `sweepersim run` with libraries of the firmware interface.

use std::{path::Path, process::Command};

#[path = "common/files.rs"]
#[allow(dead_code)]
mod files;

/// A C source, relative to `crates/`, as a library.
fn library(directory: &Path, source: &str) -> std::path::PathBuf {
    let crates = Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let name = Path::new(source).file_stem().unwrap().to_str().unwrap();
    let out = directory.join(format!("{name}{}", std::env::consts::DLL_SUFFIX));
    files::compile_c_library(&crates.join(source), &out);
    out
}

/// One library that is the whole robot drives each built-in robot.
#[test]
fn one_library_drives_every_robot() {
    let directory = Path::new(env!("CARGO_TARGET_TMPDIR")).join("firmware_libraries");
    std::fs::create_dir_all(&directory).unwrap();
    let file = library(&directory, "../examples/minimal-universal/minimal.c");
    let room = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
    for robot in ["roborock_s50", "roborock_s6_pure", "xiaomi_mijia_g1_mjstg1"] {
        let result = Command::new(env!("CARGO_BIN_EXE_sweepersim"))
            .args([
                "run",
                "--robot",
                robot,
                "--for",
                "2s",
                "--press-start-at",
                "200ms",
                "--pace",
                "max",
                "--scene",
            ])
            .arg(&room)
            .arg("--processor")
            .arg(format!("all=library:{}", file.display()))
            .output()
            .unwrap();
        assert!(
            result.status.success(),
            "{robot}: {}",
            String::from_utf8_lossy(&result.stderr)
        );
        let events = String::from_utf8_lossy(&result.stdout);
        let poses: Vec<_> = events
            .lines()
            .filter_map(|line| Some(line.split_once("\"pose\":")?.1.split_once('}')?.0))
            .collect();
        assert_ne!(
            poses.first(),
            poses.last(),
            "{robot} did not move: {poses:?}"
        );
    }
}

/// Runs a library of `tests/firmware` as the whole S50; the events are text.
fn run_whole(name: &str, time: &str) -> (std::process::Output, String) {
    let directory = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::create_dir_all(&directory).unwrap();
    let file = library(&directory, &format!("engine/tests/firmware/{name}.c"));
    let room = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
    let result = Command::new(env!("CARGO_BIN_EXE_sweepersim"))
        .args(["run", "--for", time, "--pace", "max", "--trace", "--scene"])
        .arg(&room)
        .arg("--processor")
        .arg(format!("all=library:{}", file.display()))
        .output()
        .unwrap();
    let events = String::from_utf8_lossy(&result.stdout).into_owned();
    (result, events)
}

/// Text whose line never ends is still in the session when the run ends.
#[test]
fn an_unfinished_line_reaches_the_session() {
    let (result, events) = run_whole("unfinished_line", "100ms");
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    assert!(
        events.contains(r#""channel":"all.console","text":"last words""#),
        "{events}"
    );
}

/// Also what a firmware prints in the step that ends the run.
#[test]
fn the_last_words_of_a_failing_firmware_reach_the_session() {
    let (result, events) = run_whole("last_words", "100ms");
    assert!(
        !result.status.success()
            && String::from_utf8_lossy(&result.stderr).contains("all: giving up")
    );
    for line in ["last words", "and then"] {
        assert!(
            events.contains(&format!(r#""channel":"all.console","text":"{line}""#)),
            "{events}"
        );
    }
}

/// A table that does nothing, saying which boards and processors it is for.
fn saying(directory: &Path, name: &str, boards: &str, processors: &str) -> std::path::PathBuf {
    let source = directory.join(format!("{name}.c"));
    let text = format!(
        "#include \"sweepersim_firmware.h\"\n\
         SWEEPERSIM_EXPORT const SweeperSimFirmware *sweepersim_firmware(void) {{\n\
         static const SweeperSimFirmware firmware = {{sizeof firmware, SWEEPERSIM_FIRMWARE_VERSION,\n\
         \"{name}\", {boards}, \"{processors}\", 0, 0, 0}};\n\
         return &firmware;\n}}\n"
    );
    std::fs::write(&source, text).unwrap();
    let out = directory.join(format!("{name}{}", std::env::consts::DLL_SUFFIX));
    files::compile_c_library(&source, &out);
    out
}

/// What is offered first for a robot: the library made for its board and
/// processors, else one for any robot.
#[test]
fn a_robot_is_offered_the_firmware_made_for_it() {
    let directory = Path::new(env!("CARGO_TARGET_TMPDIR")).join("offered");
    std::fs::create_dir_all(&directory).unwrap();
    let any = saying(&directory, "any", "0", "all");
    let pair = saying(&directory, "pair", "\"s50_mainboard\"", "ap mcu");
    let libraries = [directory.join("not-there"), any.clone(), pair.clone()];
    let read = sweepersim_engine::host::read_firmware(&libraries);
    let offered = |robot: &str| sweepersim_engine::host::offered_firmware(robot, &read);
    let slots = |names: &[(&str, &Path)]| {
        names
            .iter()
            .map(|(s, f)| (s.to_string(), f.to_path_buf()))
            .collect()
    };
    assert_eq!(
        offered("roborock_s50"),
        slots(&[("ap", &pair), ("mcu", &pair)])
    );
    // As the catalog names a built-in robot.
    assert_eq!(
        offered("builtin:roborock_s50"),
        slots(&[("ap", &pair), ("mcu", &pair)])
    );
    assert_eq!(offered("roborock_s6_pure"), slots(&[("all", &any)]));
    assert_eq!(offered("xiaomi_mijia_g1_mjstg1"), slots(&[("all", &any)]));
}

/// A library for the whole robot in one processor's slot: the answer says where it goes.
#[test]
fn a_library_for_the_whole_robot_is_pointed_to_its_slot() {
    let directory = Path::new(env!("CARGO_TARGET_TMPDIR")).join("whole_robot");
    std::fs::create_dir_all(&directory).unwrap();
    let file = library(&directory, "../examples/minimal-universal/minimal.c");
    let result = Command::new(env!("CARGO_BIN_EXE_sweepersim"))
        .args(["run", "--for", "1s", "--scene"])
        .arg(Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json"))
        .arg("--processor")
        .arg(format!("mcu=library:{}", file.display()))
        .output()
        .unwrap();
    let said = String::from_utf8_lossy(&result.stderr);
    assert_eq!(result.status.code(), Some(2), "{said}");
    assert!(
        said.contains("is for the whole robot: give it as --processor all=library:"),
        "{said}"
    );
}
