// SPDX-License-Identifier: Apache-2.0
//! `sweepersim run` with libraries of the firmware interface.
#![cfg(any(target_os = "macos", target_os = "linux", windows))]

use std::{path::Path, process::Command};

/// A C source, relative to `crates/`, as a library.
fn library(directory: &Path, source: &str) -> std::path::PathBuf {
    let crates = Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let name = Path::new(source).file_stem().unwrap().to_str().unwrap();
    let out = directory.join(format!("{name}{}", std::env::consts::DLL_SUFFIX));
    let mut compiler = Command::new(if cfg!(windows) { "clang" } else { "cc" });
    compiler.args(["-shared", "-I"]).arg(crates.join("firmware/include"));
    if cfg!(unix) {
        compiler.arg("-fPIC");
    }
    compiler.arg("-o").arg(&out).arg(crates.join(source));
    assert!(compiler.status().unwrap().success());
    out
}

/// One library that is the whole robot drives each built-in robot.
#[test]
fn one_library_drives_every_robot() {
    let directory = Path::new(env!("CARGO_TARGET_TMPDIR")).join("firmware_libraries");
    std::fs::create_dir_all(&directory).unwrap();
    let file = library(&directory, "../examples/minimal-universal/minimal.c");
    let room = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/native-firmware/scenes/room.json");
    for robot in ["roborock_s50", "roborock_s6_pure", "xiaomi_mijia_g1_mjstg1"] {
        let text = directory.join(format!("{robot}.txt"));
        let result = Command::new(env!("CARGO_BIN_EXE_sweepersim"))
            .args(["run", "--robot", robot, "--for", "2s", "--pace", "max", "--scene"])
            .arg(&room)
            .arg("--processor")
            .arg(format!("all=library:{}", file.display()))
            .arg("--legacy-text")
            .arg(&text)
            .output()
            .unwrap();
        assert!(result.status.success(), "{robot}: {}", String::from_utf8_lossy(&result.stderr));
        let text = std::fs::read_to_string(text).unwrap();
        let poses: Vec<_> = text.lines().filter_map(|line| line.strip_prefix("POSE ")?.split(" rays=").next()).collect();
        assert_ne!(poses.first(), poses.last(), "{robot} did not move: {poses:?}");
    }
}

/// Runs a library of `tests/firmware` as the whole S50; the events are text.
fn run_whole(name: &str, time: &str) -> (std::process::Output, String) {
    let directory = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::create_dir_all(&directory).unwrap();
    let file = library(&directory, &format!("sim-core/tests/firmware/{name}.c"));
    let room = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/native-firmware/scenes/room.json");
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
    assert!(result.status.success(), "{}", String::from_utf8_lossy(&result.stderr));
    assert!(events.contains(r#""channel":"all.console","text":"last words""#), "{events}");
}

/// Also what a firmware prints in the step that ends the run.
#[test]
fn the_last_words_of_a_failing_firmware_reach_the_session() {
    let (result, events) = run_whole("last_words", "100ms");
    assert!(!result.status.success() && String::from_utf8_lossy(&result.stderr).contains("all: giving up"));
    for line in ["last words", "and then"] {
        assert!(events.contains(&format!(r#""channel":"all.console","text":"{line}""#)), "{events}");
    }
}
