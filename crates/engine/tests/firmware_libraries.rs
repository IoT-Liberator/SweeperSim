// SPDX-License-Identifier: Apache-2.0
//! `sweepersim run` with libraries of the firmware interface.
#![cfg(any(target_os = "macos", target_os = "linux", windows))]

use std::{path::Path, process::Command};

/// The smallest firmware, in C, as a library.
fn minimal(directory: &Path) -> std::path::PathBuf {
    let crates = Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let out = directory.join(format!("minimal{}", std::env::consts::DLL_SUFFIX));
    let mut compiler = Command::new(if cfg!(windows) { "clang" } else { "cc" });
    compiler.args(["-shared", "-I"]).arg(crates.join("firmware/include"));
    if cfg!(unix) {
        compiler.arg("-fPIC");
    }
    compiler.arg("-o").arg(&out).arg(crates.join("../examples/minimal-universal/minimal.c"));
    assert!(compiler.status().unwrap().success());
    out
}

/// One library that is the whole robot drives each built-in robot.
#[test]
fn one_library_drives_every_robot() {
    let directory = Path::new(env!("CARGO_TARGET_TMPDIR")).join("firmware_libraries");
    std::fs::create_dir_all(&directory).unwrap();
    let file = minimal(&directory);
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
