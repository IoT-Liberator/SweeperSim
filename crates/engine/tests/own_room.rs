// SPDX-License-Identifier: Apache-2.0
//! `examples/own-room`, the scene of `docs/add-a-scene.md`, as the command
//! line reads it: the minimal firmware drives in it until it meets a wall.

use std::{path::Path, process::Command};

#[path = "common/files.rs"]
#[allow(dead_code)]
mod files;

#[test]
fn the_example_room_is_read_and_driven_in() {
    let room = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/own-room/room.json");
    let library = files::built(&files::build_dir(), "minimal_universal");
    let result = Command::new(env!("CARGO_BIN_EXE_sweepersim"))
        .args([
            "run",
            "--for",
            "25s",
            "--press-start-at",
            "200ms",
            "--pace",
            "max",
            "--scene",
        ])
        .arg(&room)
        .arg("--processor")
        .arg(format!("all=library:{}", library.display()))
        .output()
        .unwrap();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    let events = String::from_utf8_lossy(&result.stdout);
    assert!(
        events.contains(r#""sensor":"bumper.left""#),
        "the robot met no wall"
    );
}
