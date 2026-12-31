// SPDX-License-Identifier: Apache-2.0
//! A robot of one's own, as the command line reads it: the smallest
//! description, a bumper it does not take and a broken mesh.

use std::{
    fs,
    path::{Path, PathBuf},
    process::{Command, Output},
};

/// A copy of `examples/box-robot`, the smallest robot of one's own.
fn own_robot(name: &str) -> PathBuf {
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/box-robot");
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    let _ = fs::remove_dir_all(&folder);
    fs::create_dir_all(folder.join("robot")).unwrap();
    for file in ["robot.sdf", "robot/scene.json", "robot/mesh.bin"] {
        fs::copy(example.join(file), folder.join(file)).unwrap();
    }
    folder
}

fn names(folder: &Path) -> Output {
    Command::new(env!("CARGO_BIN_EXE_sweepersim"))
        .args(["names", "--robot"])
        .arg(folder.join("robot.sdf"))
        .output()
        .unwrap()
}

fn said(output: &Output) -> String {
    String::from_utf8_lossy(&output.stderr).into_owned()
}

#[test]
fn the_smallest_description_and_its_mesh_are_read() {
    let output = names(&own_robot("smallest"));
    assert!(output.status.success(), "{}", said(&output));
    assert!(String::from_utf8_lossy(&output.stdout).contains("output wheel.left.duty"));
    assert!(!said(&output).contains("mesh"), "{}", said(&output));
}

#[test]
fn a_box_for_a_bumper_is_named() {
    let folder = own_robot("box-bumper");
    let file = folder.join("robot.sdf");
    let round = "<cylinder><radius>0.155</radius><length>0.07</length></cylinder>";
    let text = fs::read_to_string(&file).unwrap();
    assert!(text.contains(round));
    fs::write(
        &file,
        text.replace(round, "<box><size>0.3 0.3 0.07</size></box>"),
    )
    .unwrap();
    let output = names(&folder);
    assert_eq!(output.status.code(), Some(2));
    let wants = "link front_bumper/collision shell/geometry: a box is not taken for the bumper's shell, only a cylinder";
    assert!(said(&output).contains(wants), "{}", said(&output));
}

#[test]
fn a_broken_mesh_is_said() {
    let folder = own_robot("broken-mesh");
    let mesh = folder.join("robot/mesh.bin");
    let mut bytes = fs::read(&mesh).unwrap();
    bytes.push(0);
    fs::write(&mesh, bytes).unwrap();
    let output = names(&folder);
    assert!(output.status.success(), "{}", said(&output));
    assert!(said(&output).contains("mesh.bin"), "{}", said(&output));
}
