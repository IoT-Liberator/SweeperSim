// SPDX-License-Identifier: Apache-2.0
//! The K10+ from the command line, up to where its chip would boot: it takes a
//! flash image, or a kernel with its device tree.

use std::{path::Path, process::Command};

/// How `sweepersim run` ends with these images, and what it says.
fn run(images: &[&str]) -> (Option<i32>, String) {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let out = Command::new(env!("CARGO_BIN_EXE_sweepersim"))
        .args(["run", "--for", "1s", "--robot"])
        .arg(root.join("robots/k10-plus/robot.sdf"))
        .arg("--scene")
        .arg(root.join("crates/engine/tests/fixtures/room.json"))
        .args(images)
        .output()
        .unwrap();
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// These images, none of which exists, are refused.
fn refused(images: &[&str], expected: &str) {
    let (code, said) = run(images);
    assert_eq!(code, Some(2), "{said}");
    assert!(said.contains(expected), "{said}");
}

#[test]
fn it_boots_from_a_flash_image_or_a_kernel() {
    refused(
        &["--flash", "no.nand"],
        "flash image no.nand does not exist",
    );
    refused(
        &["--linux-image", "no.image", "--device-tree", "no.dtb"],
        "kernel image no.image does not exist",
    );
    let here = env!("CARGO_BIN_EXE_sweepersim");
    refused(
        &["--linux-image", here, "--device-tree", "no.dtb"],
        "device tree no.dtb does not exist",
    );
    refused(
        &["--device-tree", "no.dtb"],
        "--device-tree goes with --linux-image",
    );
}

/// The commands are those of the programs of a flash image.
#[test]
fn a_kernel_of_ones_own_takes_no_command() {
    let here = env!("CARGO_BIN_EXE_sweepersim");
    refused(
        &[
            "--linux-image",
            here,
            "--device-tree",
            here,
            "--command-at",
            "0",
            "clean",
        ],
        "Command is not an input",
    );
}

/// Files that are there reach the processor, which finds no kernel in them.
#[test]
fn its_images_reach_the_processor() {
    let here = env!("CARGO_BIN_EXE_sweepersim");
    let (code, said) = run(&["--linux-image", here, "--device-tree", here]);
    let reached = code == Some(3) && !said.contains("takes no option");
    assert!(reached, "{code:?} {said}");
}

/// Emulation can be asked for everywhere, and the run says that it emulates.
/// Without the emulator's libraries it ends there, naming what is missing.
#[test]
fn emulation_is_had_for_the_asking() {
    let here = env!("CARGO_BIN_EXE_sweepersim");
    let (code, said) = run(&[
        "--linux-image",
        here,
        "--device-tree",
        here,
        "--cpu",
        "emulate",
        "--shim-dir",
        "no.folder",
    ]);
    assert_eq!(code, Some(3), "{said}");
    assert!(said.contains("The processor is emulated"), "{said}");
    // The worker's program or, where it is built, the libraries it wants.
    let missing = ["sweepersim-unicorn-a64-worker", "no.folder"];
    assert!(missing.iter().any(|name| said.contains(name)), "{said}");
}

#[test]
fn the_cpu_is_one_of_three_words() {
    refused(
        &["--flash", "no.nand", "--cpu", "fast"],
        "use auto, emulate or virtualize",
    );
}
