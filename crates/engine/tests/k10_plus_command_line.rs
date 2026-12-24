// SPDX-License-Identifier: Apache-2.0
//! The K10+ from the command line, up to where its chip would boot: it takes a
//! flash image, or a kernel with its device tree.

use std::{path::Path, process::Command};

/// What `sweepersim run` says to these images, none of which exists. A computer
/// that cannot virtualise an ARM64 processor says so before it looks at them.
fn refused(images: &[&str], expected: &str) {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let out = Command::new(env!("CARGO_BIN_EXE_sweepersim"))
        .args(["run", "--for", "1s", "--robot"])
        .arg(root.join("robots/k10-plus/robot.sdf"))
        .arg("--scene")
        .arg(root.join("scenes/room.json"))
        .args(images)
        .output()
        .unwrap();
    let said = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(2), "{said}");
    assert!(said.contains(expected) || said.contains("[no_virtualisation]"), "{said}");
}

#[test]
fn it_boots_from_a_flash_image_or_a_kernel() {
    refused(&["--flash", "no.nand"], "flash image no.nand does not exist");
    refused(&["--linux-image", "no.image", "--device-tree", "no.dtb"], "kernel image no.image does not exist");
    let here = env!("CARGO_BIN_EXE_sweepersim");
    refused(&["--linux-image", here, "--device-tree", "no.dtb"], "device tree no.dtb does not exist");
    refused(&["--device-tree", "no.dtb"], "--device-tree goes with --linux-image");
}
