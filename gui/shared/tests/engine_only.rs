// SPDX-License-Identifier: Apache-2.0
//! What the apps leave to the engine: its Rust types start and command runs,
//! and it alone reads robot descriptions.
use std::{fs, path::Path};

/// The engine's C functions that make, start, command, record or read a run.
const RUN: &[&str] = &[
    "sweepersim_open",
    "sweepersim_command",
    "sweepersim_read",
    "sweepersim_close",
    "sweepersim_native_create",
    "sweepersim_native_free",
    "sweepersim_native_send",
    "sweepersim_native_run",
    "sweepersim_native_processor",
    "sweepersim_native_board",
    "sweepersim_native_firmware_robot",
    "sweepersim_native_record",
    "sweepersim_native_scene_command",
];

fn sources(folder: &Path, found: &mut Vec<String>) {
    for entry in fs::read_dir(folder).unwrap() {
        let path = entry.unwrap().path();
        if path.is_dir() {
            sources(&path, found);
        } else if path.extension().is_some_and(|e| e == "rs") {
            let text = fs::read_to_string(&path).unwrap();
            for name in RUN.iter().filter(|name| text.contains(*name)) {
                found.push(format!("{}: {name}", path.display()));
            }
        }
    }
}

#[test]
fn no_c_function_starts_or_commands_a_run() {
    let mut found = Vec::new();
    for app in ["src", "../GTK4/src", "../WinUI3/src"] {
        sources(&Path::new(env!("CARGO_MANIFEST_DIR")).join(app), &mut found);
    }
    assert!(found.is_empty(), "{found:#?}");
}

#[test]
fn the_engine_alone_reads_descriptions() {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    let mut read = Vec::new();
    for entry in fs::read_dir(folder).unwrap() {
        let path = entry.unwrap().path();
        // The offline check of the meshes against their descriptions is a
        // program of its own.
        if path.is_file() && !path.ends_with("scene_check.rs") {
            let text = fs::read_to_string(&path).unwrap();
            let program = text.split("#[cfg(test)]").next().unwrap();
            if program.contains("roxmltree") {
                read.push(path);
            }
        }
    }
    assert!(read.is_empty(), "{read:#?}");
}

/// What a view draws comes as the engine's Rust types: the portable code takes
/// no C function of the engine.
#[test]
fn no_c_function_of_the_engine_is_declared() {
    let mut found = Vec::new();
    declarations(
        &Path::new(env!("CARGO_MANIFEST_DIR")).join("src"),
        &mut found,
    );
    assert!(found.is_empty(), "{found:#?}");
}

fn declarations(folder: &Path, found: &mut Vec<String>) {
    for entry in fs::read_dir(folder).unwrap() {
        let path = entry.unwrap().path();
        if path.is_dir() {
            declarations(&path, found);
        } else if path.extension().is_some_and(|e| e == "rs") {
            let text = fs::read_to_string(&path).unwrap();
            for (number, line) in text.lines().enumerate() {
                if ["extern \"C\"", "link_name", "sweepersim_native"]
                    .iter()
                    .any(|mark| line.contains(mark))
                {
                    found.push(format!(
                        "{}:{}: {}",
                        path.display(),
                        number + 1,
                        line.trim()
                    ));
                }
            }
        }
    }
}
