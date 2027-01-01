// SPDX-License-Identifier: Apache-2.0
//! Code depends on the operating system only for I/O (virtualisation
//! included), threads, UI and IPC. These are the files that may; a new one
//! is added here with its reason, and an unsupported system is one compile
//! error in `engine/src/lib.rs`.

use std::{
    collections::BTreeSet,
    fs,
    path::{Path, PathBuf},
};

/// A name ending in `/` permits everything below it.
const PERMITTED: &[(&str, &str)] = &[
    // The one refusal of other systems.
    ("crates/engine/src/lib.rs", "compile error"),
    // I/O: loading libraries, files and their names.
    ("crates/firmware/include/sweepersim_firmware.h", "I/O"),
    ("crates/firmware/tests/compiler/mod.rs", "I/O"),
    ("crates/firmware/tests/minimal.rs", "I/O"),
    ("crates/engine/Cargo.toml", "I/O"),
    ("crates/engine/src/library_runner/dynamic_library.rs", "I/O"),
    ("crates/engine/src/library_runner/firmware.rs", "I/O"),
    ("crates/engine/src/library_runner/loaded.rs", "I/O"),
    ("crates/engine/src/robot_classes/image_lock.rs", "I/O"),
    ("crates/engine/src/library_runner/stuck_library.rs", "I/O"),
    ("crates/engine/src/abi/session.rs", "I/O"),
    ("crates/engine/src/scene/json/tests.rs", "I/O"),
    ("crates/engine/src/bin/sweepersim/mcp/workspace.rs", "I/O"),
    ("crates/engine/src/physics/soft/tests.rs", "I/O"),
    ("crates/engine/tests/app_rows.rs", "I/O"),
    ("crates/engine/tests/app_choices.rs", "I/O"),
    ("crates/engine/tests/app_runs.rs", "I/O"),
    ("crates/engine/tests/library_hang.rs", "I/O"),
    ("crates/engine/tests/app_sessions.rs", "I/O"),
    ("crates/engine/tests/start_stop.rs", "I/O"),
    ("crates/engine/tests/common/files.rs", "I/O"),
    ("crates/engine/tests/headless.rs", "I/O"),
    ("crates/engine/tests/linux_boot.rs", "I/O"),
    ("crates/engine/tests/mcp_bench.rs", "I/O"),
    ("crates/engine/examples/same-call.rs", "I/O"),
    ("crates/unicorn-a64/src/library.rs", "I/O"),
    ("crates/unicorn-a64/tests/machine.rs", "I/O"),
    ("crates/unicorn-worker/Cargo.toml", "I/O"),
    ("crates/unicorn-worker/src/engine.rs", "I/O"),
    ("crates/unicorn-worker/tests/common/mod.rs", "I/O"),
    ("crates/unicorn-worker/tests/stops.rs", "I/O"),
    // I/O: virtualisation, which also depends on the computer's processor.
    ("crates/cpu/src/select.rs", "virtualisation"),
    ("crates/hypervisor-worker/src/lib.rs", "virtualisation"),
    ("crates/hypervisor-worker/src/main.rs", "virtualisation"),
    ("crates/hypervisor-worker/src/serve.rs", "virtualisation"),
    ("crates/hypervisor-worker/tests/", "virtualisation"),
    (
        "crates/engine/src/processor/rk3308/mod.rs",
        "virtualisation",
    ),
    (
        "crates/engine/src/processor/rk3308/tests.rs",
        "virtualisation",
    ),
    ("crates/engine/src/processor/tests.rs", "I/O"),
    // IPC: worker processes, shared memory and pipes.
    ("crates/worker-link/Cargo.toml", "IPC"),
    ("crates/worker-link/src/", "IPC"),
    ("crates/worker-link/tests/two_process.rs", "IPC"),
    ("crates/engine/src/bin/sweepersim/mcp/process.rs", "IPC"),
    ("crates/engine/src/bin/sweepersim/mcp/worker.rs", "IPC"),
    // UI.
    ("gui/GTK4/src/main.rs", "UI"),
    ("gui/shared/src/", "UI"),
    ("gui/shared/tests/gettext.rs", "UI"),
    ("gui/mac/Cargo.toml", "UI"),
    ("gui/mac/src/lib.rs", "UI"),
    ("gui/WinUI3/src/main.rs", "UI"),
    // Known, not justified by the above: reference numbers recorded per
    // system.
    (
        "crates/engine/src/physics/tests/inertial.rs",
        "reference numbers",
    ),
    (
        "crates/engine/src/robot_classes/roborock_s50/mcu/closed_loop/tests.rs",
        "reference numbers",
    ),
];

/// Whether a line of source asks which operating system it is built for or
/// runs on.
fn asks_for_the_system(line: &str) -> bool {
    let code = line.trim_start();
    if code.starts_with("//") {
        return false;
    }
    let names = [
        "target_os",
        "target_family",
        "target_env",
        "target_vendor",
        "consts::OS",
    ];
    let swift_and_c = ["#if os(", "canImport(", "_WIN32", "__APPLE__", "__linux__"];
    let bare = code.contains("cfg")
        && ["unix", "windows"].iter().any(|system| {
            ["(", ", "].iter().any(|open| {
                [")", ",", " "]
                    .iter()
                    .any(|close| code.contains(&format!("{open}{system}{close}")))
            })
        });
    bare || names
        .iter()
        .chain(&swift_and_c)
        .any(|name| code.contains(name))
}

fn visit(dir: &Path, files: &mut Vec<PathBuf>) {
    for entry in fs::read_dir(dir).unwrap() {
        let path = entry.unwrap().path();
        let name = path.file_name().unwrap().to_string_lossy().into_owned();
        if path.is_dir() {
            if name != "target" && !name.starts_with('.') {
                visit(&path, files);
            }
        } else if name == "Cargo.toml"
            || ["rs", "swift", "c", "h", "cpp"]
                .iter()
                .any(|e| path.extension().is_some_and(|x| x == *e))
        {
            files.push(path);
        }
    }
}

#[test]
fn only_the_listed_files_depend_on_the_operating_system() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut files = Vec::new();
    for top in ["crates", "examples", "gui", "tools"] {
        visit(&root.join(top), &mut files);
    }
    let (mut unlisted, mut used) = (Vec::new(), BTreeSet::new());
    for path in files {
        let file = path
            .strip_prefix(&root)
            .unwrap()
            .to_string_lossy()
            .replace('\\', "/");
        // This file names what it looks for.
        if file == "crates/engine/tests/platform_conditions.rs" {
            continue;
        }
        let text = fs::read_to_string(&path).unwrap();
        let Some((number, line)) = text
            .lines()
            .enumerate()
            .find(|(_, l)| asks_for_the_system(l))
        else {
            continue;
        };
        match PERMITTED
            .iter()
            .find(|(at, _)| file == *at || at.ends_with('/') && file.starts_with(at))
        {
            Some((at, _)) => {
                used.insert(*at);
            }
            None => unlisted.push(format!("{file}:{}: {}", number + 1, line.trim())),
        }
    }
    unlisted.sort();
    assert!(
        unlisted.is_empty(),
        "these depend on the operating system and are not listed:\n{}",
        unlisted.join("\n")
    );
    let unused: Vec<_> = PERMITTED
        .iter()
        .map(|(at, _)| *at)
        .filter(|at| !used.contains(at))
        .collect();
    assert!(
        unused.is_empty(),
        "listed, but nothing there depends on the system: {unused:?}"
    );
}
