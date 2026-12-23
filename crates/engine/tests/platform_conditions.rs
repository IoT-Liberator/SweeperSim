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
    ("crates/engine/src/sil/mod.rs", "I/O"),
    ("crates/engine/src/abi/native/lifecycle.rs", "I/O"),
    ("crates/engine/src/abi/native/tests.rs", "I/O"),
    ("crates/engine/src/abi/view/trace/archive.rs", "I/O"),
    ("crates/engine/src/bin/sweepersim/mcp/library.rs", "I/O"),
    ("crates/engine/src/physics/soft/tests.rs", "I/O"),
    ("crates/engine/tests/common/abi.rs", "I/O"),
    ("crates/engine/tests/view_trace.rs", "I/O"),
    ("crates/engine/tests/headless.rs", "I/O"),
    ("crates/engine/tests/linux_boot.rs", "I/O"),
    ("crates/engine/examples/same-call.rs", "I/O"),
    ("crates/unicorn-worker/Cargo.toml", "I/O"),
    ("crates/unicorn-worker/src/engine.rs", "I/O"),
    ("crates/unicorn-worker/tests/worker.rs", "I/O"),
    ("firmware/verify/src/library.rs", "I/O"),
    // I/O: virtualisation, which also depends on the computer's processor.
    ("crates/cpu/src/select.rs", "virtualisation"),
    ("crates/hypervisor-worker/src/lib.rs", "virtualisation"),
    ("crates/hypervisor-worker/src/main.rs", "virtualisation"),
    ("crates/hypervisor-worker/src/serve.rs", "virtualisation"),
    ("crates/hypervisor-worker/tests/", "virtualisation"),
    // Threads.
    ("crates/unicorn-worker/src/main.rs", "threads"),
    // IPC: worker processes, shared memory and pipes.
    ("crates/worker-link/Cargo.toml", "IPC"),
    ("crates/worker-link/src/", "IPC"),
    ("crates/worker-link/tests/two_process.rs", "IPC"),
    ("crates/engine/src/allwinner_r16/worker.rs", "IPC"),
    ("crates/engine/src/bin/sweepersim/mcp/process.rs", "IPC"),
    ("crates/engine/src/bin/sweepersim/mcp/worker.rs", "IPC"),
    // UI.
    ("gui/shared/src/", "UI"),
    ("gui/WinUI3/src/main.rs", "UI"),
    // Known, not justified by the above: reference numbers recorded per
    // system, one mechanical test recorded on macOS only, the MCU bench,
    // which goes away as a whole, and the MCP server's tests that leave out
    // Windows. None of those has run there: the server keeps the build
    // computer's paths from its clients only when written with `/`
    // (`bin/sweepersim/mcp/process.rs`), which `mcp_bench.rs` checks, and
    // that file makes a Unix symbolic link; `sil_interface.rs` calls `cc`.
    ("crates/engine/src/physics/tests.rs", "reference numbers"),
    ("crates/engine/src/physics/tests/mats.rs", "macOS test"),
    ("crates/engine/src/bench/", "MCU bench"),
    ("crates/engine/tests/mcp_bench.rs", "MCP on Windows"),
    ("crates/engine/tests/mcp_faults.rs", "MCP on Windows"),
    ("crates/engine/tests/mcp_firmware_job.rs", "MCP on Windows"),
    ("crates/engine/tests/mcp_world.rs", "MCP on Windows"),
    ("crates/engine/tests/sil_interface.rs", "MCP on Windows"),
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
    for top in ["crates", "examples", "firmware", "gui", "tools"] {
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
