// SPDX-License-Identifier: Apache-2.0
//! A run is commanded and read in typed values. Lines of text remain in the
//! files listed here, for the reasons given; a new one needs its reason too.

use std::{
    collections::BTreeSet,
    fs,
    path::{Path, PathBuf},
};

/// What names a program or an option that speaks in lines, or the code that
/// writes or reads them.
const NAMES: [&str; 10] = [
    "sweepersim-bench",
    "observer_text",
    "observer-text",
    "apps_command",
    "write_report_line",
    "state_text::snapshot",
    "native_view_stream_line",
    "line_protocol",
    "READ_TEXT",
    "allwinner-r16-native",
];

const PERMITTED: &[(&str, &str)] = &[
    // The macOS app reads a run's text through `sweepersim_read_v1`.
    ("crates/engine/src/abi/session.h", "the macOS app"),
    ("crates/engine/tests/session_layouts.c", "the macOS app"),
    // The macOS app decodes that text with these.
    ("crates/engine/src/abi/view/stream.rs", "the macOS app"),
    ("crates/engine/src/abi/view/view-stream.h", "the macOS app"),
    ("crates/engine/tests/view_stream.rs", "the macOS app"),
    ("crates/engine/src/robot_classes/roborock_s50/alone.rs", "the macOS app"),
    ("crates/engine/src/abi/session.rs", "the macOS app"),
    ("crates/engine/src/robot_classes/roborock_s50/session.rs", "the macOS app"),
    ("crates/engine/src/robot_classes/roborock_s50/linux/mod.rs", "the macOS app"),
    // Stands in for the program a base build replays duty traces with.
    (".github/workflows/ci.yml", "comparison with a base"),
];

fn files(dir: &Path, out: &mut Vec<PathBuf>) {
    for entry in fs::read_dir(dir).unwrap() {
        let path = entry.unwrap().path();
        let name = path.file_name().unwrap().to_string_lossy().into_owned();
        // The macOS app's own sources are checked with the app.
        if ["target", ".git", ".work", "dist", "SwiftUI", "__pycache__"].contains(&name.as_str()) {
            continue;
        }
        if path.is_dir() {
            files(&path, out);
        } else {
            out.push(path);
        }
    }
}

#[test]
fn only_the_listed_files_speak_in_lines() {
    let root = fs::canonicalize(Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")).unwrap();
    let mut all = Vec::new();
    for top in [".github", "crates", "docs", "examples", "gui", "robots", "tools"] {
        files(&root.join(top), &mut all);
    }
    for top in ["README.md", "CONTRIBUTING.md"] {
        all.push(root.join(top));
    }
    let found: BTreeSet<String> = all
        .iter()
        .filter(|path| !path.ends_with("tests/text_lines.rs"))
        .filter(|path| fs::read_to_string(path).is_ok_and(|text| NAMES.iter().any(|name| text.contains(name))))
        .map(|path| path.strip_prefix(&root).unwrap().to_string_lossy().replace('\\', "/"))
        .collect();
    let permitted: BTreeSet<String> = PERMITTED.iter().map(|(file, _)| file.to_string()).collect();
    let extra: Vec<&String> = found.difference(&permitted).collect();
    assert!(extra.is_empty(), "these speak in lines: {extra:#?}");
    let gone: Vec<&String> = permitted.difference(&found).collect();
    assert!(gone.is_empty(), "take these off the list: {gone:#?}");
}
