// SPDX-License-Identifier: Apache-2.0
//! A run is commanded and read in typed values: nothing speaks to it, or hears
//! of it, in lines of text.

use std::{
    fs,
    path::{Path, PathBuf},
};

/// What the code that would write or read such lines is called.
const NAMES: [&str; 9] = [
    "observer_text",
    "observer-text",
    "apps_command",
    "write_report_line",
    "state_text",
    "native_view_stream_line",
    "line_protocol",
    "READ_TEXT",
    "allwinner-r16-native",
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
fn nothing_speaks_in_lines() {
    let root = fs::canonicalize(Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")).unwrap();
    let mut all = Vec::new();
    for top in [
        ".github", "crates", "docs", "examples", "gui", "robots", "tools",
    ] {
        files(&root.join(top), &mut all);
    }
    for top in ["README.md", "CONTRIBUTING.md"] {
        all.push(root.join(top));
    }
    let found: Vec<&PathBuf> = all
        .iter()
        .filter(|path| !path.ends_with("tests/text_lines.rs"))
        .filter(|path| {
            fs::read_to_string(path).is_ok_and(|text| NAMES.iter().any(|name| text.contains(name)))
        })
        .collect();
    assert!(found.is_empty(), "these speak in lines: {found:#?}");
}
