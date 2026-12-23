// SPDX-License-Identifier: Apache-2.0
//! User-visible text lives in `gui/strings`: a literal in the code of an app,
//! or of the engine's refusals, that reads as text fails here. What may stay is
//! in `allowed.txt`: units, format strings, names and protocol words.
use std::{collections::BTreeSet, path::Path};
mod lexer;

/// Calls whose literal argument is shown, even when it is one lower-case word.
const SHOWN: [&str; 16] = [
    "Text(", "Button(", "Label(", "Toggle(", "Picker(", "Section(", "Menu(", ".help(", ".accessibilityLabel(",
    ".accessibilityValue(", "set_label(", "set_text(", "set_title(", "set_tooltip_text(", "set_placeholder_text(", "title:",
];
/// Lines that write to a terminal or a log, or stop the program.
const LOGS: [&str; 11] = [
    "print(", "println!", "eprint", "panic!", "fatalError(", "precondition", "assert", ".expect(", "NSLog(",
    "R16_NATIVE_ERROR", "\\(error) ",
];
/// Files without UI text: the printed labels of the 3D models, and the programs
/// that test the GTK app and check scene files from a terminal.
const NOT_UI: [&str; 7] = [
    "MJSTG1Model.swift", "S50Dock.swift", "S50Housing.swift", "S50Underside.swift", "S6PureModel.swift",
    "probe.rs", "scene_check.rs",
];
/// The names XAML gives its elements, which the code finds them by.
fn element_names() -> BTreeSet<String> {
    let source = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../gui/WinUI3/src");
    ["shell.xaml", "inspector.xaml", "scope.xaml"]
        .iter()
        .flat_map(|file| {
            let markup = std::fs::read_to_string(source.join(file)).unwrap();
            markup.split("x:Name=\"").skip(1).map(|name| name.split('"').next().unwrap().to_string()).collect::<Vec<_>>()
        })
        .collect()
}

fn reads_as_text(literal: &str) -> bool {
    let words: Vec<&str> = literal.split(' ').filter(|w| !w.is_empty()).collect();
    let word = |w: &str| {
        let w = w.trim_matches(|c: char| !c.is_alphabetic());
        w.chars().count() > 1 && w.chars().all(|c| c.is_alphabetic() || c == '\'' || c == '-')
    };
    let sentence = words.windows(2).any(|pair| word(pair[0]) && word(pair[1]));
    let titled = literal.split(|c: char| !c.is_alphabetic()).any(|w| {
        let mut letters = w.chars();
        letters.next().is_some_and(char::is_uppercase) && w.chars().count() > 2 && letters.all(char::is_lowercase)
    });
    // Identifiers, paths and keys have no spaces but dots, underscores or slashes.
    let name = words.len() == 1 && literal.contains(['.', '_', '/']);
    let shader = literal.contains("void main") || literal.starts_with("#version");
    !name && !shader && (sentence || titled)
}

fn files(path: &Path, extensions: &[&str], out: &mut Vec<std::path::PathBuf>) {
    if path.is_file() {
        out.push(path.into());
        return;
    }
    for entry in std::fs::read_dir(path).unwrap_or_else(|e| panic!("{}: {e}", path.display())) {
        let path = entry.unwrap().path();
        let name = path.file_name().unwrap().to_string_lossy().into_owned();
        if path.is_dir() {
            if !["Tests", "tests", "target", "Assets.xcassets"].contains(&name.as_str()) {
                files(&path, extensions, out);
            }
        } else if name != "tests.rs" && !NOT_UI.contains(&name.as_str()) && extensions.iter().any(|e| name.ends_with(e)) {
            out.push(path);
        }
    }
}

fn check(paths: &[&str], extensions: &[&str]) {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let allowed: BTreeSet<&str> = include_str!("allowed.txt").lines().filter(|l| !l.starts_with('#')).collect();
    let mut found = Vec::new();
    let ids = element_names();
    let mut sources = Vec::new();
    for path in paths {
        files(&root.join(path), extensions, &mut sources);
    }
    sources.sort();
    for file in sources {
        let source = std::fs::read_to_string(&file).unwrap();
        let name = file.strip_prefix(&root).unwrap().display().to_string();
        let lines: Vec<&str> = source.lines().collect();
        let literals = if name.ends_with(".xaml") { lexer::markup(&source) } else { lexer::code(&source, name.ends_with(".swift")) };
        for literal in literals {
            let line = lines[literal.line - 1];
            // An entry of allowed.txt holds everywhere, or in one file: `file|literal`.
            let file_name = file.file_name().unwrap().to_string_lossy();
            let id = name.starts_with("gui/WinUI3") && !literal.markup && ids.contains(&literal.text);
            let scoped = format!("{file_name}|{}", literal.text);
            if id || allowed.contains(literal.text.as_str()) || allowed.contains(scoped.as_str()) || LOGS.iter().any(|l| line.contains(l)) {
                continue;
            }
            let shown = SHOWN.iter().any(|call| literal.before.trim_end().ends_with(call))
                && literal.text.chars().filter(|c| c.is_alphabetic()).count() > 1;
            if literal.markup || shown || reads_as_text(&literal.text) {
                found.push(format!("{name}:{}: {:?}", literal.line, literal.text));
            }
        }
    }
    assert!(found.is_empty(), "{} texts outside gui/strings:\n{}", found.len(), found.join("\n"));
}

#[test]
fn engine_messages() {
    check(&["crates/engine/src/robot/choices.rs"], &[".rs"]);
}

#[test]
fn macos_app() {
    check(&["gui/SwiftUI"], &[".swift"]);
}

#[test]
fn shared_views() {
    check(&["gui/shared/src"], &[".rs"]);
}

#[test]
fn linux_app() {
    check(&["gui/GTK4/src"], &[".rs"]);
}

#[test]
fn windows_app() {
    check(&["gui/WinUI3/src"], &[".rs", ".xaml"]);
}
