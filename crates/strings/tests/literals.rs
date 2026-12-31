// SPDX-License-Identifier: Apache-2.0
//! User-visible text lives in `gui/strings`: a literal in the code of an app,
//! or of the engine's refusals, that reads as text fails here. What may stay is
//! in `allowed.txt`: units, format strings, names and protocol words.
use std::{collections::BTreeSet, path::Path};
mod lexer;

/// Calls whose literal argument is shown, even when it is one lower-case word.
const SHOWN: [&str; 16] = [
    "Text(",
    "Button(",
    "Label(",
    "Toggle(",
    "Picker(",
    "Section(",
    "Menu(",
    ".help(",
    ".accessibilityLabel(",
    ".accessibilityValue(",
    "set_label(",
    "set_text(",
    "set_title(",
    "set_tooltip_text(",
    "set_placeholder_text(",
    "title:",
];
/// Lines that write to a terminal or a log, or stop the program.
const LOGS: [&str; 11] = [
    "print(",
    "println!",
    "eprint",
    "panic!",
    "fatalError(",
    "precondition",
    "assert",
    ".expect(",
    "NSLog(",
    "R16_NATIVE_ERROR",
    "\\(error) ",
];
/// Files without UI text: bone names and shader source of the 3D models, and
/// the programs that check scene files from a terminal.
const NOT_UI: [&str; 4] = [
    "MechanicsRig.swift",
    "RobotNodes.swift",
    "StudioFinish.swift",
    "scene_check.rs",
];
/// The markup files of the Windows app.
const XAML: [&str; 4] = [
    "shell.xaml",
    "inspector.xaml",
    "analyzer.xaml",
    "map_window.xaml",
];
/// The names XAML gives its elements, which the code finds them by.
fn element_names() -> BTreeSet<String> {
    let source = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../gui/WinUI3/src");
    XAML.iter()
        .flat_map(|file| {
            let markup = std::fs::read_to_string(source.join(file)).unwrap();
            markup
                .split("x:Name=\"")
                .skip(1)
                .map(|name| name.split('"').next().unwrap().to_string())
                .collect::<Vec<_>>()
        })
        .collect()
}

fn reads_as_text(literal: &str) -> bool {
    let words: Vec<&str> = literal.split(' ').filter(|w| !w.is_empty()).collect();
    let word = |w: &str| {
        let w = w.trim_matches(|c: char| !c.is_alphabetic());
        w.chars().count() > 1
            && w.chars()
                .all(|c| c.is_alphabetic() || c == '\'' || c == '-')
    };
    let sentence = words.windows(2).any(|pair| word(pair[0]) && word(pair[1]));
    let titled = literal.split(|c: char| !c.is_alphabetic()).any(|w| {
        let mut letters = w.chars();
        letters.next().is_some_and(char::is_uppercase)
            && w.chars().count() > 2
            && letters.all(char::is_lowercase)
    });
    // Identifiers, paths and keys have no spaces but dots, underscores or slashes.
    let name = words.len() == 1 && literal.contains(['.', '_', '/']);
    // OpenGL and style sheet sources.
    let shader = literal.contains("void main")
        || literal.starts_with("#version")
        || literal.starts_with('.');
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
        } else if name != "tests.rs"
            && !NOT_UI.contains(&name.as_str())
            && extensions.iter().any(|e| name.ends_with(e))
        {
            out.push(path);
        }
    }
}

/// Where UI text could be written, with the extensions of the code there.
type Scope = (&'static [&'static str], &'static [&'static str]);
const ENGINE: Scope = (&["crates/engine/src/description/choices.rs"], &[".rs"]);
const MACOS: Scope = (&["gui/SwiftUI"], &[".swift"]);
const SHARED: Scope = (&["gui/shared/src"], &[".rs"]);
const LINUX: Scope = (&["gui/GTK4/src"], &[".rs"]);
const WINDOWS: Scope = (&["gui/WinUI3/src"], &[".rs", ".xaml"]);

fn allowed() -> BTreeSet<&'static str> {
    include_str!("allowed.txt")
        .lines()
        .filter(|l| !l.starts_with('#'))
        .collect()
}

/// The texts of a scope that may not stay in code, and the lines of
/// `allowed.txt` its literals match.
fn scan((paths, extensions): Scope) -> (Vec<String>, BTreeSet<&'static str>) {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let allowed = allowed();
    let (mut found, mut matched) = (Vec::new(), BTreeSet::new());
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
        let literals = if name.ends_with(".xaml") {
            lexer::markup(&source)
        } else {
            lexer::code(&source, name.ends_with(".swift"))
        };
        for literal in literals {
            let line = lines[literal.line - 1];
            // An entry of allowed.txt holds everywhere, or in one file: `file|literal`.
            let file_name = file.file_name().unwrap().to_string_lossy();
            // Code also builds a name from a part of it, such as `{key}Path`.
            let part = literal.text.trim();
            let id = name.starts_with("gui/WinUI3")
                && !literal.markup
                && !part.contains(' ')
                && ids
                    .iter()
                    .any(|id| id.starts_with(part) || id.ends_with(part));
            let scoped = format!("{file_name}|{}", literal.text);
            let entries =
                [literal.text.as_str(), scoped.as_str()].map(|entry| allowed.get(entry).copied());
            matched.extend(entries.iter().flatten());
            if id || entries.iter().any(Option::is_some) || LOGS.iter().any(|l| line.contains(l)) {
                continue;
            }
            let shown = SHOWN
                .iter()
                .any(|call| literal.before.trim_end().ends_with(call))
                && literal.text.chars().filter(|c| c.is_alphabetic()).count() > 1;
            if literal.markup || shown || reads_as_text(&literal.text) {
                found.push(format!("{name}:{}: {:?}", literal.line, literal.text));
            }
        }
    }
    (found, matched)
}

fn check(scope: Scope) {
    let found = scan(scope).0;
    assert!(
        found.is_empty(),
        "{} texts outside gui/strings:\n{}",
        found.len(),
        found.join("\n")
    );
}

#[test]
fn engine_messages() {
    check(ENGINE);
}

#[test]
fn macos_app() {
    check(MACOS);
}

#[test]
fn shared_views() {
    check(SHARED);
}

#[test]
fn linux_app() {
    check(LINUX);
}

#[test]
fn windows_app() {
    check(WINDOWS);
}

/// A line that matches nothing would later let a text through.
#[test]
fn every_allowed_line_is_in_the_code() {
    let mut dead = allowed();
    dead.remove("");
    for scope in [ENGINE, MACOS, SHARED, LINUX, WINDOWS] {
        for line in scan(scope).1 {
            dead.remove(line);
        }
    }
    assert!(
        dead.is_empty(),
        "{} lines of allowed.txt match nothing:\n{}",
        dead.len(),
        dead.into_iter().collect::<Vec<_>>().join("\n")
    );
}

/// `menu.open_scene` as the accessors of Swift, Rust and the engine name it.
fn accessors(key: &str) -> [String; 3] {
    let words: Vec<&str> = key.split(['.', '_']).collect();
    let capital = |w: &&str| w[..1].to_ascii_uppercase() + &w[1..];
    let camel = words[0].to_string() + &words[1..].iter().map(capital).collect::<String>();
    let variant = words[1..].iter().map(capital).collect::<String>();
    [
        format!("L.{camel}"),
        format!("s::{}", key.replace('.', "_")),
        format!("Message::{variant}"),
    ]
}

#[test]
fn every_key_is_used() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut sources = Vec::new();
    for path in [
        "gui/SwiftUI",
        "gui/shared/src",
        "gui/mac/src",
        "gui/GTK4/src",
        "gui/WinUI3/src",
        "crates/engine/src",
    ] {
        files(&root.join(path), &[".swift", ".rs", ".xaml"], &mut sources);
    }
    let all: String = sources
        .iter()
        .map(|f| std::fs::read_to_string(f).unwrap())
        .collect();
    // Whether `name` appears as a whole word.
    let used = |name: &str| {
        all.match_indices(name).any(|(at, _)| {
            !all[at + name.len()..].starts_with(|c: char| c.is_alphanumeric() || c == '_')
        })
    };
    let table = std::fs::read_to_string(root.join("gui/strings/en.toml")).unwrap();
    let mut section = "";
    let mut unused = Vec::new();
    for line in table.lines() {
        if let Some(name) = line.strip_prefix('[') {
            section = name.trim_end_matches(']');
        } else if let Some((name, _)) = line.split_once(" = ") {
            let key = format!("{section}.{name}");
            let [swift, rust, engine] = accessors(&key);
            let markup = format!("$({key})");
            let engine = key.starts_with("engine.").then_some(engine);
            let term = key.strip_prefix("term.").map(|t| {
                format!(
                    "Term::{}",
                    accessors(&format!("x.{t}"))[2].trim_start_matches("Message::")
                )
            });
            let names = [Some(swift), Some(rust), engine, term];
            if !all.contains(&markup) && !names.iter().flatten().any(|n| used(n)) {
                unused.push(key);
            }
        }
    }
    assert!(
        unused.is_empty(),
        "{} keys nobody uses:\n{}",
        unused.len(),
        unused.join("\n")
    );
}

#[test]
fn markup_names_keys_of_the_table() {
    let gui = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../gui");
    let table = sweepersim_strings::Table::load(&gui.join("strings")).unwrap();
    for file in XAML {
        let markup = std::fs::read_to_string(gui.join("WinUI3/src").join(file)).unwrap();
        table.check_references(file, &markup).unwrap();
    }
}
