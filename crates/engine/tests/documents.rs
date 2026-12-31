// SPDX-License-Identifier: Apache-2.0
//! Every page of the repository is whole: it starts with its heading, its
//! resource addresses are addresses and it says no sentence twice.

use std::{
    collections::HashSet,
    fs,
    path::{Path, PathBuf},
};

fn pages(dir: &Path, out: &mut Vec<PathBuf>) {
    for entry in fs::read_dir(dir).unwrap() {
        let path = entry.unwrap().path();
        let name = path.file_name().unwrap().to_string_lossy().into_owned();
        if path.is_dir() {
            if !["target", "dist"].contains(&name.as_str()) && !name.starts_with('.') {
                pages(&path, out);
            }
        } else if name.ends_with(".md") {
            out.push(path);
        }
    }
}

/// The text outside code blocks.
fn prose(page: &str) -> String {
    let mut fenced = false;
    page.lines()
        .filter(|line| {
            let fence = line.trim_start().starts_with("```");
            fenced ^= fence;
            !fence && !fenced
        })
        .collect::<Vec<_>>()
        .join("\n")
}

/// The sentences of a page long enough to be no coincidence; a paragraph, a
/// list item and a table cell each end one.
fn sentences(page: &str) -> Vec<String> {
    let text = prose(page)
        .replace("\n\n", "|")
        .replace("\n- ", "|")
        .replace('\n', " ");
    text.replace(". ", ".|")
        .split('|')
        .map(|sentence| sentence.split_whitespace().collect::<Vec<_>>().join(" "))
        .filter(|sentence| sentence.len() >= 40 && sentence.ends_with('.'))
        .collect()
}

fn broken(page: &str) -> Vec<String> {
    let mut found = Vec::new();
    let first = page
        .lines()
        .find(|line| !line.starts_with("<!--"))
        .unwrap_or_default();
    // A page may open with its banner.
    if !(first.starts_with("# ") || first.starts_with("![")) {
        found.push(format!("starts with no heading: {first}"));
    }
    // What stands between backticks is at every second place.
    for quoted in prose(page).split('`').skip(1).step_by(2) {
        let address = quoted
            .strip_prefix("sweepersim:")
            .map(|rest| rest.strip_prefix("//"));
        let whole = |rest: &str| {
            rest.chars()
                .all(|c| c.is_ascii_alphanumeric() || "_./-<>".contains(c))
        };
        if address.is_some_and(|rest| !rest.is_some_and(whole)) {
            found.push(format!("broken address: {quoted}"));
        }
    }
    let mut seen = HashSet::new();
    for sentence in sentences(page) {
        if !seen.insert(sentence.clone()) {
            found.push(format!("says twice: {sentence}"));
        }
    }
    found
}

#[test]
fn every_page_is_whole() {
    let root = fs::canonicalize(Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")).unwrap();
    let mut all = Vec::new();
    pages(&root, &mut all);
    let found: Vec<String> = all
        .iter()
        .flat_map(|path| {
            let name = path.strip_prefix(&root).unwrap().display().to_string();
            broken(&fs::read_to_string(path).unwrap())
                .into_iter()
                .map(move |what| format!("{name}: {what}"))
        })
        .collect();
    assert!(all.len() > 10 && found.is_empty(), "{found:#?}");
}
