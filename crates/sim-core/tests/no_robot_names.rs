// SPDX-License-Identifier: Apache-2.0
//! Nothing is decided by which robot it is: product code does not write a
//! robot's name or the start of one, compare a profile number or the robot's
//! name with a value, or take a robot by its place in the list. What a robot
//! can do comes from its description.

use std::{fs, path::Path};

/// The one place that names the default robot: the first of the list, for a
/// caller that names none.
const ALLOWED: (&str, &str) = ("robot/selection.rs", "BUILT_IN_IDS[0]");

fn decides(line: &str) -> bool {
    // A whole name anywhere; the start of one where the line compares.
    let compares = ["==", "!=", "starts_with", "hasPrefix", "contains"].iter().any(|what| line.contains(what));
    let literal_name = line.split('"').skip(1).step_by(2).any(|literal| {
        literal.len() >= 5
            && sweepersim_robots::ROBOTS.iter().any(|r| r.name == literal || compares && r.name.starts_with(literal))
    });
    let by_place = ["ROBOTS[", "ROBOTS.first()", "BUILT_IN_IDS[", "builtin_model_ids()["]
        .iter()
        .any(|list| {
            line.split_once(list)
                .is_some_and(|(_, rest)| list.ends_with(')') || rest.starts_with(|c: char| c.is_ascii_digit()))
        });
    let compared = ["profile", "robot.name", "model.name"].iter().any(|what| {
        line.split(what).skip(1).any(|rest| {
            let rest = rest.trim_start();
            let value = rest.strip_prefix("==").or_else(|| rest.strip_prefix("!="));
            value.is_some_and(|v| v.trim_start().starts_with(|c: char| c == '"' || c.is_ascii_digit()))
                || rest.starts_with(".starts_with(\"")
        })
    });
    literal_name || by_place || compared
}

/// The lines of `text` that decide by a robot, with their numbers. Inline test
/// modules are left out.
fn found_in(text: &str) -> Vec<(usize, String)> {
    let mut found = Vec::new();
    let mut lines = text.lines().enumerate().peekable();
    while let Some((number, line)) = lines.next() {
        let code = line.trim_start();
        if code == "#[cfg(test)]" {
            let inline = lines.peek().is_some_and(|(_, next)| {
                next.trim_start().starts_with("mod ") && next.ends_with('{')
            });
            if inline {
                let end = format!("{}}}", &line[..line.len() - code.len()]);
                lines.by_ref().find(|(_, inner)| *inner == end);
            }
        } else if !code.starts_with("//") && decides(line) {
            found.push((number + 1, code.to_owned()));
        }
    }
    found
}

fn visit(dir: &Path, found: &mut Vec<String>) {
    for entry in fs::read_dir(dir).unwrap() {
        let path = entry.unwrap().path();
        let name = path.file_name().unwrap().to_string_lossy().into_owned();
        if path.is_dir() {
            if !name.ends_with("tests") && name != "Tests" && name != "target" {
                visit(&path, found);
            }
        } else if [".rs", ".swift", ".cs"].iter().any(|kind| name.ends_with(kind)) && !name.ends_with("tests.rs") {
            let file = path.to_string_lossy().replace('\\', "/");
            for (number, code) in found_in(&fs::read_to_string(&path).unwrap()) {
                if !(file.ends_with(ALLOWED.0) && code.contains(ALLOWED.1)) {
                    found.push(format!("{file}:{number}: {code}"));
                }
            }
        }
    }
}

#[test]
fn product_code_decides_by_no_robot() {
    let crates = Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let mut found = Vec::new();
    for entry in fs::read_dir(&crates).unwrap() {
        let source = entry.unwrap().path().join("src");
        if source.is_dir() {
            visit(&source, &mut found);
        }
    }
    visit(&crates.join("../gui"), &mut found);
    assert!(found.is_empty(), "decided by which robot it is:\n{}", found.join("\n"));
}

#[test]
fn the_check_reads_past_a_test_module_and_knows_the_ways_back() {
    for line in [
        r#"if robot.name == "roborock_s50" {"#,
        r#"name.starts_with("roborock")"#,
        "if facts.profile == 1 {",
        "if f.profile == sweepersim_robots::ROBOTS[0].id {",
        r#"if robot.name != "mine" {"#,
    ] {
        let file = format!("#[cfg(test)]\nmod tests;\n#[cfg(test)]\nmod inline {{\n    fn t() {{}}\n}}\n{line}\n");
        assert_eq!(found_in(&file), [(7, line.to_owned())], "{line}");
    }
    let harmless = r#"if link.name == "lds_cap" { open("robot-s50"); ROBOTS.len(); }"#;
    let harmless = format!("{harmless}\nSCNText(string: \"roborock\", extrusionDepth: 0.1)");
    assert_eq!(found_in(&harmless), []);
}
