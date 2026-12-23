// SPDX-License-Identifier: Apache-2.0
//! Nothing is decided by a robot's name: product code of the engine, the
//! command line and MCP does not write one as a value. What a robot can do
//! comes from its description.

use std::{fs, path::Path};

fn visit(dir: &Path, found: &mut Vec<String>) {
    for entry in fs::read_dir(dir).unwrap() {
        let path = entry.unwrap().path();
        let name = path.file_name().unwrap().to_string_lossy().into_owned();
        if path.is_dir() {
            if !name.ends_with("tests") {
                visit(&path, found);
            }
        } else if name.ends_with(".rs") && !name.ends_with("tests.rs") {
            let text = fs::read_to_string(&path).unwrap();
            // A module's own tests stand at its end.
            let product = text.split("#[cfg(test)]\nmod ").next().unwrap();
            let file = path.to_string_lossy().replace('\\', "/");
            for (number, line) in product.lines().enumerate() {
                let code = line.trim_start();
                if !code.starts_with("//")
                    && sweepersim_robots::ROBOTS
                        .iter()
                        .any(|r| line.contains(&format!("\"{}\"", r.name)))
                {
                    found.push(format!("{file}:{}: {code}", number + 1));
                }
            }
        }
    }
}

#[test]
fn product_code_names_no_robot() {
    let crates = Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let mut found = Vec::new();
    for product in ["sim-core", "robots", "sweepersim-sil"] {
        visit(&crates.join(product).join("src"), &mut found);
    }
    assert!(found.is_empty(), "a robot's name in product code:\n{}", found.join("\n"));
}
