// SPDX-License-Identifier: Apache-2.0
//! Turns `robots/registry.tsv` and the descriptions it names into Rust.

use std::{env, fmt::Write, fs, path::PathBuf};

fn main() {
    let robots = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap()).join("../../robots");
    let list = robots.join("registry.tsv");
    println!("cargo:rerun-if-changed={}", list.display());
    let text = fs::read_to_string(&list).expect("robots/registry.tsv");
    let (mut entries, mut names, mut max_id) = (String::new(), Vec::new(), 0);
    for line in text
        .lines()
        .filter(|l| !l.is_empty() && !l.starts_with('#'))
    {
        let fields: Vec<&str> = line.split('\t').collect();
        let [id, dir, short, title, app_title] = fields[..] else {
            panic!("robots/registry.tsv: five tab-separated fields, not {line:?}");
        };
        let id: u32 = id.parse().expect("robots/registry.tsv: the id is a number");
        let file = robots.join(dir).join("robot.sdf");
        println!("cargo:rerun-if-changed={}", file.display());
        let sdf = fs::read_to_string(&file).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
        let name = sdf
            .split_once("<model name=\"")
            .and_then(|(_, rest)| rest.split_once('"'))
            .unwrap_or_else(|| panic!("{}: no model name", file.display()))
            .0;
        let side_brushes = if sdf.contains("<sim:side_brushes") {
            2
        } else {
            1
        };
        let turret = sdf.contains("name=\"turret\"");
        max_id = max_id.max(id);
        writeln!(
            entries,
            "Entry {{ id: {id}, dir: {dir:?}, name: {name:?}, title: {title:?}, app_title: {app_title:?}, \
             sdf: include_str!({file:?}), side_brushes: {side_brushes}, turret: {turret}, \
             resource_uri: {uri:?}, resource_name: {resource:?} }},",
            file = file.display().to_string(),
            uri = format!("sweepersim://robot/{name}.sdf"),
            resource = format!("{short} model"),
        )
        .unwrap();
        names.push(name.to_owned());
    }
    let (last, rest) = names
        .split_last()
        .expect("robots/registry.tsv names no robot");
    let id_list = if rest.is_empty() {
        last.clone()
    } else {
        format!("{} or {last}", rest.join(", "))
    };
    let out = format!(
        "/// Every built-in robot, the default first.\n\
         pub const ROBOTS: [Entry; {count}] = [\n{entries}];\n\
         /// The highest id in [`ROBOTS`].\n\
         pub const MAX_ID: u32 = {max_id};\n\
         /// The built-in model names as a phrase, for help texts.\n\
         #[macro_export]\n\
         macro_rules! id_list {{\n    () => {{\n        {id_list:?}\n    }};\n}}\n",
        count = names.len(),
    );
    fs::write(
        PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("robots.rs"),
        out,
    )
    .unwrap();
}
