// SPDX-License-Identifier: Apache-2.0
//! Writes what the engine takes from the tree: its sentences, from the string
//! table of the apps, and the packaged scenes.
fn main() {
    let out = std::path::PathBuf::from(std::env::var_os("OUT_DIR").unwrap());
    std::fs::write(out.join("scenes.rs"), packaged_scenes()).unwrap();
    println!("cargo:rerun-if-changed=../../gui/strings");
    let table = sweepersim_strings::Table::load("../../gui/strings".as_ref())
        .unwrap_or_else(|e| panic!("{e}"));
    std::fs::write(out.join("messages.rs"), table.engine_rs()).unwrap();
}

/// `scenes/packaged.txt` and the scenes it names, as the items of
/// `PACKAGED_SCENES`.
fn packaged_scenes() -> String {
    let scenes =
        std::path::Path::new(&std::env::var_os("CARGO_MANIFEST_DIR").unwrap()).join("../../scenes");
    let read = |file: &std::path::Path| {
        println!("cargo:rerun-if-changed={}", file.display());
        std::fs::read_to_string(file).unwrap_or_else(|e| panic!("{}: {e}", file.display()))
    };
    let included =
        |file: &std::path::Path| format!("include_str!({:?})", file.display().to_string());
    let list = read(&scenes.join("packaged.txt"));
    let mut items = String::from("&[\n");
    for line in list
        .lines()
        .filter(|l| !l.is_empty() && !l.starts_with('#'))
    {
        let file = scenes.join(line);
        let scene: serde_json::Value = serde_json::from_str(&read(&file))
            .unwrap_or_else(|e| panic!("{}: {e}", file.display()));
        let name = scene["name"]
            .as_str()
            .unwrap_or_else(|| panic!("{}: a packaged scene has a name", file.display()));
        let id = file
            .file_stem()
            .and_then(|s| s.to_str())
            .expect("a scene file's name");
        let beside = |member: &str| match scene[member].as_str() {
            Some(named) => {
                let path = file.with_file_name(named);
                read(&path);
                format!("Some(({named:?}, {}))", included(&path))
            }
            None => "None".into(),
        };
        items += &format!(
            "PackagedScene {{ id: {id:?}, file: {line:?}, name: {name:?}, description: {:?}, json: {}, \
             mesh: {}, surface: {}, soft: {} }},\n",
            scene["description"].as_str().unwrap_or(name),
            included(&file),
            beside("mesh"),
            beside("surface"),
            beside("soft"),
        );
    }
    items + "]\n"
}
