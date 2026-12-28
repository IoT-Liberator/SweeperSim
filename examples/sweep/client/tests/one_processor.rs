// SPDX-License-Identifier: Apache-2.0
//! The whole-robot library of `targets/k10-plus` on a robot that is neither of
//! the two targets' own: one processor, no battery, charger or dock. It is the
//! engine's synthetic test robot, given the board the library is for and a
//! smaller body. Needs what the other end-to-end tests need.
use serde_json::Value;
use std::path::Path;
use std::process::Command;
use sweep_client::Paths;

#[test]
#[ignore = "needs the sweepersim server built into the same target directory"]
fn one_library_runs_a_one_processor_robot_from_its_description() {
    let checkout = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../..");
    let paths = Paths::beside(Path::new(env!("CARGO_BIN_EXE_sweep-client")).parent().unwrap());
    let folder = paths.workspace.join("one-processor");
    std::fs::create_dir_all(&folder).unwrap();
    let described =
        std::fs::read_to_string(checkout.join("crates/engine/tests/firmware_sessions/synthetic-direct-ap.sdf"))
            .unwrap()
            .replacen("<sim:processors", "<sim:board>k10_plus_mainboard</sim:board>\n    <sim:processors", 1)
            // and a small body: one that brushes the wall if the clearance is cut short
            .replacen("<radius>0.172</radius>", "<radius>0.1336</radius>", 1);
    let (robot, output) = (folder.join("robot.sdf"), folder.join("run.ndjson"));
    std::fs::write(&robot, described).unwrap();
    let library = paths.library.with_file_name(format!(
        "{}sweep_k10plus{}",
        std::env::consts::DLL_PREFIX,
        std::env::consts::DLL_SUFFIX
    ));

    let ran = Command::new(&paths.sweepersim)
        .args(["run", "--for", "60s", "--press-start-at", "1s", "--robot"])
        .arg(&robot)
        .arg("--scene")
        .arg(checkout.join("crates/engine/tests/fixtures/room.json"))
        .arg("--processor")
        .arg(format!("all=library:{}", library.display()))
        .arg("--output")
        .arg(&output)
        .status()
        .unwrap();
    assert!(ran.success(), "{ran}");

    let records = std::fs::read_to_string(&output).unwrap();
    let (mut said, mut places) = (Vec::new(), Vec::new());
    for record in records.lines().map(|line| serde_json::from_str::<Value>(line).unwrap()) {
        match record["type"].as_str() {
            Some("console") => said.push(record["text"].as_str().unwrap().to_string()),
            Some("truth") => {
                let pose = &record["truth"]["pose"];
                places.push((pose["x"].as_f64().unwrap(), pose["y"].as_f64().unwrap()));
            }
            _ => {}
        }
    }
    let driven: f64 = places.windows(2).map(|p| (p[1].0 - p[0].0).hypot(p[1].1 - p[0].1)).sum();
    assert!(said.iter().any(|line| line == "@phase wall_follow"), "{said:?}");
    assert!(driven > 3.0, "{driven} m");
}
