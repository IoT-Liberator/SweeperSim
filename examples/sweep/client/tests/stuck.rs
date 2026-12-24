// SPDX-License-Identifier: Apache-2.0
//! A robot shut in: a fence of thin posts divides a room, the lidar sees the
//! floor beyond and the body does not fit between them. Needs what the other
//! end-to-end tests need.
use serde_json::{json, Value};
use std::path::Path;
use std::process::Command;
use sweep_client::Paths;

/// 3.5 m x 2 m between walls, in cells of 5 cm, the posts 1.5 m from the left
/// with 20 cm between them.
fn fenced_room() -> String {
    let (width, height, fence) = (72, 42, 31);
    let mut grid = String::new();
    for row in 0..height {
        for column in 0..width {
            let wall = row == 0 || row == height - 1 || column == 0 || column == width - 1;
            let post = column == fence && row % 5 == 0;
            grid.push(if wall || post { '#' } else { '.' });
        }
    }
    json!({"width": width, "height": height, "cell": 0.05, "grid": grid}).to_string()
}

#[test]
#[ignore = "needs the sweepersim server built into the same target directory"]
fn a_robot_shut_off_from_the_floor_it_sees_says_stuck_and_comes_to_rest() {
    let paths = Paths::beside(Path::new(env!("CARGO_BIN_EXE_sweep-client")).parent().unwrap());
    let folder = paths.workspace.join("stuck");
    std::fs::create_dir_all(&folder).unwrap();
    let (scene, output) = (folder.join("fenced.json"), folder.join("run.ndjson"));
    std::fs::write(&scene, fenced_room()).unwrap();
    let library = format!("library:{}", paths.library.display());

    let ran = Command::new(&paths.sweepersim)
        .args(["run", "--for", "600s", "--press-start-at", "1s", "--link", "baud=115200", "--start", "0.7,1.0,0"])
        .arg("--scene")
        .arg(&scene)
        .args(["--processor", &format!("ap={library}"), "--processor", &format!("mcu={library}")])
        .arg("--output")
        .arg(&output)
        .status()
        .unwrap();
    assert!(ran.success(), "{ran}");

    let (mut said, mut places) = (Vec::new(), Vec::new());
    for line in std::fs::read_to_string(&output).unwrap().lines() {
        let record: Value = serde_json::from_str(line).unwrap();
        match record["type"].as_str() {
            Some("console") => {
                let text = record["text"].as_str().unwrap();
                if !text.starts_with('@') {
                    said.push(text.to_string());
                }
            }
            Some("truth") => {
                let pose = &record["truth"]["pose"];
                places.push((pose["x"].as_f64().unwrap(), pose["y"].as_f64().unwrap()));
            }
            _ => {}
        }
    }
    let times = |what: &str| said.iter().filter(|line| line.split(' ').any(|word| word == what)).count();
    assert!(times("stuck") > 0 && times("cleaning_done") == 0, "{said:#?}");
    assert!(times("home_unreachable") <= 3, "{said:#?}");
    // at rest for the last minute (a truth sample every 200 ms)
    let end = places[places.len() - 1];
    let strayed = places[places.len() - 300..].iter().map(|p| (p.0 - end.0).hypot(p.1 - end.1)).fold(0.0, f64::max);
    assert!(strayed < 0.01, "{strayed} m, {said:#?}");
}
