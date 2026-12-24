// SPDX-License-Identifier: Apache-2.0
//! What an app does with a robot, through the five C functions of
//! `src/abi/session.h`.
extern crate sweepersim_engine;
#[path = "common/c_session.rs"]
mod c_session;
#[path = "common/files.rs"]
mod files;

use c_session::{catalog, Session};
use files::Scratch;
use serde_json::{json, Value};
use std::{fs, path::Path};

/// A configuration of `robot` with `choice`'s processors filled by files that
/// exist: opening validates them and reads none.
fn config(temp: &Scratch, robot: &str, choice: &Value) -> Value {
    let file = |name: &str| {
        let path = temp.0.join(name);
        fs::write(&path, b"x").unwrap();
        path.to_string_lossy().into_owned()
    };
    let linux = |slot: &Value| slot["linux"] == json!(true);
    let entry = catalog().into_iter().find(|r| r["name"] == robot).unwrap();
    let slots: serde_json::Map<String, Value> = choice
        .as_object()
        .unwrap()
        .iter()
        .map(|(slot, kind)| {
            let processor = entry["processors"].as_array().unwrap().iter().find(|p| p["slot"] == *slot);
            let filled = match kind.as_str().unwrap() {
                "firmware_library" => json!({"firmware_library": file("firmware")}),
                "register_library" => json!({"register_library": file("registers")}),
                _ if processor.is_some_and(linux) => {
                    fs::create_dir_all(temp.0.join("boot")).unwrap();
                    json!({"boot_directory": temp.0.join("boot")})
                }
                _ => json!({"image": file("image")}),
            };
            (slot.clone(), filled)
        })
        .collect();
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/room.json");
    json!({"robot": robot, "scene": scene, "slots": slots,
        "host": {"unicorn_library": file("unicorn"), "shim_dir": temp.0, "unicorn_worker": file("worker")}})
}

#[test]
fn every_choice_opens_with_its_own_robot() {
    let robots: Vec<(String, Vec<Value>)> = catalog()
        .iter()
        .map(|r| (r["name"].as_str().unwrap().into(), r["choices"].as_array().unwrap().clone()))
        .collect();
    let mut opened = 0;
    for (i, (robot, choices)) in robots.iter().enumerate() {
        // The only test of this program, so nothing else reads the variable.
        std::env::set_var("SWEEPERSIM_ROBOT", &robots[(i + 1) % robots.len()].0);
        for choice in choices {
            let temp = Scratch::new();
            let mut session = Session::open(&config(&temp, robot, choice))
                .unwrap_or_else(|why| panic!("{robot} with {choice}: {why}"));
            let info = session.command(&json!("info")).unwrap();
            assert_eq!(info["robot"], *robot, "{choice}");
            assert_eq!(info["state"], "created", "{robot} with {choice}");
            opened += 1;
        }
    }
    assert!(opened > robots.len(), "{opened} sets opened");
}
