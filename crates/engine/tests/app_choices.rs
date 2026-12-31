// SPDX-License-Identifier: Apache-2.0
//! Every choice an app offers for every robot opens a session with that robot.
//! The only test of its program: it sets the process's environment.
extern crate sweepersim_engine;
#[path = "common/c_session.rs"]
mod c_session;
#[path = "common/files.rs"]
mod files;

use c_session::{catalog, Session};
use files::Scratch;
use serde_json::{json, Map, Value};
use std::{fs, path::Path};

/// Files that exist: opening validates them and reads none.
fn file(temp: &Scratch, name: &str) -> String {
    let path = temp.0.join(name);
    fs::write(&path, b"x").unwrap();
    path.to_string_lossy().into_owned()
}

/// The ways the app fills a slot of `kind`: an image of a processor that boots
/// Linux comes in each of its forms, another as the maker's or the user's own.
fn fillings(temp: &Scratch, processor: Option<&Value>, kind: &str) -> Vec<Value> {
    if kind != "image" {
        return vec![json!({kind: file(temp, kind)})];
    }
    let forms: Vec<&str> = processor
        .filter(|p| p["linux"] == json!(true))
        .map(|p| {
            p["images"]
                .as_array()
                .unwrap()
                .iter()
                .map(|form| form["files"][0].as_str().unwrap())
                .collect()
        })
        .unwrap_or_default();
    if forms.is_empty() {
        return vec![
            json!({"vendor_image": file(temp, "image")}),
            json!({"image": file(temp, "image")}),
        ];
    }
    forms
        .iter()
        .map(|&form| match form {
            "boot_directory" => {
                fs::create_dir_all(temp.0.join("boot")).unwrap();
                json!({"boot_directory": temp.0.join("boot")})
            }
            form => json!({form: file(temp, form)}),
        })
        .collect()
}

/// Every configuration the app writes for `choice` of `robot`, but for the
/// descriptor it records into.
fn configurations(temp: &Scratch, robot: &Value, choice: &Value) -> Vec<Value> {
    let processors = robot["processors"].as_array().unwrap();
    let chosen = choice.as_object().unwrap();
    let mut sets = vec![Map::new()];
    for (slot, kind) in chosen {
        let processor = processors.iter().find(|p| p["slot"] == *slot);
        let ways = fillings(temp, processor, kind.as_str().unwrap());
        sets = sets
            .iter()
            .flat_map(|set| {
                ways.iter().map(move |way| {
                    let mut set = set.clone();
                    set.insert(slot.clone(), way.clone());
                    set
                })
            })
            .collect();
    }
    let firmware = chosen.values().all(|kind| kind == "firmware_library");
    // The navigating processor left out: the MCU alone.
    let bench = !chosen.contains_key("all")
        && processors
            .iter()
            .any(|p| p["role"] != "motion" && !chosen.contains_key(p["slot"].as_str().unwrap()));
    let host = match firmware || bench {
        true => json!({}),
        false => json!({"unicorn_library": file(temp, "unicorn"), "shim_dir": temp.0}),
    };
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
    sets.into_iter()
        .map(|slots| {
            let mut config = json!({"robot": robot["name"], "scene": scene, "slots": slots,
                "pace": 1, "map_saving": false, "host": host});
            if bench {
                config["signal_interval_ms"] = json!(20);
            }
            config
        })
        .collect()
}

#[test]
fn every_choice_opens_with_its_own_robot() {
    let robots = catalog();
    let names: Vec<&str> = robots.iter().map(|r| r["name"].as_str().unwrap()).collect();
    // Only the K10+ has a radio link, and takes the phone app's commands.
    for robot in &robots {
        let commands = match robot["name"].as_str() {
            Some("switchbot_k10_plus") => {
                json!([{"id": "clean", "title": "command.clean"}, {"id": "dock", "title": "command.dock"}])
            }
            _ => json!([]),
        };
        assert_eq!(robot["commands"], commands, "{}", robot["name"]);
    }
    let temp = Scratch::new();
    // The app names no worker: the engine finds the one it was installed with.
    std::env::set_var("SWEEPERSIM_UNICORN_WORKER", file(&temp, "worker"));
    let mut opened = 0;
    for (i, robot) in robots.iter().enumerate() {
        std::env::set_var("SWEEPERSIM_ROBOT", names[(i + 1) % names.len()]);
        for choice in robot["choices"].as_array().unwrap() {
            let temp = Scratch::new();
            for mut config in configurations(&temp, robot, choice) {
                // A run that is not on the bench is recorded.
                #[cfg(unix)]
                let recording = fs::File::create(temp.0.join("run.tlm")).unwrap();
                #[cfg(unix)]
                if config["signal_interval_ms"].is_null() {
                    config["record_descriptor"] =
                        json!(std::os::fd::AsRawFd::as_raw_fd(&recording));
                }
                let mut session =
                    Session::open(&config).unwrap_or_else(|why| panic!("{config}: {why}"));
                let info = session.command(&json!("info")).unwrap();
                assert_eq!(info["robot"], names[i], "{config}");
                assert_eq!(info["state"], "created", "{config}");
                session
                    .command(&json!({"pace": 1.0}))
                    .unwrap_or_else(|why| panic!("{config}: {why}"));
                opened += 1;
            }
        }
    }
    assert!(opened > robots.len(), "{opened} sets opened");
}
