// SPDX-License-Identifier: Apache-2.0
//! The demo against the real server. It needs `sweepersim` (built with the
//! `mcp` feature) and this example's library in one target directory, so it is
//! ignored by a plain `cargo test`:
//!
//! ```sh
//! cargo build --release -p sweepersim-engine --bin sweepersim
//! cargo build --release --manifest-path examples/sweep/Cargo.toml --target-dir target
//! cargo test --release --manifest-path examples/sweep/Cargo.toml --target-dir target -- --ignored
//! ```
use serde_json::{json, Value};
use std::path::Path;
use sweep_client::sim::{Session, Setup};
use sweep_client::Paths;
use sweepersim_firmware::recording::Recording;

fn paths(test: &str) -> Paths {
    let mut paths = Paths::beside(Path::new(env!("CARGO_BIN_EXE_sweep-client")).parent().unwrap());
    paths.workspace = paths.workspace.join(test);
    paths
}

#[test]
#[ignore = "needs the sweepersim server built into the same target directory"]
fn it_cleans_returns_and_charges_and_the_recording_replays() {
    let paths = paths("clean");
    let mut server = paths.server().unwrap();
    let mut setup = Setup::scene("dock_room");
    setup.record = Some(("out/start.rec".into(), 5_000));
    let mut s = Session::create(&mut server, &setup).unwrap();
    s.press("start").unwrap();
    s.run(40_000).unwrap();
    s.press("dock").unwrap();
    assert!(s.run_until_charging(150_000).unwrap(), "{:?}", s.console("ev "));
    let m = s.metrics().unwrap();
    assert!(m["battery"]["docked"] == true && m["coverage"]["fraction"].as_f64().unwrap() > 0.03, "{m}");
    assert_eq!(m["cliff_events"], 0);
    s.close().unwrap();
    drop(server);
    // the same build must answer the recorded inputs bit for bit
    let recording = Recording::open(paths.workspace.join("out/start.rec")).unwrap();
    // SAFETY: the table is a static of this program.
    let table = unsafe { &*sweep_s50::sweepersim_firmware() };
    let libraries = vec![Some(table); recording.processors().len()];
    // SAFETY: as above.
    let replay = unsafe { recording.replay(&libraries) }.unwrap();
    assert_eq!(replay.difference, None);
    assert!(replay.compared > 9000, "{}", replay.compared);
}

#[test]
#[ignore = "needs the sweepersim server built into the same target directory"]
fn a_lost_link_and_a_halted_processor_stop_the_robot() {
    let mut server = paths("faults").server().unwrap();
    let mut s = Session::create(&mut server, &Setup::scene("bathroom")).unwrap();
    s.press("start").unwrap();
    s.run(8_000).unwrap();
    assert!(!s.stays_put(1_000).unwrap(), "not driving before the fault");

    s.fault("link_silence", "link_both", Some(4_000), Value::Null).unwrap();
    s.run(1_000).unwrap();
    assert!(s.stays_put(2_000).unwrap(), "moving without a link");
    assert!(!s.console("link_lost").unwrap().is_empty());
    s.run(3_000).unwrap();
    assert!(!s.stays_put(2_000).unwrap(), "did not go on with the link back");

    for half in ["mcu", "ap"] {
        s.fault("processor_halt", half, Some(3_000), Value::Null).unwrap();
        s.run(500).unwrap();
        assert!(s.stays_put(2_000).unwrap(), "moving with the {half} halted");
        s.run(3_000).unwrap();
    }
    s.close().unwrap();
}

/// A drop the robot has met goes on its map, so it does not keep driving back.
#[test]
#[ignore = "needs the sweepersim server built into the same target directory"]
fn a_drop_is_not_met_again_and_again_and_the_map_arrives() {
    let paths = paths("drops");
    let mut server = paths.server().unwrap();
    // 4 x 3 m with a step down along a part of the upper wall.
    let scene = json!({"width_m": 4, "height_m": 3, "start_pose": [0.8, 1.2, 0], "drop": [0.3, 2.6, 1.6, 2.6]});
    server.tool("scene_register", json!({"id": "step", "scene": scene})).unwrap();
    let mut s = Session::create(&mut server, &Setup::scene("step")).unwrap();
    s.press("start").unwrap();
    s.run(600_000).unwrap();
    let cliffs = s.metrics().unwrap()["cliff_events"].as_u64().unwrap();
    assert!((1..20).contains(&cliffs), "{cliffs} cliff events");
    s.picture("map", "out/map.png").unwrap();
    s.close().unwrap();
}

/// A robot that stands backed onto its station: off it forwards, and from
/// close by round and back onto it, rear first.
#[test]
#[ignore = "needs the sweepersim server built into the same target directory"]
fn a_robot_with_its_contacts_at_the_rear_backs_onto_its_station() {
    let mut server = paths("back-in").server().unwrap();
    let setup = Setup { one_processor_model: Some("switchbot_k10_plus"), ..Setup::scene("dock_room") };
    let mut s = Session::create(&mut server, &setup).unwrap();
    s.press("start").unwrap();
    s.run(8_000).unwrap();
    s.press("dock").unwrap();
    assert!(s.run_until_charging(120_000).unwrap(), "{:?}", s.console("ev "));
    assert!(s.console("dock_miss").unwrap().is_empty(), "{:?}", s.console("ev "));
    assert!(s.metrics().unwrap()["battery"]["docked"] == true);
    s.close().unwrap();
}
