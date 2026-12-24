// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::{
    library_runner::engine::{Graph, SceneSpec},
    session::{SceneConfig, SceneState, StartPose},
};

/// Each model's description names its class; any other board gets the plain one.
#[test]
fn a_board_has_its_class() {
    for (name, board) in [
        ("roborock_s50", "s50_mainboard"),
        ("roborock_s6_pure", "s6_pure_mainboard"),
        ("xiaomi_mijia_g1_mjstg1", "g1_mainboard"),
    ] {
        let robot = crate::robot::resolve_value(name).unwrap().robot;
        assert_eq!(class_of(robot.board.as_deref()).board, board, "{name}");
    }
    for unknown in [Some("my_board"), None] {
        assert_eq!(class_of(unknown).board, "");
    }
}

/// `model` with one test library as the whole robot.
fn library_robot(model: &str) -> Box<dyn Robot> {
    let robot = std::sync::Arc::new(crate::robot::resolve_value(model).unwrap().robot);
    let library = crate::library_runner::firmware::test_library("set_once");
    let graph = Graph::of(robot, &[("all".to_string(), library.clone())]).unwrap();
    let wall = "#".repeat(80);
    let grid = wall.clone() + &format!("#{}#", ".".repeat(78)).repeat(58) + &wall;
    let scene = SceneSpec::parse(&format!("lidar 80 60 0.05 2 1.5 0 {grid}")).unwrap();
    let config = SceneConfig { asset: "unused".into(), start: StartPose::Dock };
    let scene_state = std::sync::Arc::new(SceneState { revision: 0, config, objects: Vec::new() });
    let setup = Setup { processors: Processors::Libraries(graph), scene, end: None, sample_ms: 10, scene_state, battery_soc: None, trace: false, observer: None };
    let class = class_of(setup.robot().board.as_deref());
    let opened = (class.open)(setup).unwrap();
    std::fs::remove_file(library).unwrap();
    opened
}

#[test]
fn a_library_robot_runs_alone() {
    let mut opened = library_robot("roborock_s6_pure");
    let mut happened = Vec::new();
    let mut shown = false;
    for ms in 1..=20 {
        let advanced = opened.advance(u64::MAX, &mut happened).unwrap();
        assert_eq!(advanced.now, ms * crate::tick::PER_MS);
        shown |= advanced.show;
    }
    assert_eq!(opened.step(), crate::tick::PER_MS);
    assert!(shown && !happened.is_empty());
    let sensors: Vec<String> = opened.observe().observation.sensors.iter().map(|s| s.sensor.0.clone()).collect();
    assert!(sensors.contains(&"wheel.left.pulses".into()), "{sensors:?}");
}

/// A library robot publishes no floor code or motor current that its
/// description does not give it; the S50, whose board is wired, has both.
#[test]
fn an_undescribed_sensor_is_absent() {
    let undescribed = |name: &str| {
        (name.starts_with("cliff_") && (name.ends_with(".code") || name.ends_with(".adc"))) || name.ends_with(".current")
    };
    for (model, has_them) in [("roborock_s50", true), ("roborock_s6_pure", false)] {
        let mut robot = library_robot(model);
        robot.advance(u64::MAX, &mut Vec::new()).unwrap();
        let seen = robot.observe();
        let names = seen.signals.iter().map(|(n, _)| n.clone()).chain(seen.observation.sensors.iter().map(|s| s.sensor.0.clone()));
        let found: Vec<String> = names.filter(|n| undescribed(n)).collect();
        assert_eq!(!found.is_empty(), has_them, "{model}: {found:?}");
    }
}
