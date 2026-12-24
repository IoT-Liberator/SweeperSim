// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::{
    library_runner::engine::{Graph, SceneSpec},
    session::{SceneConfig, SceneState, StartPose},
};

/// The S6 Pure, opened by its board, with one test library as the whole robot.
#[test]
fn a_robot_is_opened_by_its_board() {
    let robot = std::sync::Arc::new(crate::robot::resolve_value("roborock_s6_pure").unwrap().robot);
    let library = crate::library_runner::firmware::test_library("set_once");
    let graph = Graph::of(robot, &[("all".to_string(), library.clone())]).unwrap();
    let wall = "#".repeat(80);
    let grid = wall.clone() + &format!("#{}#", ".".repeat(78)).repeat(58) + &wall;
    let scene = SceneSpec::parse(&format!("lidar 80 60 0.05 2 1.5 0 {grid}")).unwrap();
    let config = SceneConfig { asset: "unused".into(), start: StartPose::Dock };
    let scene_state = std::sync::Arc::new(SceneState { revision: 0, config, objects: Vec::new() });
    let setup = Setup { graph, scene, sample_ms: 10, scene_state, battery_soc: None, trace: false, observer: None };
    let mut opened = open(setup).unwrap();
    std::fs::remove_file(library).unwrap();
    let mut events = Events::new();
    while opened.now() < 20 * crate::tick::PER_MS {
        opened.advance(&mut events).unwrap();
    }
    assert_eq!(opened.step(), crate::tick::PER_MS);
    assert!(opened.observable() && !events.is_empty());
    let sensors: Vec<String> = opened.observation().sensors.iter().map(|s| s.sensor.0.clone()).collect();
    assert!(sensors.contains(&"wheel.left.pulses".into()), "{sensors:?}");
}
