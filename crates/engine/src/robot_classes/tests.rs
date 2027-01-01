// SPDX-License-Identifier: Apache-2.0
use super::BoardRun;
use super::*;
use crate::{
    description::ImageKind,
    library_runner::engine::LibrarySet,
    scene::command::SceneSpec,
    session::{ImageArtifacts, Pace, SceneConfig, SceneState, SlotId, SlotImage, StartPose},
};

/// Each model's description names its class; any other board gets the plain one.
#[test]
fn a_board_has_its_class() {
    for (name, board) in [
        ("roborock_s50", "s50_mainboard"),
        ("roborock_s6_pure", "s6_pure_mainboard"),
        ("xiaomi_mijia_g1_mjstg1", "g1_mainboard"),
        ("switchbot_k10_plus", "k10_plus_mainboard"),
    ] {
        let robot = crate::description::resolve_value(name).unwrap().robot;
        assert_eq!(class_of(robot.board.as_deref()).board, board, "{name}");
    }
    for unknown in [Some("my_board"), None] {
        assert_eq!(class_of(unknown).board, "");
    }
}

/// A run in a walled room of 4 x 3 m.
fn setup(processors: Processors) -> Setup {
    let wall = "#".repeat(80);
    let grid = wall.clone() + &format!("#{}#", ".".repeat(78)).repeat(58) + &wall;
    let scene = SceneSpec::parse(&format!("lidar 80 60 0.05 2 1.5 0 {grid}")).unwrap();
    let config = SceneConfig {
        asset: "unused".into(),
        start: StartPose::Dock,
    };
    let scene_state = std::sync::Arc::new(SceneState {
        revision: 0,
        config,
    });
    Setup {
        processors,
        scene,
        end: None,
        sample_ms: 10,
        cpu: Default::default(),
        shim_dir: None,
        scene_state,
        readouts: Default::default(),
        battery_soc: None,
        trace: false,
        telemetry: None,
        map_request: Default::default(),
        pace: Pace::Maximum,
        scheduled: Vec::new(),
        options: ClassOptions::EmulatedPair(options()),
    }
}

/// Emulated chips with nothing to run them on: the scene only.
fn options() -> BoardRun {
    let wall = "#".repeat(80);
    let grid = wall.clone() + &format!("#{}#", ".".repeat(78)).repeat(58) + &wall;
    BoardRun {
        scene: format!("lidar 80 60 0.05 2 1.5 0 {grid}"),
        ..Default::default()
    }
}

/// `model` with one test library as the whole robot.
fn library_robot(model: &str) -> Box<dyn RunningRobot> {
    let robot = std::sync::Arc::new(crate::description::resolve_value(model).unwrap().robot);
    let library = crate::library_runner::firmware::test_library("set_once");
    let library_set = LibrarySet::of(robot, &[("all".to_string(), library.clone())]).unwrap();
    let setup = setup(Processors::Libraries(library_set));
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
    let sensors: Vec<String> = opened
        .observe()
        .observation
        .sensors
        .iter()
        .map(|s| s.sensor.0.clone())
        .collect();
    assert!(sensors.contains(&"wheel.left.pulses".into()), "{sensors:?}");
}

/// A library robot publishes no floor code or motor current that its
/// description does not give it; the S50, whose board is wired, has both.
#[test]
fn an_undescribed_sensor_is_absent() {
    let undescribed = |name: &str| {
        (name.starts_with("cliff_") && (name.ends_with(".code") || name.ends_with(".adc")))
            || name.ends_with(".current")
    };
    for (model, has_them) in [("roborock_s50", true), ("roborock_s6_pure", false)] {
        let mut robot = library_robot(model);
        robot.advance(u64::MAX, &mut Vec::new()).unwrap();
        let seen = robot.observe();
        let names = seen
            .signals
            .iter()
            .map(|(n, _)| n.clone())
            .chain(seen.observation.sensors.iter().map(|s| s.sensor.0.clone()));
        let found: Vec<String> = names.filter(|n| undescribed(n)).collect();
        assert_eq!(!found.is_empty(), has_them, "{model}: {found:?}");
    }
}

/// A library that `kind` asks for, in the place of the processor `slot`.
fn image(slot: &str, kind: ImageKind) -> SlotImage {
    match kind {
        ImageKind::FirmwareLibrary => SlotImage::FirmwareLibrary {
            path: crate::library_runner::firmware::test_library("set_once"),
        },
        ImageKind::RegisterLibrary => {
            let name = if slot == "mcu" {
                "s50_mcu_registers"
            } else {
                "s50_ap_registers"
            };
            SlotImage::RegisterLibrary {
                path: crate::test_files::built(&crate::test_files::build_dir(), name),
            }
        }
        // The motion processor takes a raw image, a Linux one a flash image.
        ImageKind::Image if slot == "mcu" => SlotImage::Vendor {
            artifacts: ImageArtifacts::Raw("/no/such/image".into()),
        },
        ImageKind::Image => SlotImage::Vendor {
            artifacts: ImageArtifacts::FlashImage("/no/such/image".into()),
        },
    }
}

/// Every model opens as its own class for every set of processors it lists:
/// the class that emulates a board also runs it.
#[test]
fn every_model_has_its_class() {
    for model in crate::description::builtin_model_ids() {
        let robot = std::sync::Arc::new(crate::description::resolve_value(model).unwrap().robot);
        for set in crate::description::choices(&robot) {
            let images: std::collections::BTreeMap<String, SlotImage> = set
                .iter()
                .map(|(&slot, &kind)| (slot.to_string(), image(slot, kind)))
                .collect();
            let processors = match images.values().next() {
                // One test library serves as the whole robot.
                Some(SlotImage::FirmwareLibrary { path }) => Processors::Libraries(
                    LibrarySet::of(robot.clone(), &[("all".to_string(), path.clone())]).unwrap(),
                ),
                _ => Processors::Images {
                    robot: robot.clone(),
                    images,
                    seed: 0,
                },
            };
            let class = class_of(robot.board.as_deref());
            let mut setup = setup(processors);
            // The S50 board's options are not another robot's.
            if robot.topology() == crate::description::Topology::Direct {
                setup.options = ClassOptions::None;
            }
            let opened = (class.open)(setup);
            if let Err(why) = opened {
                assert!(
                    why.to_string().contains("/no/such/image")
                        || why.to_string().contains("worker"),
                    "{model} {set:?}: {why}"
                );
            }
        }
    }
}

/// A read names its processor: the S50's board reads the motion one only.
#[test]
fn an_inspection_reads_the_slot_it_names() {
    let robot = std::sync::Arc::new(
        crate::description::resolve_value("roborock_s50")
            .unwrap()
            .robot,
    );
    let images =
        ["ap", "mcu"].map(|slot| (slot.to_string(), image(slot, ImageKind::RegisterLibrary)));
    let processors = Processors::Images {
        robot: robot.clone(),
        images: images.into(),
        seed: 0,
    };
    let mut opened = (class_of(robot.board.as_deref()).open)(setup(processors)).unwrap();
    let why = opened
        .inspect(&SlotId("ap".into()), Inspect::Registers)
        .unwrap_err();
    assert!(why.to_string().contains("slot ap"), "{why}");
}
