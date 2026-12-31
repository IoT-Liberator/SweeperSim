// SPDX-License-Identifier: Apache-2.0
use super::*;

fn names(id: &str, role: Role) -> Vec<String> {
    let robot = crate::description::resolve_value(id).unwrap().robot;
    let inputs = inputs(&robot, role).into_iter().map(|i| i.name.to_string());
    inputs
        .chain(
            outputs(&robot, role)
                .into_iter()
                .map(|o| o.name.to_string()),
        )
        .collect()
}

#[test]
fn a_robot_lists_only_what_it_describes() {
    let has = |list: &[String], name: &str| list.iter().any(|n| n == name);
    let s50 = names("roborock_s50", Role::Both);
    for name in [
        "cliff_front_left.code",
        "wall_follow.code",
        "wheel.left.current",
        "lidar.duty",
        "led.3",
    ] {
        assert!(has(&s50, name), "{name}");
    }
    // No description of theirs wires a floor sensor to a converter pin.
    for robot in ["roborock_s6_pure", "xiaomi_mijia_g1_mjstg1"] {
        let list = names(robot, Role::Both);
        assert!(has(&list, "cliff_front_left.drop"), "{robot}");
        assert!(
            !list
                .iter()
                .any(|n| n.ends_with(".code") || n.starts_with("led.")),
            "{robot}: {list:?}"
        );
    }
    assert!(!has(
        &names("xiaomi_mijia_g1_mjstg1", Role::Both),
        "lidar.duty"
    ));
    // Every name is published as the board's, and nothing else of a session is.
    assert!(s50.iter().all(|name| is_board_signal(name)));
    assert!(!is_board_signal("lidar.rays") && !is_board_signal("navigation.request.linear"));
}

/// What a robot's board cannot measure is not listed: never a value of 0 in
/// its place.
#[test]
fn a_board_without_the_part_has_no_input_for_it() {
    let k10 = names("switchbot_k10_plus", Role::Both);
    let lists = |name: &str| k10.iter().any(|n| n == name);
    assert!(lists("battery.voltage") && lists("cliff_front.drop") && lists("charger.charging"));
    for name in [
        "battery.current",
        "battery.temperature",
        "cliff_front.code",
        "led.0",
    ] {
        assert!(!lists(name), "{name}");
    }
}

/// A pack without the S50's circuit is read in volts, which is the input's unit.
#[test]
fn a_pack_without_a_converter_reads_its_volts() {
    let robot = crate::description::resolve_value("switchbot_k10_plus")
        .unwrap()
        .robot;
    let view = crate::pins::Board {
        battery_v: 14.25,
        ..Default::default()
    };
    let input = inputs(&robot, Role::Both)
        .into_iter()
        .find(|i| &*i.name == "battery.voltage")
        .unwrap();
    assert_eq!(
        value(&robot, input.source, &Default::default(), &view) * input.scale,
        14.25
    );
}

#[test]
fn a_processor_has_what_it_has_on_the_board() {
    let navigating = names("roborock_s50", Role::Navigation);
    assert_eq!(navigating, ["lidar.duty"]);
    let motion = names("roborock_s50", Role::Motion);
    assert!(motion.iter().any(|n| n == "key.start") && !motion.iter().any(|n| n == "lidar.duty"));
}

#[test]
fn the_page_and_the_header_use_the_table() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let file = root.join("docs/firmware-names.md");
    if std::env::var_os("SWEEPERSIM_WRITE_NAMES").is_some() {
        std::fs::write(&file, page()).unwrap();
    }
    let written = std::fs::read_to_string(&file).unwrap_or_default();
    assert!(
        written == page(),
        "docs/firmware-names.md is stale: run this test with SWEEPERSIM_WRITE_NAMES=1"
    );
    // Every name the header mentions is in the table.
    let header =
        std::fs::read_to_string(root.join("crates/firmware/include/sweepersim_firmware.h"))
            .unwrap();
    let known = |name: &str| {
        is_board_signal(name)
            || FIGURES
                .iter()
                .any(|r| expand(r.pattern).iter().any(|n| n == name))
    };
    for quoted in header.split('"').skip(1).step_by(2) {
        let dotted = quoted.contains('.')
            && quoted
                .chars()
                .all(|c| c.is_ascii_lowercase() || c == '.' || c == '_');
        assert!(!dotted || known(quoted), "the header mentions {quoted}");
    }
}

/// Every value a pin or a measurement carries reaches the input of its name,
/// and reads in that input's unit: a different number in every field.
#[test]
fn each_input_takes_its_own_field() {
    use crate::pins::{self as io, Board, Sensors};
    let robot = crate::description::s50().clone();
    let sensors = Sensors {
        pulses: [1, 2],
        raw_gyro: [3, 4, 5],
        raw_accel: [6, 7, 8],
        bumper: 0b10,
        cliff: 0b0101,
        keys: 0b010,
        cap: 0,
        ..Sensors::default()
    };
    let view = Board {
        flags: io::WHEEL_DROP_RIGHT | io::CAP_PRESSED | io::DOCK_PILOT | io::CHARGING,
        ir_levels: 0b101,
        cliff_adc: [11, 12, 13, 14],
        wall_adc: 15,
        battery_adc: [16, 17, 18],
        adapter_v: 19.0,
        adapter_a: 20.0,
        wheel_current_a: [21.0, 22.0],
        fan_tach_hz: 23,
        ..Board::default()
    };
    let expected = [
        ("wheel.left.pulses", 1.0),
        ("wheel.right.pulses", 2.0),
        ("wheel.left.current", 21.0),
        ("wheel.right.current", 22.0),
        ("wheel.left.hanging", 0.0),
        ("wheel.right.hanging", 1.0),
        ("imu.gyro.x", 3.0),
        ("imu.gyro.y", 4.0),
        ("imu.gyro.z", 5.0),
        ("imu.accel.x", 6.0),
        ("imu.accel.y", 7.0),
        ("imu.accel.z", 8.0),
        ("bumper.left", 0.0),
        ("bumper.right", 1.0),
        ("cliff_front_left.drop", 1.0),
        ("cliff_front_right.drop", 0.0),
        ("cliff_side_left.drop", 1.0),
        ("cliff_side_right.drop", 0.0),
        ("cliff_front_left.code", 11.0),
        ("cliff_front_right.code", 12.0),
        ("cliff_side_left.code", 13.0),
        ("cliff_side_right.code", 14.0),
        ("wall_follow.code", 15.0),
        ("cap.pressed", 1.0),
        ("bin.removed", 0.0),
        ("key.start", 0.0),
        ("key.dock", 1.0),
        ("key.spot", 0.0),
        ("dock_ir.left.level", 1.0),
        ("dock_ir.top.level", 0.0),
        ("dock_ir.right.level", 1.0),
        ("dock.pilot", 1.0),
        ("dock.present", 0.0),
        ("adapter.voltage", 19.0),
        ("adapter.current", 20.0),
        ("battery.voltage", 16.0),
        ("battery.current", 17.0),
        ("battery.temperature", 18.0),
        ("charger.charging", 1.0),
        ("fan.tach", 23.0),
    ];
    let inputs = inputs(&robot, Role::Both);
    let got: Vec<_> = inputs
        .iter()
        .map(|i| (&*i.name, value(&robot, i.source, &sensors, &view)))
        .collect();
    assert_eq!(got, expected);
    let volts = robot.power_circuit.as_ref().unwrap().pack_scale_v / 4096.0;
    for input in &inputs {
        let scale = match &*input.name {
            "battery.voltage" => volts,
            name if name.starts_with("imu.gyro") => crate::sensors::imu::GYRO_PER_COUNT,
            name if name.starts_with("imu.accel") => crate::sensors::imu::ACCEL_PER_COUNT,
            _ => 1.0,
        };
        assert_eq!(input.scale, scale, "{}", input.name);
    }
}

/// What the robot's body is, every processor may know: also where the floor
/// sensors sit and where the lidar is.
#[test]
fn every_processor_has_the_figures_of_the_body() {
    let robot = crate::description::resolve_value("roborock_s50")
        .unwrap()
        .robot;
    let figures = figures(&robot, &[]);
    for name in [
        "cliff_front_left.x",
        "cliff_side_right.y",
        "lidar.x",
        "body.radius",
    ] {
        assert!(figures.iter().any(|(n, _, _)| n == name), "{name}");
    }
}
