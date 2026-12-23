// SPDX-License-Identifier: Apache-2.0
use super::*;

fn names(id: &str, role: Role) -> Vec<String> {
    let robot = crate::robot::resolve_value(id).unwrap().robot;
    let inputs = inputs(&robot, role).into_iter().map(|i| i.name.to_string());
    inputs.chain(outputs(&robot, role).into_iter().map(|o| o.name.to_string())).collect()
}

#[test]
fn a_robot_lists_only_what_it_describes() {
    let has = |list: &[String], name: &str| list.iter().any(|n| n == name);
    let s50 = names("roborock_s50", Role::Both);
    for name in ["cliff_front_left.code", "wall_follow.code", "wheel.left.current", "lidar.duty", "led.3"] {
        assert!(has(&s50, name), "{name}");
    }
    // No description of theirs wires a floor sensor to a converter pin.
    for robot in ["roborock_s6_pure", "xiaomi_mijia_g1_mjstg1"] {
        let list = names(robot, Role::Both);
        assert!(has(&list, "cliff_front_left.drop"), "{robot}");
        assert!(!list.iter().any(|n| n.ends_with(".code") || n.starts_with("led.")), "{robot}: {list:?}");
    }
    assert!(!has(&names("xiaomi_mijia_g1_mjstg1", Role::Both), "lidar.duty"));
    // Every name is published as the board's, and nothing else of a session is.
    assert!(s50.iter().all(|name| is_board_signal(name)));
    assert!(!is_board_signal("lidar.rays") && !is_board_signal("navigation.request.linear"));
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
    assert!(written == page(), "docs/firmware-names.md is stale: run this test with SWEEPERSIM_WRITE_NAMES=1");
    // Every name the header mentions is in the table.
    let header = std::fs::read_to_string(root.join("crates/firmware/include/sweepersim_firmware.h")).unwrap();
    let known = |name: &str| {
        is_board_signal(name) || FIGURES.iter().any(|r| expand(r.pattern).iter().any(|n| n == name))
    };
    for quoted in header.split('"').skip(1).step_by(2) {
        let dotted = quoted.contains('.')
            && quoted.chars().all(|c| c.is_ascii_lowercase() || c == '.' || c == '_');
        assert!(!dotted || known(quoted), "the header mentions {quoted}");
    }
}
