// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn dock_file_is_relative_and_requires_a_pose_but_markers_alone_do_nothing() {
    let scene =
        r#"{"width":1,"height":1,"cell":4,"grid":".","dockApproach":[1,2,3],"dock":[0,1.5,0]}"#;
    let old = scene_from_json(scene).unwrap();
    let file = scene.replace('}', r#","dockFile":"base 1.sdf"}"#);
    let new = scene_from_json_in(&file, Path::new("/model")).unwrap();
    let (grid, spec) = crate::scene::geometry_files::GroundSpec::split(&new).unwrap();
    assert_eq!(grid, old);
    let dock = spec.dock.unwrap();
    assert_eq!(dock.file, Path::new("/model/base 1.sdf"));
    assert_eq!(dock.at, [0., 1.5, 0.]);
    assert!(scene_from_json(&file.replace(r#","dock":[0,1.5,0]"#, "")).is_err());
}

#[test]
fn supplied_dock_scene_starts_seated_with_both_inner_beams() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/dock-room.json");
    let command = scene_file(&path).unwrap();
    let (grid, spec) = crate::scene::geometry_files::GroundSpec::split(&command).unwrap();
    let words: Vec<_> = grid.split_ascii_whitespace().collect();
    let at = [4, 5, 6].map(|i| words[i].parse().unwrap());
    let robot = crate::description::s50();
    let scan = crate::sensors::lidar::Lidar::new(
        words[1].parse().unwrap(),
        words[2].parse().unwrap(),
        words[3].parse().unwrap(),
        words[7],
        at,
        0,
        [0.; 3],
    )
    .unwrap()
    .with_sensor(robot.scanner())
    .with_ground(&spec)
    .unwrap();
    let body = crate::physics::Body::default();
    assert!(scan.can_place(robot.shell(body.pose), robot.radius));
    let dock = scan.dock.as_ref().unwrap();
    assert!(dock.seated(&body));
    let rx = &robot.charging.as_ref().unwrap().receivers;
    assert_eq!(
        dock.beacon.as_ref().unwrap().visible(0, rx, &body, &scan),
        [1, 3, 2]
    );
}

#[test]
fn magnetic_scene_reaches_the_command() {
    let json = r#"{"width":1,"height":1,"cell":1,"grid":".","magneticFieldUt":[12.5, 0, -42]}"#;
    assert_eq!(
        scene_from_json(json).unwrap(),
        "lidar 1 1 1 0 0 0 . 0 0 0 0 magneticFieldUt=12.5,0,-42"
    );
    for bad in [
        "null",
        "[1,2]",
        "[1,2,3,4]",
        "[1,2,1e999]",
        "[1,2,3],\"magneticFieldUt\":[4,5,6]",
    ] {
        assert!(
            scene_from_json(&json.replace("[12.5, 0, -42]", bad)).is_err(),
            "{bad}"
        );
    }
}

#[test]
fn magnetic_command_round_trips_with_all_geometry() {
    let file = std::env::temp_dir().join(format!("magnetic-{}.cmd", std::process::id()));
    std::fs::write(
        &file,
        "lidar 1 1 1 0 0 0 . mesh=m magneticFieldUt=1.0000000000000002,-0,-3 soft=b surface=s\n",
    )
    .unwrap();
    let command = scene_file(&file).unwrap();
    let (grid, extras) = crate::scene::geometry_files::SceneExtras::split(&command).unwrap();
    assert_eq!(grid, "lidar 1 1 1 0 0 0 .");
    assert_eq!(
        extras.magnetic_field_ut.unwrap().to_string(),
        "1.0000000000000002,-0,-3"
    );
    let ground = &extras.ground;
    let dir = file.parent().unwrap();
    assert_eq!(ground.mesh, Some(dir.join("m")));
    assert_eq!(ground.surface, Some(dir.join("s")));
    assert_eq!(ground.soft, Some(dir.join("b")));
    assert_eq!(
        crate::scene::command::SceneSpec::parse(&command)
            .unwrap()
            .ground,
        *ground
    );
    std::fs::remove_file(&file).unwrap();
}

#[test]
fn scene_file_becomes_the_lidar_command() {
    // A member name inside another string must not be taken for a member.
    let json = r##" { "width": 3, "height":2, "cell": 0.05,
            "grid": "#.?A.J", "segments": [{"name": "a \"width\": 9, ]"}],
            "drop": [2.45, 9.85, 2.45, 8.95], "dock": [1, 2, 3],
            "dockApproach": [11.43, 3.32, 1.339706] } "##;
    assert_eq!(
        scene_from_json(json).unwrap(),
        "lidar 3 2 0.05 11.43 3.32 1.339706 #.?A.J 2.45 9.85 2.45 8.95"
    );
    let short = r#"{"width":1,"height":1,"cell":1,"grid":".","drop":[0.5,1]}"#;
    assert_eq!(
        scene_from_json(short).unwrap(),
        "lidar 1 1 1 0 0 0 . 0.5 1 0.5 1"
    );
    let bare = r#"{"width":1,"height":1,"cell":1,"grid":"."}"#;
    assert_eq!(
        scene_from_json(bare).unwrap(),
        "lidar 1 1 1 0 0 0 . 0 0 0 0"
    );
    for bad in [
        "",
        "[]",
        r#"{"width":1"#,
        r#"{"width":1,"height":1,"cell":1}"#,
        r#"{"width":"1","height":1,"cell":1,"grid":"."}"#,
        r#"{"width":1,"height":1,"cell":1,"grid":".","drop":[1,2,3]}"#,
        r#"{"width":1,"height":1,"cell":1,"grid":". quit"}"#,
    ] {
        assert!(scene_from_json(bad).is_err(), "{bad}");
    }
}

#[test]
fn a_scene_file_names_its_geometry_relative_to_itself() {
    let dir =
        std::env::temp_dir().join(format!("sweepersim scene geometry {}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let json = dir.join("scene.json");
    std::fs::write(&json, r#"{"width":1,"height":1,"cell":1,"grid":".","mesh":"../m\u00e9sh/room.mesh","surface":"\/abs\/s.xml"}"#).unwrap();
    let sep = if cfg!(windows) { "%5C" } else { "/" };
    let base = crate::scene::geometry_files::encode(&dir).unwrap() + sep;
    let surface = crate::scene::geometry_files::encode(&dir.join("/abs/s.xml")).unwrap();
    let command = scene_file(&json).unwrap();
    assert_eq!(
        command,
        format!("lidar 1 1 1 0 0 0 . 0 0 0 0 mesh={base}../m%C3%A9sh/room.mesh surface={surface}")
    );
    // The engine gets the paths back from the words.
    let (grid, ground) = crate::scene::geometry_files::GroundSpec::split(&command).unwrap();
    assert_eq!(grid, "lidar 1 1 1 0 0 0 . 0 0 0 0");
    assert_eq!(ground.mesh.unwrap(), dir.join("../m\u{e9}sh/room.mesh"));
    // A command file's relative words resolve against its directory too.
    let file = dir.join("scene.cmd");
    std::fs::write(&file, "lidar 1 1 1 0 0 0 . mesh=a%20b.mesh\n").unwrap();
    assert_eq!(
        scene_file(&file).unwrap(),
        format!("lidar 1 1 1 0 0 0 . mesh={base}a%20b.mesh")
    );
    // Without geometry the command is what it always was.
    std::fs::write(&json, r#"{"width":1,"height":1,"cell":1,"grid":"."}"#).unwrap();
    assert_eq!(scene_file(&json).unwrap(), "lidar 1 1 1 0 0 0 . 0 0 0 0");
    // Members for people and for the app (a name, the display file) do
    // not reach the engine's command.
    std::fs::write(&json, r#"{"width":1,"height":1,"cell":1,"grid":".","name":"A house","view":"v/house.view","mesh":"h.mesh"}"#)
        .unwrap();
    assert_eq!(
        scene_file(&json).unwrap(),
        format!("lidar 1 1 1 0 0 0 . 0 0 0 0 mesh={base}h.mesh")
    );
    for bad in [
        r#""mesh":3"#,
        r#""mesh":"""#,
        r#""surface":["a"]"#,
        r#""mesh":"a\q""#,
    ] {
        std::fs::write(
            &json,
            format!(r#"{{"width":1,"height":1,"cell":1,"grid":".",{bad}}}"#),
        )
        .unwrap();
        assert!(
            scene_file(&json)
                .unwrap_err()
                .to_string()
                .contains("is not a path"),
            "{bad}"
        );
    }
    std::fs::write(&json, r#"{"width":1,"height":1,"cell":1,"grid":".","mesh":"h.mesh","magneticFieldUt":[12.5,0,-42]}"#)
        .unwrap();
    let command =
        format!("lidar 1 1 1 0 0 0 . 0 0 0 0 mesh={base}h.mesh magneticFieldUt=12.5,0,-42");
    assert_eq!(scene_file(&json).unwrap(), command);
    assert!(scene_file(&dir.join("none.json"))
        .unwrap_err()
        .to_string()
        .contains("none.json"));
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn a_scene_command_is_one_lidar_line() {
    assert!(scene_command("").is_err());
    assert!(scene_command("lidar 1 1 1 0 0 0 0\nquit").is_err());
    assert_eq!(
        scene_command("lidar 1 1 1 0 0 0 0\r\n").unwrap(),
        "lidar 1 1 1 0 0 0 0"
    );
}

/// A file that is too large says so, rather than being cut and then called
/// broken.
#[test]
fn a_scene_file_over_the_limit_says_so() {
    let path = std::env::temp_dir().join(format!(
        "sweepersim-large-scene-{}.json",
        std::process::id()
    ));
    std::fs::write(
        &path,
        format!("{{\"name\":\"{}\"}}", "a".repeat(super::MAX_SCENE)),
    )
    .unwrap();
    let said = super::scene_file(&path).unwrap_err().to_string();
    std::fs::remove_file(path).unwrap();
    assert!(said.contains("may hold"), "{said}");
}
