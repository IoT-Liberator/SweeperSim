// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn soft_exports_reject_invalid_buffers_before_writing() {
    let mut storage = [17_f32; 11];
    let aligned = storage.as_mut_ptr();
    let misaligned = aligned.cast::<u8>().wrapping_add(1).cast::<f32>();
    let excess = crate::physics::soft::MAX_TRIANGLES as u32 + 1;
    for (out, capacity, result) in [(ptr::null_mut(), 1, -1), (misaligned, 1, -1), (aligned, excess, -2)] {
        unsafe {
            assert_eq!(sweepersim_native_soft_v1(0, 0, out, capacity), result);
            assert_eq!(sweepersim_native_soft_preview_v1(ptr::null(), out, capacity, None, ptr::null_mut()), result);
        }
    }
    assert_eq!(storage, [17.; 11]);
}

#[test]
fn soft_preview_reports_oversize_file_and_short_buffer() {
    unsafe extern "C" fn collect(user: *mut c_void, bytes: *const u8, len: usize) {
        let out = unsafe { &mut *user.cast::<Vec<u8>>() };
        out.extend_from_slice(unsafe { std::slice::from_raw_parts(bytes, len) });
    }
    let file = std::env::temp_dir().join(format!("preview-{}.xml", std::process::id()));
    let path = std::ffi::CString::new(file.to_str().unwrap()).unwrap();
    let mut xml = br#"<soft><sack center="1 1 0.25" size="1 1 0.64"/></soft>"#.to_vec();
    let mut out = vec![0.; crate::physics::soft::MAX_TRIANGLES * crate::observe::soft_skin::STRIDE];
    let mut message = Vec::<u8>::new();
    let mut preview = |capacity| unsafe {
        sweepersim_native_soft_preview_v1(
            path.as_ptr(), out.as_mut_ptr(), capacity, Some(collect), (&mut message as *mut Vec<u8>).cast(),
        )
    };
    std::fs::write(&file, &xml).unwrap();
    assert_eq!(preview(1), -2);
    let capacity = crate::physics::soft::MAX_TRIANGLES as u32;
    assert!(preview(capacity) > 0);
    // Keep the XML valid right up to and beyond the byte limit.
    xml.resize(crate::physics::soft::MAX_FILE as usize + 1, b' ');
    std::fs::write(&file, xml).unwrap();
    assert_eq!(preview(capacity), -1);
    std::fs::remove_file(&file).unwrap();
    let text = String::from_utf8(message).unwrap();
    assert!(text.contains(file.to_str().unwrap()) && text.contains("<soft>"), "{text}");
}

#[test]
fn robot_live_rejects_bad_buffers_without_writing() {
    use crate::observe::latest_io::RobotLiveV1;
    let mut row = RobotLiveV1 { size: 144, sequence: 17, ..Default::default() };
    let original = row;
    unsafe {
        assert_eq!(sweepersim_native_robot_live_v1(ptr::null_mut()), ERROR);
        assert_eq!(sweepersim_native_robot_live_v1(&mut row), ERROR);
        assert_eq!(sweepersim_native_robot_live_v1(ptr::addr_of_mut!(row).byte_add(1)), ERROR);
    }
    assert_eq!(row, original);
}

#[test]
fn physics_history_rejects_bad_buffers_and_sources() {
    use crate::observe::physics_history::{PhysicsV1, SIZE};
    let mut row = PhysicsV1::default();
    let mut dropped = 99;
    unsafe {
        assert_eq!(sweepersim_native_physics_v1(0, 0, 0, &mut row, 1, &mut dropped), -1);
        row.size = SIZE;
        assert_eq!(sweepersim_native_physics_v1(0, 0, 0, ptr::null_mut(), 1, &mut dropped), -1);
        assert_eq!(sweepersim_native_physics_v1(0, 0, 0, &mut row, 0, &mut dropped), -1);
        assert_eq!(sweepersim_native_physics_v1(0, 0, 0, &mut row, 1, ptr::null_mut()), -1);
        assert_eq!(sweepersim_native_physics_v1(2, 0, 0, &mut row, 1, &mut dropped), -1);
        assert_eq!(dropped, 99);
    }
}

fn native_args(extra: &[&str]) -> Result<(), String> {
    let base = ["--allwinner-r16-native", "--root", "r", "--firmware", "f", "--scene-command", "s", "--unicorn-library", "u", "--shim-dir", "d"];
    run_from(base.iter().chain(extra).map(std::ffi::OsString::from), crate::robot::s50().clone()).map(drop)
}

#[test]
fn the_native_parser_leaves_the_robot_to_the_program() {
    // The scene file does not exist, so a parse that gets through the
    // options stops with that error, never with an option error.
    let scene_error = native_args(&[]).unwrap_err();
    let missing = std::fs::read_to_string("s").unwrap_err();
    assert_eq!(missing.kind(), std::io::ErrorKind::NotFound);
    assert_eq!(scene_error, format!("s: {missing}"));
    assert_eq!(native_args(&["--robot", "roborock-s6-pure"]).unwrap_err(), scene_error);
    assert_eq!(native_args(&["--robot"]).unwrap_err(), "--robot ID|FILE");
    assert_eq!(native_args(&["--robot", "roborock-s50", "--bogus"]).unwrap_err(), "unknown native option --bogus");
}

#[test]
fn the_native_parser_takes_a_robot_map_period() {
    let scene_error = native_args(&[]).unwrap_err();
    for value in ["2", "0.1", "3600", "off"] {
        assert_eq!(native_args(&["--robot-map", value]).unwrap_err(), scene_error, "{value}");
    }
    for bad in [&["--robot-map", "0"][..], &["--robot-map", "0.05"], &["--robot-map", "nan"], &["--robot-map"]] {
        assert_eq!(native_args(bad).unwrap_err(), "--robot-map SECONDS (0.1 to 3600) or off", "{bad:?}");
    }
    assert_eq!(linux::robot_map_period("2.5"), Ok(Some(2.5)));
    assert_eq!(linux::robot_map_period("off"), Ok(None));
}

#[cfg(unix)]
#[test]
fn dock_file_is_relative_and_requires_a_pose_but_legacy_markers_are_inert() {
    let scene = r#"{"width":1,"height":1,"cell":4,"grid":".","dockApproach":[1,2,3],"dock":[0,1.5,0]}"#;
    let old = scene_from_json(scene).unwrap();
    let file = scene.replace('}', r#","dockFile":"base 1.sdf"}"#);
    let new = scene_from_json_in(&file, Path::new("/model")).unwrap();
    let (grid, spec) = crate::scene::geometry_files::GroundSpec::split(&new).unwrap();
    assert_eq!(grid, old);
    let dock = spec.dock.unwrap();
    assert_eq!(dock.file, Path::new("/model/base 1.sdf"));
    assert_eq!(dock.at, [0.,1.5,0.]);
    assert!(scene_from_json(&file.replace(r#","dock":[0,1.5,0]"#, "")).is_err());
}

#[test]
fn supplied_dock_scene_starts_seated_with_both_inner_beams() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/dock-room.json");
    let command = scene_file(&path).unwrap();
    let (grid, spec) = crate::scene::geometry_files::GroundSpec::split(&command).unwrap();
    let words: Vec<_> = grid.split_ascii_whitespace().collect();
    let at = [4, 5, 6].map(|i| words[i].parse().unwrap());
    let robot = crate::robot::s50();
    let scan = crate::sensors::lidar::Lidar::new(
        words[1].parse().unwrap(), words[2].parse().unwrap(), words[3].parse().unwrap(),
        words[7], at, 0, [0.; 3],
    ).unwrap().with_sensor(robot.scanner()).with_ground(&spec).unwrap();
    let body = crate::physics::Body::default();
    assert!(scan.can_place(robot.shell(body.pose), robot.radius));
    let dock = scan.dock.as_ref().unwrap();
    assert!(dock.seated(&body));
    let rx = &robot.charging.as_ref().unwrap().receivers;
    assert_eq!(dock.beacon.visible(0, rx, &body, &scan), [1, 3, 2]);
}

#[test]
fn magnetic_scene_reaches_the_command() {
    let json = r#"{"width":1,"height":1,"cell":1,"grid":".","magneticFieldUt":[12.5, 0, -42]}"#;
    assert_eq!(scene_from_json(json).unwrap(), "lidar 1 1 1 0 0 0 . 0 0 0 0 magneticFieldUt=12.5,0,-42");
    for bad in ["null", "[1,2]", "[1,2,3,4]", "[1,2,1e999]", "[1,2,3],\"magneticFieldUt\":[4,5,6]"] {
        assert!(scene_from_json(&json.replace("[12.5, 0, -42]", bad)).is_err(), "{bad}");
    }
}

#[test]
fn magnetic_command_round_trips_with_all_geometry_and_accepts_a_headless_override() {
    use std::ffi::OsString;
    #[cfg(unix)]
    let invalid = <OsString as std::os::unix::ffi::OsStringExt>::from_vec(vec![0xff]);
    #[cfg(windows)]
    let invalid = <OsString as std::os::windows::ffi::OsStringExt>::from_wide(&[0xd800]);
    let file = std::env::temp_dir().join(format!("magnetic-{}.cmd", std::process::id()));
    std::fs::write(&file, "lidar 1 1 1 0 0 0 . mesh=m magneticFieldUt=1.0000000000000002,-0,-3 soft=b surface=s\n").unwrap();
    let args = ["--root", "r", "--firmware", "f", "--unicorn-library", "u", "--shim-dir", "d", "--scene-command"];
    let parse = |extra: Vec<OsString>| run_from(args.iter().map(OsString::from)
        .chain([file.clone().into_os_string()]).chain(extra), crate::robot::s50().clone()).map(|run| run.options);
    let scene = parse(vec![]).unwrap();
    assert!(scene.magnetic_field_ut.is_none());
    let (grid, extras) = crate::scene::geometry_files::SceneExtras::split(&scene.scene).unwrap();
    assert_eq!(grid, "lidar 1 1 1 0 0 0 .");
    assert_eq!(extras.magnetic_field_ut.unwrap().to_string(), "1.0000000000000002,-0,-3");
    let ground = &extras.ground;
    let dir = file.parent().unwrap();
    assert_eq!(ground.mesh, Some(dir.join("m")));
    assert_eq!(ground.surface, Some(dir.join("s")));
    assert_eq!(ground.soft, Some(dir.join("b")));
    assert_eq!(crate::library_runner::engine::SceneSpec::parse(&scene.scene).unwrap().ground, *ground);
    let override_config = parse(vec!["--magnetic-field-ut".into(), "0,1,-2".into()]).unwrap();
    assert_eq!(override_config.scene, scene.scene);
    assert_eq!(override_config.magnetic_field_ut.unwrap().to_string(), "0,1,-2");
    for bad in [invalid, "1,2".into(), "0,NaN,0".into()] {
        assert!(parse(vec!["--magnetic-field-ut".into(), bad]).is_err());
    }
    std::fs::remove_file(file).unwrap();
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
    assert_eq!(scene_from_json(short).unwrap(), "lidar 1 1 1 0 0 0 . 0.5 1 0.5 1");
    let bare = r#"{"width":1,"height":1,"cell":1,"grid":"."}"#;
    assert_eq!(scene_from_json(bare).unwrap(), "lidar 1 1 1 0 0 0 . 0 0 0 0");
    for bad in [
        "", "[]", r#"{"width":1"#, r#"{"width":1,"height":1,"cell":1}"#,
        r#"{"width":"1","height":1,"cell":1,"grid":"."}"#,
        r#"{"width":1,"height":1,"cell":1,"grid":".","drop":[1,2,3]}"#,
        r#"{"width":1,"height":1,"cell":1,"grid":". quit"}"#,
    ] {
        assert!(scene_from_json(bad).is_err(), "{bad}");
    }
}

#[test]
fn a_scene_file_names_its_geometry_relative_to_itself() {
    let dir = std::env::temp_dir().join(format!("sweepersim scene geometry {}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let json = dir.join("scene.json");
    std::fs::write(&json, r#"{"width":1,"height":1,"cell":1,"grid":".","mesh":"../m\u00e9sh/room.mesh","surface":"\/abs\/s.xml"}"#).unwrap();
    let sep = if cfg!(windows) { "%5C" } else { "/" };
    let base = crate::scene::geometry_files::encode(&dir).unwrap() + sep;
    let surface = crate::scene::geometry_files::encode(&dir.join("/abs/s.xml")).unwrap();
    let command = scene_file(&json).unwrap();
    assert_eq!(command, format!("lidar 1 1 1 0 0 0 . 0 0 0 0 mesh={base}../m%C3%A9sh/room.mesh surface={surface}"));
    // The engine gets the paths back from the words.
    let (grid, ground) = crate::scene::geometry_files::GroundSpec::split(&command).unwrap();
    assert_eq!(grid, "lidar 1 1 1 0 0 0 . 0 0 0 0");
    assert_eq!(ground.mesh.unwrap(), dir.join("../m\u{e9}sh/room.mesh"));
    // A command file's relative words resolve against its directory too.
    let file = dir.join("scene.cmd");
    std::fs::write(&file, "lidar 1 1 1 0 0 0 . mesh=a%20b.mesh\n").unwrap();
    assert_eq!(scene_file(&file).unwrap(), format!("lidar 1 1 1 0 0 0 . mesh={base}a%20b.mesh"));
    // Without geometry the command is what it always was.
    std::fs::write(&json, r#"{"width":1,"height":1,"cell":1,"grid":"."}"#).unwrap();
    assert_eq!(scene_file(&json).unwrap(), "lidar 1 1 1 0 0 0 . 0 0 0 0");
    // Members for people and for the app (a name, the display file) do
    // not reach the engine's command.
    std::fs::write(&json, r#"{"width":1,"height":1,"cell":1,"grid":".","name":"A house","view":"v/house.view","mesh":"h.mesh"}"#)
        .unwrap();
    assert_eq!(scene_file(&json).unwrap(), format!("lidar 1 1 1 0 0 0 . 0 0 0 0 mesh={base}h.mesh"));
    for bad in [r#""mesh":3"#, r#""mesh":"""#, r#""surface":["a"]"#, r#""mesh":"a\q""#] {
        std::fs::write(&json, format!(r#"{{"width":1,"height":1,"cell":1,"grid":".",{bad}}}"#)).unwrap();
        assert!(scene_file(&json).unwrap_err().contains("is not a path"), "{bad}");
    }
    std::fs::write(&json, r#"{"width":1,"height":1,"cell":1,"grid":".","mesh":"h.mesh","magneticFieldUt":[12.5,0,-42]}"#)
        .unwrap();
    let command = format!("lidar 1 1 1 0 0 0 . 0 0 0 0 mesh={base}h.mesh magneticFieldUt=12.5,0,-42");
    assert_eq!(scene_file(&json).unwrap(), command);
    assert!(scene_file(&dir.join("none.json")).unwrap_err().contains("none.json"));
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn validates_scene_and_duration() {
    assert!(scene_command("").is_err());
    assert!(scene_command("lidar 1 1 1 0 0 0 0\nquit").is_err());
    assert_eq!(scene_command("lidar 1 1 1 0 0 0 0\r\n").unwrap(), "lidar 1 1 1 0 0 0 0");
    assert_eq!(duration(0.0).unwrap(), None);
    assert_eq!(duration(0.5).unwrap(), Some(0.5));
    assert!(duration(-1.0).is_err());
    assert!(duration(f64::NAN).is_err());
    assert!(duration(f64::INFINITY).is_err());
}
