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
    config_from(base.iter().chain(extra).map(std::ffi::OsString::from)).map(drop)
}

#[test]
fn the_native_parser_accepts_robot_by_id_or_file_and_rejects_bad_values() {
    // The scene file does not exist, so a parse that gets through the
    // options stops with that error, never with an option error.
    let scene_error = native_args(&[]).unwrap_err();
    let missing = std::fs::read_to_string("s").unwrap_err();
    assert_eq!(missing.kind(), std::io::ErrorKind::NotFound);
    assert_eq!(scene_error, format!("s: {missing}"));
    let file = format!("{}/../../robots/s6-pure/robot.sdf", env!("CARGO_MANIFEST_DIR"));
    for value in ["roborock-s6-pure", "ROBOROCK_S50", file.as_str()] {
        assert_eq!(native_args(&["--robot", value]).unwrap_err(), scene_error, "{value}");
    }
    let e = native_args(&["--robot", "nonsense"]).unwrap_err();
    assert!(e.contains("not a built-in model") && e.contains("not an existing file"), "{e}");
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
    assert_eq!(allwinner_r16::robot_map_period("2.5"), Ok(Some(2.5)));
    assert_eq!(allwinner_r16::robot_map_period("off"), Ok(None));
}

#[test]
fn bounded_fifo_preserves_controls_and_reserves_shutdown() {
    let session = Session::default();
    for i in 0..QUEUE_CAPACITY {
        assert_eq!(session.send(&format!("button {i}")), OK);
    }
    assert_eq!(session.send("pause"), BUSY);
    assert_eq!(session.send("quit"), OK);
    assert_eq!(session.send("quit"), BUSY);
    for i in 0..QUEUE_CAPACITY {
        assert_eq!(session.next(), Some(format!("button {i}")));
    }
    assert_eq!(session.next().as_deref(), Some("quit"));
    assert_eq!(session.next(), None);
    drop(Running(&session));
    assert_eq!(session.send("resume"), CLOSED);
}

#[test]
fn blocking_inbox_preserves_fifo_and_wakes_on_close() {
    let session = Session::default();
    std::thread::scope(|scope| {
        let reader = scope.spawn(|| session.wait_next());
        assert_eq!(session.send("state"), OK);
        assert_eq!(session.send("quit"), OK);
        assert_eq!(reader.join().unwrap().as_deref(), Some("state"));
        assert_eq!(session.wait_next().as_deref(), Some("quit"));
        let reader = scope.spawn(|| session.wait_next());
        drop(Running(&session));
        assert_eq!(reader.join().unwrap(), None);
    });
}

#[cfg(unix)]
#[test]
fn telemetry_closes_the_descriptor_before_returning_even_on_panic() {
    use std::os::{fd::AsRawFd, unix::net::UnixStream};
    for crash in [true, false] {
        let session = Session::default();
        let ctx = std::ptr::from_ref(&session).cast_mut().cast();
        let (mut reader, writer) = UnixStream::pair().unwrap();
        unsafe {
            assert_eq!(sweepersim_native_record_v1(ctx, writer.as_raw_fd()), OK);
            assert_eq!(sweepersim_native_record_v1(ctx, writer.as_raw_fd()), BUSY);
        }
        drop(writer);
        let result = catch_unwind(AssertUnwindSafe(|| {
            session.record(false, |mut rec| {
                rec.as_mut().unwrap().digital(1, 0);
                if crash { panic!("synthetic producer failure"); }
                Ok(())
            })
        }));
        assert_eq!(result.is_err(), crash);
        if let Ok(status) = result { status.unwrap(); }
        // No writer may survive a call into the dynamically loaded library.
        reader.set_nonblocking(true).unwrap();
        let mut data = Vec::new();
        reader.read_to_end(&mut data).unwrap();
        assert!(data.starts_with(b"RSimTLM1"));
        assert_eq!(data.ends_with(b"RSimIDX1"), !crash);
    }
}

#[test]
fn processor_choices_are_per_role_atomic_and_prestart_only() {
    use super::{Processor, sweepersim_native_processor_v1 as select};
    use crate::sil::processor_nodes::{AP, MCU};
    use std::{ffi::CString, ptr::null};
    let s = Session::default();
    let ctx = (&s as *const Session).cast_mut().cast();
    let name = CString::new("demo").unwrap();
    unsafe {
        assert_eq!(select(ctx, AP, 2, name.as_ptr()), OK);
        assert_eq!(select(ctx, MCU, 1, name.as_ptr()), OK);
        assert!(s.lock().processors.nodes().custom_serial);
        assert_eq!(select(ctx, MCU, 0, name.as_ptr()), ERROR);
        assert_eq!(select(ctx, AP, 9, name.as_ptr()), ERROR);
        assert_eq!(select(ctx, 3, 1, name.as_ptr()), ERROR);
        assert_eq!(select(ctx, MCU, 1, null()), ERROR);
        assert_eq!(select(ctx, MCU, 2, null()), ERROR);
        drop(name);
        assert!(matches!(s.lock().processors.mcu, Processor::Image(ref path) if path == Path::new("demo")));
        assert!(s.lock().processors.require_unset().is_err());
        assert_eq!(select(ctx, MCU, 0, null()), OK);
        let nodes = s.lock().processors.nodes();
        assert_eq!(nodes.ap.as_deref(), Some(Path::new("demo")));
        assert!(!nodes.custom_serial && nodes.mcu.is_none());
        assert_eq!(select(ctx, AP, 0, null()), OK);
        assert!(s.lock().processors.require_unset().is_ok());
        s.lock().started = true;
        assert_eq!(select(ctx, AP, 0, null()), BUSY);
        s.lock().closed = true;
        assert_eq!(select(ctx, AP, 0, null()), CLOSED);
    }
}

#[test]
fn run_options_are_atomic_owned_and_prestart_only() {
    let ctx = sweepersim_native_create_v1();
    assert!(!ctx.is_null());
    unsafe {
        let session = &*ctx.cast::<Session>();
        assert_eq!(session.lock().options.power, None);
        assert_eq!(sweepersim_native_run_options_v1(ptr::null_mut(), 0, ptr::null()), ERROR);
        let mut worker = b"example/worker\0".to_vec();
        assert_eq!(sweepersim_native_run_options_v1(ctx, 1, worker.as_ptr().cast()), OK);
        worker.fill(0);
        assert_eq!(sweepersim_native_run_options_v1(ctx, 3, ptr::null()), ERROR);
        assert_eq!(sweepersim_native_run_options_v1(ctx, 0, c"".as_ptr()), ERROR);
        assert_eq!(sweepersim_native_run_options_v1(ctx, 0, c"\xff".as_ptr()), ERROR);
        let options = session.lock().options.clone();
        assert_eq!(options.power, Some(true));
        assert_eq!(options.worker, Some(PathBuf::from("example/worker")));
        assert_eq!(sweepersim_native_run_options_v1(ctx, 2, ptr::null()), OK);
        let options = session.lock().options.clone();
        assert_eq!(options.power, None);
        assert!(options.worker.is_none());
        assert_eq!(options.board_power(), std::env::var_os("SWEEPERSIM_TELEMETRY_POWER").is_some_and(|v| v == "1"));
        session.lock().started = true;
        assert_eq!(sweepersim_native_run_options_v1(ctx, 0, ptr::null()), BUSY);
        session.lock().closed = true;
        assert_eq!(sweepersim_native_run_options_v1(ctx, 0, ptr::null()), CLOSED);
        sweepersim_native_free_v1(ctx);
    }
}

#[test]
fn run_options_separate_simultaneous_recorders_and_worker_paths() {
    // This exercises the same file attachment and recorder as a board run.
    // No firmware is loaded and no worker process is started.
    let barrier = std::sync::Barrier::new(2);
    let fixture = |extended: bool| {
        let path = std::env::temp_dir().join(format!(
            "sim-options-{}-{}-{extended}.tlm", std::process::id(),
            std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_nanos()
        ));
        let file = std::fs::OpenOptions::new().create_new(true).write(true).open(&path).unwrap();
        let ctx = sweepersim_native_create_v1();
        let worker = if extended { c"custom-worker" } else { c"other-worker" };
        unsafe {
            assert_eq!(sweepersim_native_run_options_v1(ctx, extended.into(), worker.as_ptr()), OK);
            #[cfg(unix)] {
                use std::os::fd::AsRawFd;
                assert_eq!(sweepersim_native_record_v1(ctx, file.as_raw_fd()), OK);
            }
            #[cfg(windows)] {
                use std::os::windows::io::AsRawHandle;
                assert_eq!(sweepersim_native_record_handle_v1(ctx, file.as_raw_handle()), OK);
            }
        }
        drop(file);
        let s = unsafe { &*ctx.cast::<Session>() };
        barrier.wait();
        let options = s.lock().options.clone();
        assert_eq!(options.worker, Some(PathBuf::from(worker.to_str().unwrap())));
        s.record(options.board_power(), |mut r| {
            let r = r.as_mut().unwrap();
            // Both writers are live at this barrier, with independent files.
            barrier.wait();
            assert_eq!(r.extended(), extended);
            let mut bench = crate::Bench::default();
            bench.mcu.init();
            r.digital(0, u32::from(extended));
            r.power(0, [0.; 2], &crate::sensors::motor_readback::Feedback::default(), None, &bench.mcu);
            Ok(())
        }).unwrap();
        unsafe { sweepersim_native_free_v1(ctx) };
        let data = std::fs::read(&path).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(&data[..8], if extended { b"RSimTLM2" } else { b"RSimTLM1" });
        assert_eq!(data[16], 3);
        assert_eq!(data[36], u8::from(extended));
        assert_eq!(data[40], if extended { 5 } else { 255 });
        if extended { assert_eq!(data[132], 255); }
        assert!(data.ends_with(b"RSimIDX1"));
    };
    std::thread::scope(|scope| {
        scope.spawn(|| fixture(false));
        scope.spawn(|| fixture(true));
    });
}

#[test]
fn rejects_invalid_abi_shapes() {
    let ctx = sweepersim_native_create_v1();
    assert!(!ctx.is_null());
    unsafe {
        assert_eq!(sweepersim_native_send_v1(ctx, ptr::null(), 1), ERROR);
        assert_eq!(sweepersim_native_send_v1(ctx, b"x".as_ptr(), usize::MAX), ERROR);
        assert_eq!(sweepersim_native_send_v1(ctx, b"x".as_ptr(), 0), ERROR);
        assert_eq!(sweepersim_native_send_v1(ctx, b"\xff".as_ptr(), 1), ERROR);
        assert_eq!(sweepersim_native_send_v1(ctx, b"a\nb".as_ptr(), 3), ERROR);
        assert_eq!(sweepersim_native_send_v1(ctx, b"quit\n".as_ptr(), 5), OK);
        sweepersim_native_free_v1(ctx);
        sweepersim_native_free_v1(ptr::null_mut());
    }
}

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
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/dock-s50.json");
    let command = scene_file(&path).unwrap();
    let (grid, spec) = crate::scene::geometry_files::GroundSpec::split(&command).unwrap();
    let words: Vec<_> = grid.split_ascii_whitespace().collect();
    let at = [4, 5, 6].map(|i| words[i].parse().unwrap());
    let robot = crate::robot::active();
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
    let parse = |extra: Vec<OsString>| config_from(args.iter().map(OsString::from)
        .chain([file.clone().into_os_string()]).chain(extra)).map(|(config, _)| config);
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
    assert_eq!(crate::sil::native::SceneSpec::parse(&scene.scene).unwrap().ground, *ground);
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
    // The app asks the same through the C ABI.
    unsafe extern "C" fn collect(user: *mut c_void, bytes: *const u8, len: usize) {
        let out = unsafe { &mut *user.cast::<Vec<u8>>() };
        out.extend_from_slice(unsafe { std::slice::from_raw_parts(bytes, len) });
    }
    let path = std::ffi::CString::new(json.to_str().unwrap()).unwrap();
    for (member, suffix) in [
        ("", ""),
        (r#","magneticFieldUt":[12.5,0,-42]"#, " magneticFieldUt=12.5,0,-42"),
    ] {
        std::fs::write(&json, format!(r#"{{"width":1,"height":1,"cell":1,"grid":".","mesh":"h.mesh"{member}}}"#)).unwrap();
        let mut out = Vec::new();
        let status = unsafe { sweepersim_native_scene_command_v1(path.as_ptr(), Some(collect), (&mut out as *mut Vec<u8>).cast()) };
        assert_eq!((status, String::from_utf8(out).unwrap()), (OK, format!("lidar 1 1 1 0 0 0 . 0 0 0 0 mesh={base}h.mesh{suffix}")));
    }
    let missing = std::ffi::CString::new(dir.join("none.json").to_str().unwrap()).unwrap();
    let mut out = Vec::new();
    let status = unsafe { sweepersim_native_scene_command_v1(missing.as_ptr(), Some(collect), (&mut out as *mut Vec<u8>).cast()) };
    assert_eq!(status, ERROR);
    assert!(String::from_utf8(out).unwrap().contains("none.json"));
    let mut out = Vec::new();
    let status = unsafe { sweepersim_native_scene_command_v1(ptr::null(), Some(collect), (&mut out as *mut Vec<u8>).cast()) };
    assert_eq!((status, String::from_utf8(out).unwrap()), (ERROR, "missing scenePath".to_string()));
    assert_eq!(unsafe { sweepersim_native_scene_command_v1(path.as_ptr(), None, ptr::null_mut()) }, ERROR);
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
