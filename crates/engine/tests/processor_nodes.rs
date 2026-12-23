// SPDX-License-Identifier: Apache-2.0
//! End-to-end processor slot checks. Build the public demos first as described
//! in firmware/README.md. No Linux, worker, device or vendor files are used.
#[path = "common/abi.rs"]
mod abi;
#[path = "common/echo.rs"]
mod echo_image;
#[path = "common/files.rs"]
#[allow(dead_code)] // not every test uses every helper
mod files;
use abi::*;
use echo_image::echo;
use files::Scratch;
use std::{
    env, fs,
    path::{Path, PathBuf},
    process::Command,
};

fn plugin(name: &str) -> PathBuf {
    let dir = env::var_os("SWEEPERSIM_NODE_EXAMPLE_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            Path::new(env!("CARGO_BIN_EXE_sweepersim"))
                .parent()
                .unwrap()
                .to_path_buf()
        });
    files::library(&dir, name)
}

fn command() -> Command {
    let mut c = Command::new(env!("CARGO_BIN_EXE_sweepersim"));
    c.args(["run", "--robot", "roborock_s50", "--scene"])
        .arg(
            Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../examples/native-firmware/scenes/room.json"),
        )
        .args(["--trace", "--for", "1250ms"])
        .env("SWEEPERSIM_UNICORN_WORKER", "no-worker-needed");
    c
}

fn run(ap: &Path, mode: &str, mcu: &Path, sync: &str) -> String {
    let scratch = Scratch::new();
    let raw = scratch.0.join("observer.txt");
    let result = command()
        .arg("--ap-node")
        .arg(ap)
        .arg(mode)
        .arg(mcu)
        .args(["--sync", sync, "--legacy-text"])
        .arg(&raw)
        .output()
        .unwrap();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    let text = fs::read_to_string(raw).unwrap();
    let committed = text
        .split_once("\"mcu_committed_ticks\": ")
        .unwrap()
        .1
        .split(',')
        .next()
        .unwrap();
    let events = String::from_utf8(result.stdout).unwrap();
    assert!(events
        .lines()
        .last()
        .unwrap()
        .contains(&format!(r#""mcu":{{"ticks":{committed},"hz":72000000"#)));
    text
}

fn trace(text: &str, channel: u64) -> Vec<(u64, u64)> {
    text.lines()
        .filter_map(|line| line.strip_prefix("MCU_EVENTS [["))
        .flat_map(|line| line.trim_end_matches(']').split("],["))
        .filter_map(|event| {
            let mut fields = event.split(',').map(|s| s.parse::<u64>().unwrap());
            let tick = fields.next().unwrap();
            (fields.next().unwrap() == channel).then(|| (tick, fields.next().unwrap()))
        })
        .collect()
}

#[test]
#[ignore = "build the firmware workspace examples"]
fn two_processor_libraries_and_a_real_thumb_echo() {
    let temp = Scratch::new();
    let ap = plugin("sweepersim_node_s50_ap");
    let mcu = plugin("sweepersim_fw_s50");
    let frame = temp.0.join("echo.bin");
    fs::write(&frame, echo()).unwrap();
    let mut baseline = None;
    for sync in ["serial", "parallel"] {
        let text = run(&ap, "--mcu-node", &mcu, sync);
        assert!(text.contains("UART2 AP_TX=28 MCU_TX=7 pending=0 AP_pending=0"));
        let rx = trace(&text, 3);
        assert_eq!(rx.len(), 28);
        assert!(rx.windows(2).all(|p| p[1].0 - p[0].0 >= 625));
        let tx = trace(&text, 2);
        let demo: Vec<_> = tx.iter().map(|(_, b)| *b as u8).collect();
        assert_eq!(demo, sweepersim_s50_serial_link::encode(&[0xed, 1, 1]));
        assert!(rx[6].0 >= tx[0].0 + 7 * 625);
        for side in [6, 7] {
            let e = trace(&text, side);
            assert!(!e.is_empty());
            assert!(e.last().unwrap().0 < 180_000_000 + 72_000_000);
        }
        let x: Vec<f64> = text
            .lines()
            .filter_map(|s| s.strip_prefix("POSE x="))
            .map(|s| s.split_ascii_whitespace().next().unwrap().parse().unwrap())
            .collect();
        assert!(x.len() >= 4 && x[1] > x[0] && x[x.len() - 2] == x[x.len() - 1]);
        assert!(text.contains("SCAN_RAYS ["));
        // The two schedulers may commit at different boundaries. Compare the
        // actual wire bytes and encoder edge counts, not rounded poses.
        let bytes = |channel| {
            trace(&text, channel)
                .into_iter()
                .map(|(_, b)| b)
                .collect::<Vec<_>>()
        };
        let observation = (
            bytes(2),
            bytes(3),
            trace(&text, 6).len(),
            trace(&text, 7).len(),
        );
        eprintln!(
            "{sync} wire={}/{} encoders={}/{} end_x={}",
            observation.0.len(),
            observation.1.len(),
            observation.2,
            observation.3,
            x.last().unwrap()
        );
        if let Some(serial) = baseline.replace(observation.clone()) {
            assert_eq!(observation, serial);
        }
    }
    let text = run(&ap, "--custom-firmware", &frame, "serial");
    let rx = trace(&text, 3);
    let tx = trace(&text, 2);
    assert_eq!(rx.len(), 6);
    assert_eq!(rx.len(), tx.len());
    assert!(rx.iter().zip(tx).all(|(r, t)| r.0 < t.0 && r.1 == t.1));
    assert!(trace(&text, 6).is_empty() && trace(&text, 7).is_empty());
    let wrong = command()
        .arg("--ap-node")
        .arg(&mcu)
        .arg("--mcu-node")
        .arg(&ap)
        .output()
        .unwrap();
    assert_eq!(wrong.status.code(), Some(3));
    assert!(String::from_utf8_lossy(&wrong.stderr).contains("unsupported processor profile"));
}

#[test]
fn cli_rejects_conflicting_slot_owners_before_loading_any_artifact() {
    for extra in [
        ["--root", "dir"],
        ["--firmware", "a"],
        ["--navigation-library", "b"],
    ] {
        let rejected = command()
            .args(["--ap-node", "a", "--mcu-node", "b"])
            .args(extra)
            .output()
            .unwrap();
        assert_eq!(rejected.status.code(), Some(2));
    }
}

unsafe extern "C" fn collect(user: *mut std::ffi::c_void, data: *const u8, count: usize) {
    unsafe { (*user.cast::<Vec<u8>>()).extend_from_slice(std::slice::from_raw_parts(data, count)) }
}

// Link the C ABI from the same runtime as the desktop. Every launch here
// uses a local AP so a failed path selection must never find Linux assets.
#[test]
#[ignore = "build the firmware workspace examples"]
fn board_abi_inherits_each_unused_argument_independently() {
    use std::{ffi::CString, ptr::null};
    let scene = CString::new(format!("lidar 40 40 0.1 2 2 0 {}", ".".repeat(1600))).unwrap();
    let tmp = Scratch::new();
    let image = tmp.0.join("echo.bin");
    fs::write(&image, echo()).unwrap();
    let cpath = |p: &Path| CString::new(p.to_str().unwrap()).unwrap();
    let image = cpath(&image);
    let foreign_default = env::var_os("SWEEPERSIM_TEST_FOREIGN_DEFAULT").is_some();
    if !foreign_default {
        // A separate process shows that the environment does not reach the
        // engine. There is only one running board at a time.
        let output = Command::new(env::current_exe().unwrap())
            .args([
                "--ignored",
                "--exact",
                "board_abi_inherits_each_unused_argument_independently",
            ])
            .env("SWEEPERSIM_TEST_FOREIGN_DEFAULT", "1")
            .env("SWEEPERSIM_ROBOT", "switchbot_k10_plus")
            .output()
            .unwrap();
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stdout)
        );
    }
    let sdf = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robots/s50/robot.sdf");
    let cases: &[(u32, bool)] = if foreign_default {
        &[(2, false), (2, true), (1, true), (2, false)]
    } else {
        &[(2, false), (1, false)]
    };
    for &(kind, explicit) in cases {
        let mut bytes = Vec::new();
        unsafe {
            let session = sweepersim_native_create_v1();
            if explicit {
                let model = if kind == 2 {
                    cpath(&sdf)
                } else {
                    CString::new("roborock_s50").unwrap()
                };
                assert_eq!(sweepersim_native_board_robot_v1(session, model.as_ptr()), 0);
                assert_eq!(
                    sweepersim_native_board_robot_v1(session, c"switchbot_k10_plus".as_ptr()),
                    1
                );
            }
            let ap = sweepersim_engine::nodes::AP;
            let mcu = sweepersim_engine::nodes::MCU;
            assert_eq!(
                sweepersim_native_processor_v1(
                    session,
                    ap,
                    2,
                    cpath(&plugin("sweepersim_node_s50_ap")).as_ptr()
                ),
                0
            );
            let path = if kind == 2 {
                cpath(&plugin("sweepersim_fw_s50"))
            } else {
                image.clone()
            };
            assert_eq!(
                sweepersim_native_processor_v1(session, mcu, kind, path.as_ptr()),
                0
            );
            drop(path);
            assert_eq!(sweepersim_native_run_options_v1(session, 0, null()), 0);
            assert_eq!(sweepersim_native_processor_v1(session, mcu, 7, image.as_ptr()), 1);
            let status = sweepersim_native_run_oem_v1(
                session,
                null(),
                null(),
                null(),
                scene.as_ptr(),
                null(),
                null(),
                0.7,
                0,
                collect,
                (&mut bytes as *mut Vec<u8>).cast(),
            );
            let text = String::from_utf8(bytes).unwrap();
            assert_eq!(status, 0, "{text}");
            assert!(
                text.contains(if kind == 2 {
                    "UART2 AP_TX=28 MCU_TX=7"
                } else {
                    "UART2 AP_TX=6 MCU_TX=6"
                }),
                "{text}"
            );
            assert_eq!(sweepersim_native_processor_v1(session, mcu, 0, null()), 3);
            assert_eq!(sweepersim_native_board_robot_v1(session, null()), 3);
            sweepersim_native_free_v1(session);
        }
    }
}

#[test]
#[ignore = "build the firmware workspace examples"]
fn a_renamed_s50_keeps_its_profile() {
    let temp = Scratch::new();
    let robot = temp.0.join("mine.sdf");
    let sdf = include_str!("../../../robots/s50/robot.sdf");
    let renamed = sdf.replace("<model name=\"roborock_s50\">", "<model name=\"my_s50\">");
    assert_ne!(renamed, sdf);
    fs::write(&robot, renamed).unwrap();
    let library = plugin("sweepersim_fw_s50");
    let result = Command::new(env!("CARGO_BIN_EXE_sweepersim"))
        .arg("run")
        .arg("--robot")
        .arg(&robot)
        .arg("--scene")
        .arg(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/native-firmware/scenes/room.json"))
        .arg("--navigation-library")
        .arg(&library)
        .arg("--mcu-library")
        .arg(&library)
        .args(["--for", "200ms"])
        .output()
        .unwrap();
    assert!(result.status.success(), "{}", String::from_utf8_lossy(&result.stderr));
}

#[test]
fn an_app_cannot_mix_the_processors_of_a_tightly_coupled_robot() {
    let temp = Scratch::new();
    let copy = temp.0.join("tight.sdf");
    let sdf = include_str!("../../../robots/s50/robot.sdf");
    fs::write(&copy, sdf.replace("tightly_coupled=\"false\"", "tightly_coupled=\"true\"")).unwrap();
    let cpath = |p: &Path| std::ffi::CString::new(p.to_str().unwrap()).unwrap();
    // Never loaded: the set is refused before anything boots.
    let library = cpath(&copy);
    let scene = c"lidar 4 4 0.5 1 1 0 ................";
    let mut bytes = Vec::new();
    unsafe {
        let session = sweepersim_native_create_v1();
        assert_eq!(sweepersim_native_board_robot_v1(session, cpath(&copy).as_ptr()), 0);
        let ap = sweepersim_engine::nodes::AP;
        assert_eq!(sweepersim_native_processor_v1(session, ap, 2, library.as_ptr()), 0);
        let null = std::ptr::null();
        let status = sweepersim_native_run_oem_v1(
            session, null, null, c"mcu.bin".as_ptr(), scene.as_ptr(), null, null, 0.1, 0, collect,
            (&mut bytes as *mut Vec<u8>).cast(),
        );
        assert_eq!(status, 1);
        sweepersim_native_free_v1(session);
    }
    let text = String::from_utf8(bytes).unwrap();
    assert!(text.contains("tightly coupled") && text.contains("[tightly_coupled]"), "{text}");
}

#[test]
fn a_bench_needs_a_chip_that_can_be_emulated() {
    let temp = Scratch::new();
    let copy = temp.0.join("other-chip.sdf");
    let sdf = include_str!("../../../robots/s50/robot.sdf");
    fs::write(&copy, sdf.replace("chip=\"STM32F103\"", "chip=\"GD32F103\"")).unwrap();
    let copy = std::ffi::CString::new(copy.to_str().unwrap()).unwrap();
    let image = echo();
    let mut bytes = Vec::new();
    unsafe {
        let session = sweepersim_native_create_v1();
        assert_eq!(sweepersim_native_board_robot_v1(session, copy.as_ptr()), 0);
        assert_eq!(sweepersim_native_send_v1(session, "quit".as_ptr(), 4), 0);
        let out = (&mut bytes as *mut Vec<u8>).cast();
        let status = sweepersim_native_run_bench_v1(session, image.as_ptr(), image.len(), 64, collect, out);
        sweepersim_native_free_v1(session);
        assert_eq!(status, 1);
    }
    let text = String::from_utf8(bytes).unwrap();
    assert!(text.contains("[chip_not_emulated]"), "{text}");
}

#[test]
fn a_bench_uses_the_robot_it_was_given() {
    let temp = Scratch::new();
    let sdf = include_str!("../../../robots/s50/robot.sdf");
    let (head, rest) = sdf.split_once("<sim:switches>").unwrap();
    let copy = temp.0.join("no-switches.sdf");
    fs::write(&copy, head.to_string() + rest.split_once("</sim:switches>").unwrap().1).unwrap();
    let copy = std::ffi::CString::new(copy.to_str().unwrap()).unwrap();
    let image = echo();
    let mut bytes = Vec::new();
    unsafe {
        let session = sweepersim_native_create_v1();
        assert_eq!(sweepersim_native_board_robot_v1(session, copy.as_ptr()), 0);
        for command in ["bin out", "quit"] {
            assert_eq!(sweepersim_native_send_v1(session, command.as_ptr(), command.len()), 0);
        }
        let out = (&mut bytes as *mut Vec<u8>).cast();
        sweepersim_native_run_bench_v1(session, image.as_ptr(), image.len(), 64, collect, out);
        sweepersim_native_free_v1(session);
    }
    let text = String::from_utf8(bytes).unwrap();
    assert!(text.contains("robot has no bin switch"), "{text}");
}

#[test]
#[ignore = "build the firmware workspace examples"]
fn two_robots_in_turn() {
    use sweepersim_engine::{host::EngineHost, session::*};
    let temp = Scratch::new();
    let edited = temp.0.join("edited.sdf");
    let sdf = include_str!("../../../robots/s50/robot.sdf");
    fs::write(&edited, sdf.replace("</sdf>", "<!-- edited -->\n</sdf>")).unwrap();
    let slot = |name: &str| SlotImage::ProcessorLibrary { path: plugin(name), abi_version: 1 };
    let host = EngineHost::new(Default::default());
    for sdf in [PathBuf::from("builtin:roborock_s50"), edited] {
        let config = SessionConfig {
            robot: RobotModel { id: "roborock_s50".into(), sdf, model_config: None },
            scene: SceneConfig {
                asset: Path::new(env!("CARGO_MANIFEST_DIR"))
                    .join("../../examples/native-firmware/scenes/room.json"),
                start: StartPose::Dock,
            },
            slots: [("ap", "sweepersim_node_s50_ap"), ("mcu", "sweepersim_fw_s50")]
                .map(|(id, name)| (SlotId(id.into()), slot(name)))
                .into(),
            seed: 0,
            pace: Pace::Maximum,
            coupling: Coupling::Parallel,
            recording: RecordingConfig {
                max_trace_bytes: std::num::NonZeroU64::new(1 << 20).unwrap(),
                signal_interval: None,
            },
            end: Some(VirtualTime(200_000_000)),
        };
        let session = host
            .create(SessionRole::Independent, CreateSession::Config(config))
            .unwrap();
        let key = session.info().unwrap().key;
        session.start(key).unwrap();
        host.destroy(key).unwrap();
    }
}

#[test]
#[ignore = "build the firmware workspace examples"]
fn a_robot_nobody_named() {
    let temp = Scratch::new();
    let image = temp.0.join("echo.bin");
    fs::write(&image, echo()).unwrap();
    let (library, ap) = (plugin("sweepersim_fw_s50"), plugin("sweepersim_node_s50_ap"));
    let sdf = include_str!("../../../robots/s50/robot.sdf")
        .replace("<model name=\"roborock_s50\">", "<model name=\"nobody\">");
    let run_text = |name: &str, text: &str, slots: [(&str, &Path); 2]| {
        let robot = temp.0.join(format!("{name}.sdf"));
        fs::write(&robot, text).unwrap();
        let mut command = Command::new(env!("CARGO_BIN_EXE_sweepersim"));
        command.args(["run", "--for", "100ms", "--robot"]).arg(&robot);
        command.arg("--scene").arg(
            Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../examples/native-firmware/scenes/room.json"),
        );
        for (flag, path) in slots {
            command.arg(flag).arg(path);
        }
        let out = command.output().unwrap();
        (out.status.code(), String::from_utf8_lossy(&out.stderr).into_owned())
    };
    let run = |coupling: &str, slots: [(&str, &Path); 2]| {
        let text = sdf.replace(
            "tightly_coupled=\"false\"",
            &format!("tightly_coupled=\"{coupling}\""),
        );
        run_text(coupling, &text, slots)
    };
    let libraries = [("--navigation-library", &*library), ("--mcu-library", &*library)];
    let nodes = [("--ap-node", &*ap), ("--mcu-node", &*library)];
    let mixed = [("--ap-node", &*ap), ("--custom-firmware", &*image)];
    for coupling in ["false", "true", "unknown"] {
        for slots in [libraries, nodes] {
            let (code, said) = run(coupling, slots);
            assert_eq!(code, Some(0), "{coupling}: {said}");
        }
    }
    let (code, said) = run("false", mixed);
    assert_eq!(code, Some(0), "{said}");
    for coupling in ["true", "unknown"] {
        let (code, said) = run(coupling, mixed);
        assert_eq!(code, Some(2), "{said}");
        assert!(said.contains("[tightly_coupled]"), "{said}");
    }
    // The slot names are the description's, on the emulated board too.
    for slots in [nodes, mixed] {
        let renamed = sdf
            .replace("sim:processor name=\"ap\"", "sim:processor name=\"linux\"")
            .replace("sim:processor name=\"mcu\"", "sim:processor name=\"motors\"").replace(">mcu:", ">motors:");
        let (code, said) = run_text("renamed", &renamed, slots);
        assert_eq!(code, Some(0), "{said}");
    }

    // What is missing, and the options that give it.
    let (code, said) = run("false", [("--ap-node", &*ap), ("--max-trace-bytes", Path::new("1000000"))]);
    assert_eq!(code, Some(2), "{said}");
    assert!(said.contains("Nothing is given for the MCU (slot mcu). [processor_missing]; give --mcu-library"), "{said}");
}
