// SPDX-License-Identifier: Apache-2.0
//! Register libraries in the processor slots, with the two of
//! `tests/registers`. No Linux, worker, device or vendor files are used.
#[path = "common/abi.rs"]
mod abi;
#[path = "common/echo.rs"]
mod echo_image;
#[path = "common/files.rs"]
mod files;
use abi::*;
use echo_image::echo;
use files::Scratch;
use std::{
    env, fs,
    path::{Path, PathBuf},
    process::Command,
    time::{Duration, Instant},
};

fn library_file(name: &str) -> PathBuf {
    let dir = env::var_os("SWEEPERSIM_REGISTERS_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            Path::new(env!("CARGO_BIN_EXE_sweepersim"))
                .parent()
                .unwrap()
                .to_path_buf()
        });
    files::built(&dir, name)
}

fn command() -> Command {
    let mut c = Command::new(env!("CARGO_BIN_EXE_sweepersim"));
    c.args(["run", "--robot", "roborock_s50", "--scene"])
        .arg(
            Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../scenes/room.json"),
        )
        // An end between two of the board's slices.
        .args(["--trace", "--for", "1250100us"])
        .env("SWEEPERSIM_UNICORN_WORKER", "no-worker-needed");
    c
}

/// The arguments that put a register library into `slot`.
fn registers(slot: &str, file: &Path) -> [String; 2] {
    ["--processor".into(), format!("{slot}=registers:{}", file.display())]
}

/// What drives the microcontroller: a register library, or a raw image.
enum Mcu<'a> {
    Library(&'a Path),
    Image(&'a Path),
}

fn run(ap: &Path, mcu: Mcu, sync: &str) -> String {
    let scratch = Scratch::new();
    let raw = scratch.0.join("observer.txt");
    let mcu = match mcu {
        Mcu::Library(file) => registers("mcu", file),
        Mcu::Image(file) => ["--custom-firmware".into(), file.display().to_string()],
    };
    let result = command()
        .args(registers("ap", ap))
        .args(mcu)
        .args(["--sync", sync, "--observer-text"])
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
    // A finished run stands exactly at the time asked for, not at the slice
    // past it.
    let summary = events.lines().last().unwrap();
    assert!(summary.contains(r#""committed_ns":1250100000,"#), "{summary}");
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
fn two_processor_libraries_and_a_real_thumb_echo() {
    let temp = Scratch::new();
    let ap = library_file("s50_ap_registers");
    let mcu = library_file("s50_mcu_registers");
    let frame = temp.0.join("echo.bin");
    fs::write(&frame, echo()).unwrap();
    let mut baseline = None;
    for sync in ["serial", "parallel"] {
        let text = run(&ap, Mcu::Library(&mcu), sync);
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
    let text = run(&ap, Mcu::Image(&frame), "serial");
    let rx = trace(&text, 3);
    let tx = trace(&text, 2);
    assert_eq!(rx.len(), 6);
    assert_eq!(rx.len(), tx.len());
    assert!(rx.iter().zip(tx).all(|(r, t)| r.0 < t.0 && r.1 == t.1));
    assert!(trace(&text, 6).is_empty() && trace(&text, 7).is_empty());
    let wrong = command()
        .args(registers("ap", &mcu))
        .args(registers("mcu", &ap))
        .output()
        .unwrap();
    assert_eq!(wrong.status.code(), Some(3));
    assert!(String::from_utf8_lossy(&wrong.stderr).contains("unsupported processor profile"));
}

/// What a parallel run of the two libraries records, without the lines that
/// carry host time, and how long it took. `slow` delays one half's thread.
fn recording(ap: &Path, mcu: &Path, slow: Option<&str>) -> (Vec<String>, Duration) {
    let scratch = Scratch::new();
    let raw = scratch.0.join("observer.txt");
    let mut run = command();
    run.args(registers("ap", ap)).args(registers("mcu", mcu)).args(["--sync", "parallel", "--observer-text"]).arg(&raw);
    if let Some(half) = slow {
        run.env(format!("SWEEPERSIM_TEST_{half}_DELAY_US"), "2000");
    }
    let began = Instant::now();
    let result = run.output().unwrap();
    let took = began.elapsed();
    assert!(result.status.success(), "{}", String::from_utf8_lossy(&result.stderr));
    let events = String::from_utf8(result.stdout).unwrap();
    let text = fs::read_to_string(raw).unwrap();
    let host = ["CORE ", "CLOCK ", "IPC ", "SYNC ", "CPU "];
    let events = events.lines().filter(|line| {
        !line.starts_with(r#"{"record":"summary""#) && !host.iter().any(|h| line.contains(&format!(r#""text":"{h}"#)))
    });
    let text = text.lines().filter(|line| !host.iter().any(|h| line.starts_with(h)));
    (events.chain(text).map(str::to_owned).collect(), took)
}

#[test]
fn order_survives_a_slow_thread() {
    let ap = library_file("s50_ap_registers");
    let mcu = library_file("s50_mcu_registers");
    let (quick, _) = recording(&ap, &mcu, None);
    assert!(quick.iter().any(|line| line.starts_with("MCU_EVENTS [")));
    for half in ["AP", "MCU"] {
        let (slow, took) = recording(&ap, &mcu, Some(half));
        // 1.25 s of the half's time, 2 ms of host time every 4 ms of it.
        assert!(took >= Duration::from_millis(500), "the delay did not take: {half} {took:?}");
        let differs = quick.iter().zip(&slow).position(|(a, b)| a != b);
        assert_eq!(differs.map(|at| (&quick[at], &slow[at])), None, "slow {half}");
        assert_eq!(slow.len(), quick.len(), "slow {half}");
    }
}

#[test]
fn cli_rejects_conflicting_slot_owners_before_loading_any_artifact() {
    for extra in [
        ["--root", "dir"],
        ["--firmware", "a"],
        ["--navigation-library", "b"],
    ] {
        let rejected = command()
            .args(["--processor", "ap=registers:a", "--processor", "mcu=registers:b"])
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
            let ap = sweepersim_engine::registers::AP;
            let mcu = sweepersim_engine::registers::MCU;
            assert_eq!(
                sweepersim_native_processor_v1(
                    session,
                    ap,
                    2,
                    cpath(&library_file("s50_ap_registers")).as_ptr()
                ),
                0
            );
            let path = if kind == 2 {
                cpath(&library_file("s50_mcu_registers"))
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
        let ap = sweepersim_engine::registers::AP;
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

/// The free image says nothing about itself: that it has turned its serial link
/// to the Linux processor on is what makes it ready.
#[test]
fn firmware_without_a_banner_runs() {
    let image = echo();
    let mut bytes = Vec::new();
    unsafe {
        let session = sweepersim_native_create_v1();
        for command in ["step 720000", "quit"] {
            assert_eq!(sweepersim_native_send_v1(session, command.as_ptr(), command.len()), 0);
        }
        let out = (&mut bytes as *mut Vec<u8>).cast();
        let status = sweepersim_native_run_bench_v1(session, image.as_ptr(), image.len(), 64, collect, out);
        sweepersim_native_free_v1(session);
        assert_eq!(status, 0);
    }
    let text = String::from_utf8(bytes).unwrap();
    assert!(text.contains("\"ready\":true") && text.contains("\"error\":null"), "{text}");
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
fn two_robots_in_turn() {
    use sweepersim_engine::{host::EngineHost, session::*};
    let temp = Scratch::new();
    let edited = temp.0.join("edited.sdf");
    let sdf = include_str!("../../../robots/s50/robot.sdf");
    fs::write(&edited, sdf.replace("</sdf>", "<!-- edited -->\n</sdf>")).unwrap();
    let slot = |name: &str| SlotImage::RegisterLibrary { path: library_file(name) };
    let host = EngineHost::new(Default::default());
    for sdf in [PathBuf::from("builtin:roborock_s50"), edited] {
        let config = SessionConfig {
            robot: RobotModel { id: "roborock_s50".into(), sdf, model_config: None },
            scene: SceneConfig {
                asset: Path::new(env!("CARGO_MANIFEST_DIR"))
                    .join("../../scenes/room.json"),
                start: StartPose::Dock,
            },
            slots: [("ap", "s50_ap_registers"), ("mcu", "s50_mcu_registers")]
                .map(|(id, name)| (SlotId(id.into()), slot(name)))
                .into(),
            seed: 0,
            pace: Pace::Maximum,
            coupling: Coupling::Parallel,
            recording: RecordingConfig {
                max_trace_bytes: std::num::NonZeroU64::new(1 << 20).unwrap(),
                signal_interval: None,
            },
            battery_soc: None,
            board: Default::default(),
            libraries: Default::default(),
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
fn a_robot_nobody_named() {
    let temp = Scratch::new();
    let image = temp.0.join("echo.bin");
    fs::write(&image, echo()).unwrap();
    let (mcu, ap) = (library_file("s50_mcu_registers"), library_file("s50_ap_registers"));
    let sdf = include_str!("../../../robots/s50/robot.sdf")
        .replace("<model name=\"roborock_s50\">", "<model name=\"nobody\">");
    let run_text = |name: &str, text: &str, slots: &[String]| {
        let robot = temp.0.join(format!("{name}.sdf"));
        fs::write(&robot, text).unwrap();
        let out = Command::new(env!("CARGO_BIN_EXE_sweepersim"))
            .args(["run", "--for", "100ms", "--robot"])
            .arg(&robot)
            .arg("--scene")
            .arg(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/room.json"))
            .args(slots)
            .output()
            .unwrap();
        (out.status.code(), String::from_utf8_lossy(&out.stderr).into_owned())
    };
    let run = |coupling: &str, slots: &[String]| {
        let text = sdf.replace("tightly_coupled=\"false\"", &format!("tightly_coupled=\"{coupling}\""));
        run_text(coupling, &text, slots)
    };
    let firmware = ["--processor".into(), format!("all=library:{}", library_file("minimal_universal").display())];
    let both = |ap_slot: &str, mcu_slot: &str| [registers(ap_slot, &ap), registers(mcu_slot, &mcu)].concat();
    let mixed = |ap_slot: &str| {
        let image = ["--custom-firmware".to_string(), image.display().to_string()];
        [registers(ap_slot, &ap), image].concat()
    };
    for coupling in ["false", "true", "unknown"] {
        for slots in [firmware.to_vec(), both("ap", "mcu")] {
            let (code, said) = run(coupling, &slots);
            assert_eq!(code, Some(0), "{coupling}: {said}");
        }
    }
    let (code, said) = run("false", &mixed("ap"));
    assert_eq!(code, Some(0), "{said}");
    for coupling in ["true", "unknown"] {
        let (code, said) = run(coupling, &mixed("ap"));
        assert_eq!(code, Some(2), "{said}");
        assert!(said.contains("[tightly_coupled]"), "{said}");
    }
    // The slot names are the description's, on the emulated board too.
    let renamed = sdf
        .replace("sim:processor name=\"ap\"", "sim:processor name=\"linux\"")
        .replace("sim:processor name=\"mcu\"", "sim:processor name=\"motors\"").replace(">mcu:", ">motors:").replace("processor=\"mcu\"", "processor=\"motors\"").replace("processor=\"ap\"", "processor=\"linux\"");
    for slots in [both("linux", "motors"), mixed("linux")] {
        let (code, said) = run_text("renamed", &renamed, &slots);
        assert_eq!(code, Some(0), "{said}");
    }

    // What is missing, and the options that give it.
    let (code, said) = run("false", &registers("ap", &ap));
    assert_eq!(code, Some(2), "{said}");
    assert!(said.contains("Nothing is given for the MCU (slot mcu). [processor_missing]; give --processor or --firmware"), "{said}");
}

/// A library given as the other kind is named for what it is, and one with the
/// names used before is told what changed.
#[test]
fn a_library_is_named_for_what_it_is() {
    let temp = Scratch::new();
    let old = temp.0.join(format!("old{}", env::consts::DLL_SUFFIX));
    let source = temp.0.join("old.c");
    fs::write(
        &source,
        "#include \"sweepersim_firmware.h\"\nSWEEPERSIM_EXPORT int sweepersim_node_v1_supports(void) { return 1; }\n",
    )
    .unwrap();
    files::compile_c_library(&source, &old);
    let (registers_library, firmware) = (library_file("s50_mcu_registers"), library_file("minimal_universal"));
    let said = |slot: &str, kind: &str, file: &Path| {
        let out = command()
            .arg("--processor")
            .arg(format!("{slot}={kind}:{}", file.display()))
            .output()
            .unwrap();
        String::from_utf8_lossy(&out.stderr).into_owned()
    };
    let file = registers_library.display();
    let text = said("all", "library", &registers_library);
    assert!(text.contains(&format!("{file} is a register library: give it as registers:{file}.")), "{text}");
    let echo_bin = temp.0.join("echo.bin");
    fs::write(&echo_bin, echo()).unwrap();
    let alone = |file: &Path| {
        let out = command()
            .args(registers("ap", file))
            .arg("--custom-firmware")
            .arg(&echo_bin)
            .output()
            .unwrap();
        String::from_utf8_lossy(&out.stderr).into_owned()
    };
    let text = alone(&firmware);
    assert!(text.contains("is a firmware library: give it as library:"), "{text}");
    let text = alone(&old);
    assert!(text.contains("is a register library with names that SweeperSim no longer has"), "{text}");
}

unsafe extern "C" fn keep(user: Ctx, bytes: *const u8, len: usize) {
    let out = unsafe { &mut *user.cast::<Vec<u8>>() };
    out.extend_from_slice(unsafe { std::slice::from_raw_parts(bytes, len) });
}

/// A robot that fails while it takes an input fails its run: an MCU that never
/// gets ready cannot take a panel key.
#[test]
fn a_press_that_fails_the_board_fails_the_run() {
    let temp = Scratch::new();
    // Reset vectors and a branch to itself.
    let idle = temp.0.join("idle.bin");
    fs::write(&idle, [0x00, 0x00, 0x01, 0x20, 0x09, 0x00, 0x00, 0x08, 0xfe, 0xe7]).unwrap();
    let cpath = |p: &Path| std::ffi::CString::new(p.to_str().unwrap()).unwrap();
    let scene = std::ffi::CString::new("lidar 1 1 4 2 2 0 .").unwrap();
    let mut bytes = Vec::<u8>::new();
    let status = unsafe {
        let session = sweepersim_native_create_v1();
        let ap = sweepersim_engine::registers::AP;
        let library = cpath(&library_file("s50_ap_registers"));
        assert_eq!(sweepersim_native_processor_v1(session, ap, 2, library.as_ptr()), 0);
        for line in ["pause", "key A", "resume", "quit"] {
            assert_eq!(sweepersim_native_send_v1(session, line.as_ptr(), line.len()), 0);
        }
        let status = sweepersim_native_run_oem_v1(
            session,
            std::ptr::null(),
            std::ptr::null(),
            cpath(&idle).as_ptr(),
            scene.as_ptr(),
            std::ptr::null(),
            std::ptr::null(),
            0.5,
            0,
            keep,
            (&mut bytes as *mut Vec<u8>).cast(),
        );
        sweepersim_native_free_v1(session);
        status
    };
    let text = String::from_utf8(bytes).unwrap();
    assert!(text.contains("R16_NATIVE_ERROR the MCU was not ready when the link opened"), "{text}");
    assert_eq!(status, 1, "{text}");
}
