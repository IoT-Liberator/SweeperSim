// SPDX-License-Identifier: Apache-2.0
//! End-to-end processor slot checks. Build the public demos first as described
//! in firmware/README.md. No Linux, worker, device or vendor files are used.
#![cfg(any(target_os = "macos", target_os = "linux", windows))]
use std::{
    env, fs,
    path::{Path, PathBuf},
    process::Command,
    sync::atomic::{AtomicU32, Ordering},
};

struct Scratch(PathBuf);
impl Scratch {
    fn new() -> Self {
        // The tests run side by side in one process, so a clock is not enough.
        static NEXT: AtomicU32 = AtomicU32::new(0);
        let path = env::temp_dir().join(format!(
            "sweepersim-nodes-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir(&path).unwrap();
        Self(path)
    }
}
impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

/// Our entire F103 image. Boot on the default HSI, enable USART2 and
/// echo each received character. No startup text, actuator or OS.
fn echo() -> Vec<u8> {
    let mut image = 0x2001_0000u32.to_le_bytes().to_vec();
    image.extend(0x0800_0009u32.to_le_bytes());
    for op in [
        0x4806u16, // ldr r0, =APB1ENR
        0x4907,    // ldr r1, =USART2EN
        0x6001,    // str r1, [r0]
        0x4807,    // ldr r0, =USART2
        0x2107,    // movs r1, #7
        0x6081,    // str r1, [r0, #8] (BRR)
        0x4906,    // ldr r1, =UE|TE|RE
        0x60c1,    // str r1, [r0, #12]
        0x6801,    // poll: ldr r1, [r0] (SR)
        0x0689,    // lsls r1, r1, #26 (RXNE into sign)
        0xd5fc,    // bpl poll
        0x6841,    // ldr r1, [r0, #4]
        0x6041,    // str r1, [r0, #4]
        0xe7f9,    // b poll
    ] {
        image.extend(op.to_le_bytes());
    }
    for reg in [0x4002_101cu32, 1 << 17, 0x4000_4400, 0x200c] {
        image.extend(reg.to_le_bytes());
    }
    image
}

fn plugin(name: &str) -> PathBuf {
    let dir = env::var_os("SWEEPERSIM_NODE_EXAMPLE_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            Path::new(env!("CARGO_BIN_EXE_sweepersim"))
                .parent()
                .unwrap()
                .to_path_buf()
        });
    dir.join(format!(
        "{}{}{}",
        env::consts::DLL_PREFIX,
        name,
        env::consts::DLL_SUFFIX
    ))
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
        assert_eq!(demo, s50_protocol::encode(&[0xed, 1, 1]));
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

// Link the C ABI from the same runtime as the desktop. Every launch here
// uses a local AP so a failed path selection must never find Linux assets.
#[test]
#[ignore = "build the firmware workspace examples"]
fn board_abi_inherits_each_unused_argument_independently() {
    use std::{
        ffi::{c_char, c_void, CString},
        ptr::null,
    };
    extern "C" {
        fn sweepersim_native_create_v1() -> *mut c_void;
        fn sweepersim_native_free_v1(ctx: *mut c_void);
        fn sweepersim_native_board_robot_v1(ctx: *mut c_void, name: *const c_char) -> i32;
        fn sweepersim_native_processor_v1(
            ctx: *mut c_void,
            role: u32,
            kind: u32,
            path: *const c_char,
        ) -> i32;
        fn sweepersim_native_run_options_v1(ctx: *mut c_void, power: u32, worker: *const c_char) -> i32;
        fn sweepersim_native_run_oem_v1(
            ctx: *mut c_void,
            root: *const c_char,
            kernel: *const c_char,
            firmware: *const c_char,
            scene: *const c_char,
            unicorn: *const c_char,
            shim: *const c_char,
            seconds: f64,
            auto_clean: i32,
            output: unsafe extern "C" fn(*mut c_void, *const u8, usize),
            user: *mut c_void,
        ) -> i32;
    }
    unsafe extern "C" fn collect(user: *mut c_void, data: *const u8, count: usize) {
        unsafe {
            (*user.cast::<Vec<u8>>()).extend_from_slice(std::slice::from_raw_parts(data, count))
        }
    }
    let scene = CString::new(format!("lidar 40 40 0.1 2 2 0 {}", ".".repeat(1600))).unwrap();
    let tmp = Scratch::new();
    let image = tmp.0.join("echo.bin");
    fs::write(&image, echo()).unwrap();
    let cpath = |p: &Path| CString::new(p.to_str().unwrap()).unwrap();
    let image = cpath(&image);
    let foreign_default = env::var_os("SWEEPERSIM_TEST_FOREIGN_DEFAULT").is_some();
    if !foreign_default {
        // A separate process exercises the launcher default without mutating
        // env in this test process. There is only one running board at a time.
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
            if foreign_default && !explicit {
                assert_eq!(status, 1);
                assert!(text.contains("not a built-in model"), "{text}");
                sweepersim_native_free_v1(session);
                continue;
            }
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
