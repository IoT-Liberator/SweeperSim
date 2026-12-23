// SPDX-License-Identifier: Apache-2.0
//! Compare two local transports using the actual release artifacts.
mod library;
use library::Library;
use std::{
    env,
    ffi::{c_char, c_void, CString},
    io::{Read, Write},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    ptr,
    sync::Barrier,
};
use sweepersim_fw_kernel::{
    abi::{Actuation, Sensors, DIRECT, MCU, NAVIGATION},
    stream, Board,
};

type Ctx = *mut c_void;
macro_rules! symbol {
    ($lib:expr, $name:expr, $sig:ty) => {{
        // SAFETY: signatures below match the public native ABI, library kept
        // open across the last call, no pointer escapes.
        unsafe { std::mem::transmute::<Ctx, $sig>($lib.address($name)) }
    }};
}
fn library(dir: &Path, name: &str) -> PathBuf {
    dir.join(format!(
        "{}{}{}",
        env::consts::DLL_PREFIX,
        name,
        env::consts::DLL_SUFFIX
    ))
}

// Independent little-endian fixture at the published stream offsets.
fn vector(i: u64) -> [u8; stream::FRAME_BYTES] {
    let mut b = [0; stream::FRAME_BYTES];
    b[0..4].copy_from_slice(&1u32.to_le_bytes());
    b[4..8].copy_from_slice(&400u32.to_le_bytes());
    b[8..16].copy_from_slice(&(i * 72_000).to_le_bytes());
    b[16..24].copy_from_slice(&0.001f64.to_le_bytes());
    b[400..404].copy_from_slice(&1u32.to_le_bytes());
    b[404..408].copy_from_slice(&48u32.to_le_bytes());
    match i {
        1 | 2 => b[124] = 1, // held Start
        3 => {
            b[132] = 1;
            b[144..152].copy_from_slice(&(i * 72_000).to_le_bytes());
            b[152..156].copy_from_slice(&7u32.to_le_bytes());
            b[160..168].copy_from_slice(&0.11f64.to_le_bytes());
            b[168..176].copy_from_slice(&0.1f64.to_le_bytes());
        }
        4 => b[120] = 1, // cliff
        5 => b[124] = 2, // stop
        6 | 7 => {
            b[408] = 2;
            b[432..440].copy_from_slice(&0.15f64.to_le_bytes());
            b[440..448].copy_from_slice(&0.4f64.to_le_bytes());
            if i == 7 {
                b[116] = 1;
            }
        }
        _ => {}
    }
    b
}
fn transport(dir: &Path, name: &str, board: Board) {
    let lib = Library::open(&library(dir, &format!("sweepersim_fw_{name}")));
    let id = symbol!(lib, c"sweepersim_fw_profile_v1", extern "C" fn() -> u32);
    let create = symbol!(lib, c"s50_sil_v1_create", extern "C" fn(u32, u32) -> Ctx);
    let advance = symbol!(
        lib,
        c"s50_sil_v1_step",
        unsafe extern "C" fn(Ctx, *const Sensors, *const Actuation, *mut Actuation) -> i32
    );
    let destroy = symbol!(lib, c"s50_sil_v1_destroy", unsafe extern "C" fn(Ctx));
    assert_eq!(id(), board.profile().id);
    assert_eq!(create(2, DIRECT), ptr::null_mut());
    let ap = create(1, board.profile().topology.ap_role());
    let drive = create(1, MCU);
    assert!(!ap.is_null());
    assert_eq!(drive.is_null(), board == Board::K10);
    if board == Board::K10 {
        assert!(create(1, NAVIGATION).is_null())
    } else {
        assert!(create(1, DIRECT).is_null())
    }
    let mut child = Command::new(dir.join(format!(
        "sweepersim-controller-{name}{}",
        env::consts::EXE_SUFFIX
    )))
    .stdin(Stdio::piped())
    .stdout(Stdio::piped())
    .spawn()
    .unwrap();
    let mut tx = child.stdin.take().unwrap();
    let mut rx = child.stdout.take().unwrap();
    for i in 0..8 {
        let frame = vector(i);
        let (s, r) = stream::decode(&frame).unwrap();
        assert_eq!(frame, stream::encode_frame(&s, &r));
        let step = |ctx, input: &Actuation| {
            let mut out = Actuation::default();
            assert_eq!(unsafe { advance(ctx, &s, input, &mut out) }, 0);
            out
        };
        let ap_result = step(ap, &r);
        let reply = if drive.is_null() {
            ap_result
        } else {
            step(drive, &ap_result)
        };
        tx.write_all(&frame).unwrap();
        let mut wire = [0u8; 48];
        rx.read_exact(&mut wire).unwrap();
        assert_eq!(wire, stream::encode(&reply));
        assert_eq!(u32::from_le_bytes(wire[0..4].try_into().unwrap()), 1);
        assert_eq!(u32::from_le_bytes(wire[4..8].try_into().unwrap()), 48);
        let [l, r] = [16, 24].map(|n| f64::from_le_bytes(wire[n..n + 8].try_into().unwrap()));
        assert!(
            match i {
                1 | 2 => l > 0. && r == l,
                3 => l * r < 0.,
                4 => l < 0. && r < 0.,
                6 => r > l && l > 0.,
                _ => l == 0. && r == 0.,
            },
            "{name} cycle {i} duties {l} {r}"
        );
    }
    drop(tx);
    assert!(child.wait().unwrap().success());
    unsafe {
        destroy(ap);
        if !drive.is_null() {
            destroy(drive)
        }
    }
    println!("{name}: 8/8 stream and plugin outputs byte-identical");
}

type Sink = unsafe extern "C" fn(Ctx, *const u8, usize);
unsafe extern "C" fn collect(user: Ctx, data: *const u8, n: usize) {
    let out = unsafe { &mut *user.cast::<Vec<u8>>() };
    out.extend_from_slice(unsafe { std::slice::from_raw_parts(data, n) });
}

fn run(dir: &Path, name: &str, robot: &str, barrier: Option<&Barrier>) -> String {
    let lib = Library::open(&library(dir, "sweepersim_engine"));
    let create = symbol!(lib, c"sweepersim_native_create_v1", extern "C" fn() -> Ctx);
    let choose = symbol!(
        lib,
        c"sweepersim_native_sil_robot_v1",
        unsafe extern "C" fn(Ctx, *const c_char) -> i32
    );
    let send = symbol!(
        lib,
        c"sweepersim_native_send_v1",
        unsafe extern "C" fn(Ctx, *const u8, usize) -> i32
    );
    let go = symbol!(
        lib,
        c"sweepersim_native_run_sil_v1",
        unsafe extern "C" fn(
            Ctx,
            *const c_char,
            *const c_char,
            *const c_char,
            f64,
            Sink,
            Ctx,
        ) -> i32
    );
    let free = symbol!(lib, c"sweepersim_native_free_v1", unsafe extern "C" fn(Ctx));
    let ctx = create();
    assert!(!ctx.is_null());
    let model = CString::new(robot).unwrap();
    let library_path = library(dir, &format!("sweepersim_fw_{name}"));
    let path = CString::new(library_path.to_str().unwrap()).unwrap();
    let mcu = if name == "s50" {
        path.as_ptr()
    } else {
        ptr::null()
    };
    let scene = CString::new(format!("lidar 40 40 0.1 2 2 0 {}", ".".repeat(1600))).unwrap();
    let mut bytes = Vec::new();
    unsafe {
        assert_eq!(choose(ctx, model.as_ptr()), 0);
        for command in ["speed 8", "key A 150"] {
            assert_eq!(send(ctx, command.as_ptr(), command.len()), 0);
        }
        if let Some(b) = barrier {
            b.wait();
        }
        let rc = go(
            ctx,
            mcu,
            path.as_ptr(),
            scene.as_ptr(),
            0.6,
            collect,
            (&mut bytes as *mut Vec<u8>).cast(),
        );
        free(ctx);
        assert_eq!(rc, 0, "{}", String::from_utf8_lossy(&bytes));
    }
    let text = String::from_utf8(bytes).unwrap();
    let last = text
        .lines()
        .filter(|l| l.starts_with("POSE "))
        .last()
        .unwrap();
    let x: f64 = last.split_whitespace().nth(1).unwrap()[2..]
        .parse()
        .unwrap();
    assert!(x > 0.0, "no motion: {last}");
    let upper = 359;
    let mut seen = vec![false; upper + 1];
    for line in text.lines().filter_map(|s| s.strip_prefix("SCAN_RAYS [")) {
        for row in line.split('[').skip(1) {
            let bin: usize = row.split(',').nth(1).unwrap().parse().unwrap();
            seen[bin] = true;
        }
    }
    assert!(seen.iter().all(|v| *v));
    println!("{name} max bin {upper} {last}");
    text
}

fn main() {
    let dir = env::args_os()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| env::current_exe().unwrap().parent().unwrap().to_owned());
    transport(&dir, "s50", Board::S50);
    let solo = run(&dir, "s50", "roborock_s50", None);
    let b = Barrier::new(2);
    std::thread::scope(|scope| {
        let first = scope.spawn(|| run(&dir, "s50", "roborock_s50", Some(&b)));
        let second = scope.spawn(|| run(&dir, "s50", "roborock_s50", Some(&b)));
        assert_eq!(first.join().unwrap().as_bytes(), solo.as_bytes());
        assert_eq!(second.join().unwrap().as_bytes(), solo.as_bytes());
    });
    println!("PASS simultaneous S50 native ABI sessions match the solo run");
}
