// SPDX-License-Identifier: Apache-2.0
//! One run through the C functions the Mac app calls (`session.h`), on the
//! engine this is linked to, for `crates/compare-runs`. Text goes to stdout.
//!
//! same-call bench IMAGE SCENE
//! same-call firmware ROBOT LIBRARY SCENE SECONDS TELEMETRY     (the whole robot)
//! same-call board AP_LIBRARY MCU_LIBRARY_OR_BIN SCENE SECONDS TELEMETRY

extern crate sweepersim_engine;

use serde_json::{json, Value};
use std::{
    ffi::{c_char, c_void, CString},
    fs::File,
    io::Write,
};

type Output = unsafe extern "C" fn(*mut c_void, *const u8, usize);

extern "C" {
    fn sweepersim_open_v1(config: *const c_char, session: *mut *mut c_void, refusal: Output, user: *mut c_void) -> i32;
    fn sweepersim_command_v1(session: *mut c_void, command: *const c_char, reply: Output, user: *mut c_void) -> i32;
    fn sweepersim_read_v1(
        session: *mut c_void, kind: u32, after: u64, rows: *mut c_void, capacity: u32, next: *mut u64,
    ) -> i32;
    fn sweepersim_close_v1(session: *mut c_void);
}

unsafe extern "C" fn collect(user: *mut c_void, bytes: *const u8, len: usize) {
    let out = unsafe { &mut *user.cast::<Vec<u8>>() };
    out.extend_from_slice(unsafe { std::slice::from_raw_parts(bytes, len) });
}

fn c(value: &Value) -> CString {
    CString::new(value.to_string()).expect("JSON holds no NUL")
}

#[derive(Clone, Copy)]
struct Session(*mut c_void);

// SAFETY: `session.h` lets one thread read while another commands.
unsafe impl Send for Session {}

impl Session {
    fn open(config: &Value) -> Self {
        let (mut session, mut why) = (std::ptr::null_mut(), Vec::<u8>::new());
        let user = (&mut why as *mut Vec<u8>).cast();
        let status = unsafe { sweepersim_open_v1(c(config).as_ptr(), &mut session, collect, user) };
        assert_eq!(status, 0, "{}", String::from_utf8_lossy(&why));
        Self(session)
    }

    fn command(self, command: Value) -> Value {
        let mut reply = Vec::<u8>::new();
        let user = (&mut reply as *mut Vec<u8>).cast();
        let status = unsafe { sweepersim_command_v1(self.0, c(&command).as_ptr(), collect, user) };
        assert_eq!(status, 0, "{command}: {}", String::from_utf8_lossy(&reply));
        serde_json::from_slice(&reply).expect("a reply")
    }

    /// Copy the run's text to stdout until the run ends.
    fn read(self) {
        let (mut after, mut bytes) = (0, vec![0_u8; 1 << 16]);
        loop {
            let (mut next, capacity) = (0, bytes.len() as u32);
            let count =
                unsafe { sweepersim_read_v1(self.0, 1, after, bytes.as_mut_ptr().cast(), capacity, &mut next) };
            assert!(count >= 0, "reading the text");
            if count == 0 {
                return;
            }
            std::io::stdout().write_all(&bytes[..count as usize]).expect("stdout");
            after = next;
        }
    }
}

/// Lend the run a new file to record into, which stays open until it is closed.
fn record(config: &mut Value, path: &str) -> File {
    let file = File::create(path).expect("telemetry file");
    #[cfg(unix)]
    {
        config["record_descriptor"] = json!(std::os::fd::AsRawFd::as_raw_fd(&file));
    }
    #[cfg(not(unix))]
    {
        let _ = config;
        panic!("recordings are compared on macOS and Linux");
    }
    file
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let words: Vec<&str> = args.iter().map(String::as_str).collect();
    let nanoseconds = |text: &str| (text.parse::<f64>().expect("SECONDS") * 1e9) as u64;
    let config = |robot: &str, scene: &str, slots: Value| {
        json!({"robot": robot, "scene": scene, "slots": slots, "pace": "maximum"})
    };
    let (session, commands, _file) = match words[..] {
        ["bench", image, scene] => {
            let mut config = config("roborock_s50", scene, json!({"mcu": {"image": image}}));
            config["signal_interval_ms"] = json!(20);
            let button = |id: &str, hold: u64| json!({"input": {"button": {"id": id, "hold_ms": hold}}});
            let step = |ns: u64| json!({"step": ns});
            let commands = vec![
                json!("start"),
                step(500_000_000),
                button("start", 100),
                step(200_000_000),
                json!({"input": {"drive": [0.2, 0.5]}}),
                step(5_000_000_000),
                button("dock", 50),
                step(100_000_000),
                json!({"input": {"place": [1.0, 1.2, 0.0]}}),
                step(100_000_000),
                json!("stop"),
            ];
            (Session::open(&config), commands, None)
        }
        ["firmware", robot, library, scene, seconds, telemetry] => {
            let mut config = config(robot, scene, json!({"all": {"firmware_library": library}}));
            config["end_ns"] = json!(nanoseconds(seconds));
            let file = record(&mut config, telemetry);
            let commands = vec![
                json!({"trace": true}),
                json!("start"),
                json!({"input": {"button": {"id": "start", "hold_ms": 250}}}),
                json!("resume"),
            ];
            (Session::open(&config), commands, Some(file))
        }
        ["board", ap, mcu, scene, seconds, telemetry] => {
            let kind = if mcu.ends_with(".bin") { "image" } else { "register_library" };
            let mut config = config("roborock_s50", scene, json!({"ap": {"register_library": ap}, "mcu": {kind: mcu}}));
            config["end_ns"] = json!(nanoseconds(seconds));
            // With power, so that more is compared.
            std::env::set_var("SWEEPERSIM_TELEMETRY_POWER", "1");
            let file = record(&mut config, telemetry);
            let commands = vec![json!({"trace": true}), json!("start"), json!("resume")];
            (Session::open(&config), commands, Some(file))
        }
        _ => panic!("same-call bench|firmware|board ..., see the source"),
    };
    let reader = std::thread::spawn(move || session.read());
    for command in commands {
        session.command(command);
    }
    reader.join().expect("the reader");
    let ended = session.command(json!("stop"));
    unsafe { sweepersim_close_v1(session.0) };
    std::io::stdout().flush().expect("stdout");
    if let Some(why) = ended["error"].as_str() {
        eprintln!("{why}");
        std::process::exit(1);
    }
}
