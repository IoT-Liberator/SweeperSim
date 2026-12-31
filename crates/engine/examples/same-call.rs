// SPDX-License-Identifier: Apache-2.0
//! One run through the C functions the Mac app calls (`session.h`), on the
//! engine this is linked to, for `crates/compare-runs`. The engine records the
//! run's events into EVENTS; the MCU alone also prints its last state and
//! registers, a row in hexadecimal on each line.
//!
//! same-call bench IMAGE SCENE EVENTS
//! same-call firmware ROBOT LIBRARY SCENE SECONDS EVENTS TELEMETRY     (the whole robot)
//! same-call board AP_LIBRARY MCU_LIBRARY_OR_BIN SCENE SECONDS EVENTS TELEMETRY

extern crate sweepersim_engine;

use serde_json::{json, Value};
use std::{
    ffi::{c_char, c_void, CString},
    fs::File,
    io::Write,
};

type Output = unsafe extern "C" fn(*mut c_void, *const u8, usize);

extern "C" {
    fn sweepersim_open_v1(
        config: *const c_char,
        session: *mut *mut c_void,
        refusal: Output,
        user: *mut c_void,
    ) -> i32;
    fn sweepersim_command_v1(
        session: *mut c_void,
        command: *const c_char,
        reply: Output,
        user: *mut c_void,
    ) -> i32;
    fn sweepersim_read_v1(
        session: *mut c_void,
        kind: u32,
        after: u64,
        rows: *mut c_void,
        capacity: u32,
        next: *mut u64,
    ) -> i32;
    fn sweepersim_wait_v1(session: *mut c_void, after: u64, now: *mut u64) -> i32;
    fn sweepersim_close_v1(session: *mut c_void);
}

/// # Safety
/// `user` is a `Vec<u8>` used by no one else, `bytes` holds `len` bytes.
unsafe extern "C" fn collect(user: *mut c_void, bytes: *const u8, len: usize) {
    // SAFETY: `user` is the vector given with this callback, used by no one else.
    let out = unsafe { &mut *user.cast::<Vec<u8>>() };
    // SAFETY: the engine lends `len` bytes for this call.
    out.extend_from_slice(unsafe { std::slice::from_raw_parts(bytes, len) });
}

fn c(value: &Value) -> CString {
    CString::new(value.to_string()).expect("JSON holds no NUL")
}

#[derive(Clone, Copy)]
struct Session(*mut c_void);

impl Session {
    fn open(config: &Value) -> Self {
        let (mut session, mut why) = (std::ptr::null_mut(), Vec::<u8>::new());
        let user = (&mut why as *mut Vec<u8>).cast();
        // SAFETY: the text is a CString, `session` is writable, `collect` gets `why`.
        let status = unsafe { sweepersim_open_v1(c(config).as_ptr(), &mut session, collect, user) };
        assert_eq!(status, 0, "{}", String::from_utf8_lossy(&why));
        Self(session)
    }

    fn command(self, command: Value) -> Value {
        let mut reply = Vec::<u8>::new();
        let user = (&mut reply as *mut Vec<u8>).cast();
        // SAFETY: an open session, a CString, and `collect` gets `reply`.
        let status = unsafe { sweepersim_command_v1(self.0, c(&command).as_ptr(), collect, user) };
        assert_eq!(status, 0, "{command}: {}", String::from_utf8_lossy(&reply));
        serde_json::from_slice(&reply).expect("a reply")
    }

    /// Ask for the transfers and wait until the run says that it tells them:
    /// else that word and the run that goes on could be recorded either way round.
    fn trace(self) {
        self.command(json!({"trace": true}));
        let mut after = 0;
        loop {
            // `session.h`: a `sweepersim_mark_v1` row, TRACING.
            let mut marks = [[0_u64; 3]; 64];
            let (mut next, capacity) = (0, marks.len() as u32);
            let count =
                // SAFETY: an open session; `marks` holds `capacity` rows of 24 aligned bytes,
                // the size of a mark row.
                unsafe { sweepersim_read_v1(self.0, 5, 0, marks.as_mut_ptr().cast(), capacity, &mut next) };
            assert!(count >= 0, "reading the marks");
            if marks
                .iter()
                .take(count as usize)
                .any(|mark| mark[1] as u32 == 5)
            {
                return;
            }
            let mut now = after;
            assert_eq!(
                // SAFETY: an open session and a writable `now`.
                unsafe { sweepersim_wait_v1(self.0, after, &mut now) },
                1,
                "the run ended"
            );
            after = now;
        }
    }

    /// Wait until the run has ended.
    fn finished(self) {
        let mut after = 0;
        loop {
            let mut now = after;
            // SAFETY: an open session and a writable `now`.
            match unsafe { sweepersim_wait_v1(self.0, after, &mut now) } {
                0 => return,
                1 => after = now,
                status => panic!("waiting for the run: {status}"),
            }
        }
    }

    /// Print the rows of a latest state, each of `bytes` bytes.
    fn print_state(self, kind: u32, bytes: usize) {
        // Aligned as `session.h` asks, and larger than any state of the MCU.
        let mut rows = vec![0_u64; 1 << 13];
        let capacity = (rows.len() * 8 / bytes) as u32;
        let mut next = 0;
        let count =
            // SAFETY: an open session; `rows` is aligned to 8 and holds `capacity` rows of
            // `bytes`, which the callers take from the row type of `kind`.
            unsafe { sweepersim_read_v1(self.0, kind, 0, rows.as_mut_ptr().cast(), capacity, &mut next) };
        assert!(count >= 0, "reading rows of kind {kind}");
        let all: Vec<u8> = rows.iter().flat_map(|word| word.to_le_bytes()).collect();
        for row in all.chunks_exact(bytes).take(count as usize) {
            println!(
                "{}",
                row.iter()
                    .map(|byte| format!("{byte:02x}"))
                    .collect::<String>()
            );
        }
    }
}

/// Lend the run a new file to record into, named `key` in the configuration,
/// which stays open until it is closed.
fn record(config: &mut Value, key: &str, path: &str) -> File {
    let file = File::create(path).expect("a new file");
    #[cfg(unix)]
    {
        config[key] = json!(std::os::fd::AsRawFd::as_raw_fd(&file));
    }
    #[cfg(not(unix))]
    {
        let _ = (config, key);
        panic!("recordings are compared on macOS and Linux");
    }
    file
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let words: Vec<&str> = args.iter().map(String::as_str).collect();
    let nanoseconds = |text: &str| (text.parse::<f64>().expect("SECONDS") * 1e9) as u64;
    let config = |robot: &str, scene: &str, slots: Value| json!({"robot": robot, "scene": scene, "slots": slots, "pace": "maximum"});
    let (session, commands, _files) = match words[..] {
        ["bench", image, scene, events] => {
            let mut config = config("roborock_s50", scene, json!({"mcu": {"image": image}}));
            config["signal_interval_ms"] = json!(20);
            let events = record(&mut config, "events_descriptor", events);
            let button =
                |id: &str, hold: u64| json!({"input": {"button": {"id": id, "hold_ms": hold}}});
            let step = |ns: u64| json!({"step": ns});
            let commands = vec![
                json!("start"),
                json!({"trace": true}),
                step(500_000_000),
                button("start", 100),
                step(200_000_000),
                json!({"input": {"drive": [0.2, 0.5]}}),
                step(5_000_000_000),
                button("dock", 50),
                step(100_000_000),
                json!({"input": {"place": [1.0, 1.2, 0.0]}}),
                step(100_000_000),
            ];
            (Session::open(&config), commands, vec![events])
        }
        ["firmware", robot, library, scene, seconds, events, telemetry] => {
            let mut config = config(robot, scene, json!({"all": {"firmware_library": library}}));
            config["end_ns"] = json!(nanoseconds(seconds));
            let files = vec![
                record(&mut config, "events_descriptor", events),
                record(&mut config, "record_descriptor", telemetry),
            ];
            let commands = vec![
                json!("start"),
                json!({"trace": true}),
                json!({"input": {"button": {"id": "start", "hold_ms": 250}}}),
                json!("resume"),
            ];
            (Session::open(&config), commands, files)
        }
        ["board", ap, mcu, scene, seconds, events, telemetry] => {
            let kind = if mcu.ends_with(".bin") {
                "image"
            } else {
                "register_library"
            };
            let mut config = config(
                "roborock_s50",
                scene,
                json!({"ap": {"register_library": ap}, "mcu": {kind: mcu}}),
            );
            config["end_ns"] = json!(nanoseconds(seconds));
            // With power, so that more is compared.
            config["record_power"] = json!(true);
            let files = vec![
                record(&mut config, "events_descriptor", events),
                record(&mut config, "record_descriptor", telemetry),
            ];
            let commands = vec![json!("start"), json!({"trace": true}), json!("resume")];
            (Session::open(&config), commands, files)
        }
        _ => panic!("same-call bench|firmware|board ..., see the source"),
    };
    for command in commands {
        if command == json!({"trace": true}) {
            session.trace();
        } else {
            session.command(command);
        }
    }
    if words[0] == "bench" {
        // `session.h`: SWEEPERSIM_READ_MCU and SWEEPERSIM_READ_REGISTERS.
        session.print_state(18, std::mem::size_of::<sweepersim_engine::host::McuRow>());
        session.print_state(19, std::mem::size_of::<sweepersim_engine::host::ValueRow>());
    } else {
        session.finished();
    }
    let ended = session.command(json!("stop"));
    // SAFETY: the session of open, closed once and not used after.
    unsafe { sweepersim_close_v1(session.0) };
    std::io::stdout().flush().expect("stdout");
    if let Some(why) = ended["error"].as_str() {
        eprintln!("{why}");
        std::process::exit(1);
    }
}
