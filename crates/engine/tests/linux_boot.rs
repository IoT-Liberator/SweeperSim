// SPDX-License-Identifier: Apache-2.0
//! A mainline kernel with the example user space (`examples/linux-s50`),
//! booted on the emulated R16 through the MCP server and driven by its panel.
//! The kernel is not part of the repository, so the test takes what you built:
//!
//! ```sh
//! SWEEPERSIM_LINUX_BOOT=boot            # directory made by package.sh
//! SWEEPERSIM_LINUX_KERNEL=Image         # or zImage, from build-kernel.sh
//! SWEEPERSIM_MCU_REGISTERS=libs50_mcu_registers.dylib
//! SWEEPERSIM_UNICORN_DIR=.work/unicorn/macos      # Unicorn and shims
//! cargo test --release -p sweepersim-engine --test linux_boot -- --ignored --nocapture
//! ```
use serde_json::{json, Value};
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdout, Command, Stdio};
use std::time::Instant;

fn needed(name: &str) -> PathBuf {
    let value = std::env::var_os(name).unwrap_or_else(|| panic!("set {name}"));
    std::fs::canonicalize(&value).unwrap_or_else(|e| panic!("{name}: {e}"))
}

struct Server {
    process: Child,
    reader: BufReader<ChildStdout>,
    id: u64,
    session: Value,
    generation: Value,
}

impl Server {
    fn initialize(&mut self) {
        let init: Value =
            serde_json::from_str(include_str!("mcp/2025-11-25/initialize.json")).unwrap();
        let pipe = self.process.stdin.as_mut().unwrap();
        writeln!(pipe, "{init}").unwrap();
        let mut line = String::new();
        assert_ne!(
            self.reader.read_line(&mut line).unwrap(),
            0,
            "server closed"
        );
        writeln!(
            pipe,
            "{}",
            json!({"jsonrpc":"2.0","method":"notifications/initialized"})
        )
        .unwrap();
    }

    fn call(&mut self, name: &str, mut arguments: Value) -> Value {
        if !self.session.is_null() && name != "firmware_register" {
            arguments["session"] = self.session.clone();
            if !matches!(name, "robot_state" | "console_read" | "telemetry_query") {
                arguments["generation"] = self.generation.clone();
            }
        }
        self.id += 1;
        let request = json!({"jsonrpc":"2.0","id":self.id,"method":"tools/call",
            "params":{"name":name,"arguments":arguments}});
        writeln!(self.process.stdin.as_mut().unwrap(), "{request}").unwrap();
        let mut line = String::new();
        assert_ne!(
            self.reader.read_line(&mut line).unwrap(),
            0,
            "server closed"
        );
        let reply: Value = serde_json::from_str(&line).unwrap();
        let result = reply["result"]["structuredContent"].clone();
        if !result.is_object() || result["error"].is_object() {
            // The guest's last words say more than the error does.
            if name != "console_read" {
                eprintln!("{}", console(self));
            }
            panic!("{name}: {reply}");
        }
        result
    }

    /// Run until the console says `text`, at most `for_ms` of virtual time.
    fn run_to(&mut self, text: &str, for_ms: u64) {
        let began = Instant::now();
        let done = self.call(
            "sim_run",
            json!({"for_ms":for_ms,"until":[{"type":"console","text":text}]}),
        );
        eprintln!(
            "-- sim_run until {text:?}: {:.1} s wall; {done}",
            began.elapsed().as_secs_f64()
        );
    }

    fn pose(&mut self) -> [f64; 2] {
        let state = self.call("robot_state", json!({"layers":["truth"]}));
        eprintln!("-- truth {}", state["truth"]);
        let axis = |i: usize| state["truth"]["position_m"][i].as_f64().expect("position");
        [axis(0), axis(1)]
    }
}

/// Every console line of the session so far.
fn console(server: &mut Server) -> String {
    let mut text = String::new();
    let mut after = 0;
    loop {
        let page = server.call("console_read", json!({"after":after,"limit":500}));
        let lines = page["lines"].as_array().cloned().unwrap_or_default();
        for line in &lines {
            text.push_str(&format!(
                "{:>9.1} ms  {}\n",
                line["t_ms"].as_f64().unwrap_or(0.0),
                line["text"].as_str().unwrap_or("")
            ));
        }
        match page["next"].as_u64() {
            Some(next) if !lines.is_empty() => after = next,
            _ => return text,
        }
    }
}

#[test]
#[ignore = "needs a built kernel and boot directory, the MCU register library and SWEEPERSIM_UNICORN_DIR"]
fn a_mainline_kernel_boots_drives_and_powers_off() {
    let (boot, kernel) = (
        needed("SWEEPERSIM_LINUX_BOOT"),
        needed("SWEEPERSIM_LINUX_KERNEL"),
    );
    let (mcu, unicorn) = (
        needed("SWEEPERSIM_MCU_REGISTERS"),
        needed("SWEEPERSIM_UNICORN_DIR"),
    );
    let workspace = std::env::temp_dir().join(format!("sweepersim-linux-{}", std::process::id()));
    std::fs::create_dir_all(workspace.join("boot/app")).unwrap();
    for name in ["params", "fex.bin", "flat.cpio", "app/start"] {
        std::fs::copy(boot.join(name), workspace.join("boot").join(name)).unwrap();
    }
    std::fs::copy(kernel, workspace.join("kernel")).unwrap();
    std::fs::copy(mcu, workspace.join("mcu-registers")).unwrap();

    let library = unicorn.join(if cfg!(windows) {
        "unicorn.dll"
    } else {
        "libunicorn.2.dylib"
    });
    let mut process = Command::new(env!("CARGO_BIN_EXE_sweepersim"))
        .args([
            "mcp",
            "--robot",
            "roborock_s50",
            "--allow-code",
            "--workspace",
        ])
        .arg(&workspace)
        .arg("--unicorn-library")
        .arg(&library)
        .arg("--shim-dir")
        .arg(&unicorn)
        .current_dir(Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let reader = BufReader::new(process.stdout.take().unwrap());
    let mut server = Server {
        process,
        reader,
        id: 0,
        session: Value::Null,
        generation: Value::Null,
    };
    server.initialize();

    server.call(
        "firmware_register",
        json!({"id":"linux","kind":"linux_boot","path":"boot","kernel":"kernel"}),
    );
    server.call(
        "firmware_register",
        json!({"id":"mcu","kind":"register_library","path":"mcu-registers"}),
    );
    let created = server.call(
        "session_create",
        json!({"model":"roborock_s50","scene":"house",
        "slots":{"ap":"linux","mcu":"mcu"},"duration_ms":60000}),
    );
    eprintln!("-- session_create {created}");
    server.session = created["session"].clone();
    server.generation = created["generation"].clone();

    server.run_to("init: ready, press Start", 30_000);
    let text = console(&mut server);
    assert!(text.contains("init: ready, press Start"), "{text}");
    let start = server.pose();

    server.call(
        "input_send",
        json!({"kind":"button","button":"start","hold":"250ms"}),
    );
    server.run_to("init: never printed", 20_000);
    let samples = server.call("telemetry_query",
        json!({"fields":["x","y","yaw","wheel.left.duty","wheel.right.duty","bumper"],"max_points":80}));
    eprintln!("-- telemetry {samples}");
    let moved = server.pose();
    let distance = (moved[0] - start[0]).hypot(moved[1] - start[1]);
    eprintln!("-- moved {distance:.3} m");

    for line in console(&mut server).lines() {
        eprintln!("{line}");
    }
    server.call(
        "input_send",
        json!({"kind":"button","button":"start","hold":"250ms"}),
    );
    server.run_to("drive v=0.00 m/s w=0.00", 3_000);
    server.call("input_send", json!({"kind":"uart","text":"poweroff\n"}));
    server.run_to("System halted", 3_000);
    let text = console(&mut server);
    for line in text.lines() {
        eprintln!("{line}");
    }
    server.call("session_close", json!({}));
    drop(server.process.stdin.take());
    server.process.wait().unwrap();
    std::fs::remove_dir_all(&workspace).unwrap();

    assert!(distance > 0.2, "the robot moved only {distance:.3} m");
    for expected in [
        "Linux version",
        "init: MCU answered",
        "init: panel keys=1",
        "init: drive v=0.18",
        "scanner_packets=",
        "init: wheels and turntable stopped",
        "System halted",
    ] {
        assert!(text.contains(expected), "no {expected:?} on the console");
    }
    let read = text
        .split("scanner_packets=")
        .skip(1)
        .any(|rest| !rest.starts_with("0 "));
    assert!(read, "the scanner was never read");
}
