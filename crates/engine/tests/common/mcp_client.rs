// SPDX-License-Identifier: Apache-2.0
//! A small MCP client over the server's standard input and output, shared by
//! the MCP integration tests. Tool replies must agree with their JSON text,
//! carry the right error flag and contain only declared output fields.
#![allow(dead_code)]

use serde_json::{json, Value};
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};

#[path = "files.rs"]
mod files;

pub struct Scratch(pub PathBuf);

impl Scratch {
    pub fn new(name: &str) -> Self {
        let path =
            std::env::temp_dir().join(format!("sweepersim bench {} {name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&path);
        std::fs::create_dir_all(&path).unwrap();
        // Without the `\\?\` of Windows, which its linker does not take.
        let real = path.canonicalize().unwrap().to_string_lossy().into_owned();
        Self(real.strip_prefix(r"\\?\").unwrap_or(&real).into())
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// Builds `tests/SOURCE`, a firmware written with the interface's crate, as a
/// library in `dir`, with `--cfg CFG` if given; returns its file name.
pub fn compile_firmware(dir: &Path, source: &str, name: &str, cfg: Option<&str>) -> String {
    let rustc = || Command::new(std::env::var("RUSTC").unwrap_or_else(|_| "rustc".into()));
    let tests = Path::new(env!("CARGO_MANIFEST_DIR"));
    let interface = dir.join(format!("libsweepersim_firmware_{name}.rlib"));
    let status = rustc()
        .args([
            "--edition",
            "2021",
            "--crate-type",
            "rlib",
            "--crate-name",
            "sweepersim_firmware",
        ])
        .args(["-C", "opt-level=2", "-o"])
        .arg(&interface)
        .arg(tests.join("../firmware/src/lib.rs"))
        .status()
        .unwrap();
    assert!(status.success());
    let file = format!("lib{name}{}", std::env::consts::DLL_SUFFIX);
    let mut command = rustc();
    command.args([
        "--edition",
        "2021",
        "--crate-type",
        "cdylib",
        "-C",
        "opt-level=2",
        "-A",
        "unexpected_cfgs",
    ]);
    if let Some(cfg) = cfg {
        command.args(["--cfg", cfg]);
    }
    let status = command
        .arg("--extern")
        .arg(format!("sweepersim_firmware={}", interface.display()))
        .arg("-o")
        .arg(dir.join(&file))
        .arg(tests.join("tests").join(source))
        .status()
        .unwrap();
    assert!(status.success(), "{source}");
    file
}

pub fn library(name: &str) -> PathBuf {
    let build = Path::new(env!("CARGO_BIN_EXE_sweepersim"))
        .parent()
        .unwrap();
    files::built(build, name)
}

pub struct Client {
    proc: Child,
    stdin: Option<ChildStdin>,
    reader: BufReader<ChildStdout>,
    pub tools: Vec<Value>,
    seq: u64,
    /// Every line received, for determinism checks and transcripts.
    pub received: Vec<String>,
    pub sent: Vec<String>,
    /// Text that must never appear in a reply.
    pub forbidden: Vec<String>,
}

impl Client {
    pub fn new(args: &[&str]) -> Self {
        // The server offers the example it finds beside itself.
        library("minimal_universal");
        let mut proc = Command::new(env!("CARGO_BIN_EXE_sweepersim"))
            .args([
                "mcp",
                "--robot",
                "roborock_s50",
                "--robot",
                "roborock_s6_pure",
            ])
            .args(["--robot", "xiaomi_mijia_g1_mjstg1"])
            .args(args)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        let reader = BufReader::new(proc.stdout.take().unwrap());
        let stdin = proc.stdin.take();
        let home = std::env::var("HOME").unwrap_or_else(|_| "/nonexistent-home".into());
        let mut client = Self {
            proc,
            stdin,
            reader,
            tools: Vec::new(),
            seq: 0,
            received: Vec::new(),
            sent: Vec::new(),
            forbidden: vec![
                home,
                "sweepersim-mcp-".into(),
                "SWEEPERSIM_FIRMWARE".into(),
                "SWEEPERSIM_UNICORN".into(),
            ],
        };
        let init = client.rpc(
            "initialize",
            json!({"protocolVersion":"2025-11-25","capabilities":{},"clientInfo":{"name":"bench","version":"1"}}),
        );
        assert!(
            init["result"]["capabilities"]["resources"].is_object(),
            "{init}"
        );
        client.send(&json!({"jsonrpc":"2.0","method":"notifications/initialized"}));
        client.tools = client.rpc("tools/list", json!({}))["result"]["tools"]
            .as_array()
            .unwrap()
            .clone();
        client
    }

    pub fn send(&mut self, message: &Value) {
        let line = message.to_string();
        writeln!(self.stdin.as_mut().unwrap(), "{line}").unwrap();
        self.sent.push(line);
    }

    pub fn receive(&mut self) -> Value {
        let mut raw = String::new();
        assert_ne!(
            self.reader.read_line(&mut raw).unwrap(),
            0,
            "the server ended"
        );
        for text in &self.forbidden {
            // The documents are public files that name library suffixes and
            // options; only run output is held to the rule.
            assert!(
                !raw.contains(text.as_str()) || raw.contains("\"contents\""),
                "leaked {text}: {}",
                String::from_utf8_lossy(&raw.as_bytes()[..raw.len().min(600)])
            );
        }
        let value = serde_json::from_str(&raw).unwrap();
        self.received.push(raw);
        value
    }

    pub fn rpc(&mut self, method: &str, params: Value) -> Value {
        self.seq += 1;
        let id = self.seq;
        self.send(&json!({"jsonrpc":"2.0","id":id,"method":method,"params":params}));
        loop {
            let reply = self.receive();
            if reply["id"] == id {
                return reply;
            }
        }
    }

    /// The structured content of a tool call, or the protocol error.
    pub fn call(&mut self, name: &str, args: Value) -> Value {
        let reply = self.rpc("tools/call", json!({"name":name,"arguments":args}));
        if reply["error"].is_object() {
            return json!({"rpc_error":reply["error"]["code"],"rpc_message":reply["error"]["message"]});
        }
        let result = &reply["result"];
        let data = result["structuredContent"].clone();
        assert_eq!(
            serde_json::from_str::<Value>(result["content"][0]["text"].as_str().unwrap()).unwrap(),
            data
        );
        assert_eq!(result["isError"], data["error"].is_object());
        let tool = self.tools.iter().find(|t| t["name"] == name).unwrap();
        for key in data.as_object().unwrap().keys() {
            assert!(
                tool["outputSchema"]["properties"].get(key).is_some(),
                "{name} returned undeclared member {key}"
            );
        }
        data
    }

    /// A call that must succeed.
    pub fn ok(&mut self, name: &str, args: Value) -> Value {
        let data = self.call(name, args.clone());
        assert!(
            data.get("error").is_none() && data.get("rpc_error").is_none(),
            "{name} {args}: {data}"
        );
        data
    }

    /// A call that must fail with this code.
    pub fn fails(&mut self, name: &str, args: Value, code: &str) -> Value {
        let data = self.call(name, args.clone());
        assert_eq!(data["error"]["code"], code, "{name} {args}: {data}");
        data["error"].clone()
    }

    /// A session of the S50 with the example firmware as the whole robot.
    pub fn demo(&mut self, scene: &str) -> Value {
        let reply = self.ok(
            "session_create",
            json!({"model":"roborock_s50","scene":scene,"slots":{"all":"minimal_universal"}}),
        );
        json!({"session":reply["session"],"generation":reply["generation"]})
    }

    /// Copies the two register libraries of `tests/registers` into the
    /// workspace and registers them.
    pub fn register_libraries(&mut self, ws: &Scratch) {
        for (id, name) in [
            ("ap_registers", "s50_ap_registers"),
            ("mcu_registers", "s50_mcu_registers"),
        ] {
            let file = format!("{id}{}", std::env::consts::DLL_SUFFIX);
            std::fs::copy(library(name), ws.0.join(&file)).unwrap();
            self.ok(
                "firmware_register",
                json!({"id":id,"kind":"register_library","path":file}),
            );
        }
    }

    pub fn session(&mut self, scene: &str, ap: &str, mcu: &str) -> Value {
        let reply = self.ok(
            "session_create",
            json!({"model":"roborock_s50","scene":scene,"slots":{"ap":ap,"mcu":mcu}}),
        );
        json!({"session":reply["session"],"generation":reply["generation"]})
    }
}

impl Drop for Client {
    fn drop(&mut self) {
        drop(self.stdin.take());
        let status = self.proc.wait().unwrap();
        if !std::thread::panicking() {
            assert!(status.success());
        }
    }
}

/// `key` plus further arguments.
pub fn with(key: &Value, more: Value) -> Value {
    let mut all = key.clone();
    all.as_object_mut()
        .unwrap()
        .extend(more.as_object().unwrap().clone());
    all
}

pub fn press(client: &mut Client, key: &Value) {
    client.ok(
        "input_send",
        with(
            key,
            json!({"kind":"button","button":"start","hold":"200ms"}),
        ),
    );
}
