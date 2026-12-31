// SPDX-License-Identifier: Apache-2.0
//! Start one local stdio process at a time. Use only the companion demo libraries.
#[path = "common/files.rs"]
mod files;

use serde_json::{json, Value};
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdout, Command, Stdio};

struct Alias(PathBuf);
impl Alias {
    fn new() -> Self {
        let directory = Path::new(env!("CARGO_BIN_EXE_sweepersim"))
            .parent()
            .unwrap();
        let suffix = std::env::consts::DLL_SUFFIX;
        let library = files::built(directory, "minimal_universal");
        let alias = directory.join(format!("CANNOT_ECHO-{}{suffix}", std::process::id()));
        std::fs::copy(library, &alias).unwrap();
        Self(alias)
    }
}
impl Drop for Alias {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

/// The server in a folder of its own with the one example it offers, so that
/// what else was built into the target folder changes nothing.
fn server_program() -> &'static Path {
    static PROGRAM: std::sync::OnceLock<PathBuf> = std::sync::OnceLock::new();
    PROGRAM.get_or_init(|| {
        let built = Path::new(env!("CARGO_BIN_EXE_sweepersim"));
        let library = files::built(built.parent().unwrap(), "minimal_universal");
        let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join("mcp-server");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::copy(&library, dir.join(library.file_name().unwrap())).unwrap();
        let program = dir.join(built.file_name().unwrap());
        std::fs::copy(built, &program).unwrap();
        program
    })
}

struct Client {
    proc: Child,
    reader: BufReader<ChildStdout>,
    meta: Value,
    seq: u64,
}
impl Client {
    fn new(model: &str) -> Self {
        Self::launch(model, None)
    }
    fn launch(model: &str, owner: Option<&Alias>) -> Self {
        let mut command = Command::new(server_program());
        command.args(["mcp", "--robot", model]);
        if let Some(alias) = owner {
            command
                .arg("--processor")
                .arg(format!("all=library:{}", alias.0.display()));
        }
        let mut proc = command
            .current_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/../.."))
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        let reader = BufReader::new(proc.stdout.take().unwrap());
        Self {
            proc,
            reader,
            meta: Value::Null,
            seq: 1,
        }
    }
    fn send(&mut self, req: Value) {
        writeln!(self.proc.stdin.as_mut().unwrap(), "{req}").unwrap();
    }
    fn rpc(&mut self, req: Value) -> Value {
        let id = req["id"].clone();
        self.send(req);
        let mut raw = String::new();
        assert_ne!(self.reader.read_line(&mut raw).unwrap(), 0);
        for forbidden in [
            "CANNOT_ECHO",
            env!("CARGO_MANIFEST_DIR"),
            ".dylib",
            ".dll",
            ".so\"",
            "file://",
            "SWEEPERSIM_ALLWINNER_R16",
            "SWEEPERSIM_FIRMWARE",
            "SWEEPERSIM_UNICORN",
        ] {
            assert!(!raw.contains(forbidden));
        }
        let obj: Value = serde_json::from_str(&raw).unwrap();
        assert_eq!(obj["id"], id);
        assert_eq!(obj["jsonrpc"], "2.0");
        if !self.meta.is_null() && obj["result"].is_object() {
            assert_eq!(obj["result"]["resultType"], "complete");
        }
        obj
    }
    fn request(&mut self, method: &str, mut params: Value) -> Value {
        self.seq += 1;
        if !self.meta.is_null() {
            params["_meta"] = self.meta.clone();
        }
        self.rpc(json!({"jsonrpc":"2.0","id":self.seq,"method":method,"params":params}))
    }
    fn call(&mut self, name: &str, args: Value) -> Value {
        let obj = self.request("tools/call", json!({"name":name,"arguments":args}));
        if obj["error"].is_object() {
            return json!({"rpc_error":obj["error"]["code"]});
        }
        let result = &obj["result"];
        let text: Value =
            serde_json::from_str(result["content"][0]["text"].as_str().unwrap()).unwrap();
        assert_eq!(text, result["structuredContent"]);
        assert_eq!(result["isError"], text["error"].is_object());
        text
    }
}
impl Drop for Client {
    fn drop(&mut self) {
        drop(self.proc.stdin.take());
        let status = self.proc.wait().unwrap();
        if !std::thread::panicking() {
            assert!(status.success())
        }
    }
}

/// The K10+'s commands are listed, and a session of firmware libraries takes
/// none.
#[test]
fn a_robot_s_commands_are_listed_and_libraries_take_none() {
    let mut c = Client::new("switchbot_k10_plus");
    let init = serde_json::from_str(include_str!("mcp/2025-11-25/initialize.json")).unwrap();
    c.rpc(init);
    c.send(json!({"jsonrpc":"2.0","method":"notifications/initialized"}));
    let catalog = c.call("sim_catalog", json!({}));
    let listed =
        json!([{"id":"clean","title":"Start cleaning"},{"id":"dock","title":"Return to station"}]);
    assert_eq!(catalog["robots"][0]["commands"], listed);
    let session = c.call("session_create", json!({"model":"switchbot_k10_plus","scene":"bathroom","slots":{"all":"minimal_universal"}}));
    let sent = c.call(
        "input_send",
        json!({"session":session["session"],"generation":session["generation"],
        "kind":"command","command":"clean"}),
    );
    assert_eq!(sent["error"]["code"], "unsupported", "{sent}");
}

/// What the command line and MCP say they are is what `VERSION` says.
#[test]
fn the_version_is_the_one_in_the_version_file() {
    let version = include_str!("../../../VERSION").trim();
    let out = Command::new(env!("CARGO_BIN_EXE_sweepersim"))
        .arg("--version")
        .output()
        .unwrap();
    assert_eq!(
        String::from_utf8_lossy(&out.stdout).trim(),
        format!("sweepersim {version}")
    );
    let mut c = Client::new("roborock_s50");
    let init = serde_json::from_str(include_str!("mcp/2025-11-25/initialize.json")).unwrap();
    assert_eq!(c.rpc(init)["result"]["serverInfo"]["version"], version);
}

#[test]
fn native_s50_session_has_the_same_stdio_contract_in_both_protocol_versions() {
    let spec: Value = serde_json::from_str(include_str!("mcp/contract.json")).unwrap();
    let plan = &spec["test"];
    for model in plan["models"].as_array().unwrap() {
        for uses_request_metadata in [true, false] {
            let alias = (!uses_request_metadata).then(|| Alias::new());
            let mut c = Client::launch(model.as_str().unwrap(), alias.as_ref());
            if uses_request_metadata {
                let discover: Value =
                    serde_json::from_str(include_str!("mcp/2026-07-28/discover.json")).unwrap();
                c.meta = discover["params"]["_meta"].clone();
                let result = c.rpc(discover);
                assert_eq!(
                    result["result"]["supportedVersions"][0],
                    spec["discovery"]["version"]
                );
            } else {
                let init =
                    serde_json::from_str(include_str!("mcp/2025-11-25/initialize.json")).unwrap();
                assert_eq!(
                    c.rpc(init)["result"]["protocolVersion"],
                    spec["handshake"]["version"]
                );
                c.send(json!({"jsonrpc":"2.0","method":"notifications/initialized"}));
            }
            let listing = c.request("tools/list", json!({}));
            let names = listing["result"]["tools"]
                .as_array()
                .unwrap()
                .iter()
                .map(|t| t["name"].clone())
                .collect::<Vec<_>>();
            assert_eq!(json!(names), spec["tools"]);
            for tool in listing["result"]["tools"].as_array().unwrap() {
                assert_eq!(tool["inputSchema"]["additionalProperties"], false);
                assert_eq!(tool["outputSchema"]["additionalProperties"], false);
                assert_eq!(tool["annotations"]["openWorldHint"], false);
            }
            let catalog = c.call("sim_catalog", json!({}));
            assert_eq!(&catalog["model"], model);
            assert_eq!(
                catalog["robots"].as_array().unwrap().len(),
                1,
                "a name means that robot"
            );
            let slots = &catalog["slots"];
            let offered = if alias.is_some() {
                "owner_all"
            } else {
                "minimal_universal"
            };
            assert_eq!(slots, &json!({"all":offered}));
            let mut make =
                json!({"model":model,"scene":plan["scene"],"slots":slots,"start_now":false});
            assert_eq!(
                c.call("session_create", json!({"path":"CANNOT_ECHO"}))["rpc_error"],
                -32602
            );
            assert_eq!(c.call("CANNOT_ECHO", json!({}))["rpc_error"], -32602);
            let mut invalid = make.clone();
            invalid["slots"] = json!({"ap":"CANNOT_ECHO"});
            assert_eq!(
                c.call("session_create", invalid)["error"]["code"],
                "invalid_argument"
            );
            let created = c.call("session_create", make.clone());
            assert_eq!(created["state"], "created", "{created}");
            assert_eq!(
                c.call("session_create", make.clone())["error"]["code"],
                "limit_exceeded"
            );
            let read = json!({"session":created["session"]});
            assert_eq!(
                c.call("robot_state", read.clone())["error"]["code"],
                "invalid_state"
            );
            let key = json!({"session":created["session"],"generation":created["generation"]});
            let mut stale = key.clone();
            stale["generation"] = json!("9800");
            assert_eq!(c.call("session_start", stale)["error"]["code"], "stale");
            assert_eq!(c.call("session_start", key.clone())["state"], "paused");
            let call_args = |mut v: Value| {
                v.as_object_mut()
                    .unwrap()
                    .extend(key.as_object().unwrap().clone());
                v
            };
            let before = c.call("sim_step", call_args(plan["before"].clone()));
            assert_eq!(before["clock"]["committed_ns"], plan["delivery_ns"]);
            let initial = c.call("robot_state", read.clone());
            for side in ["wheel.left.duty", "wheel.right.duty"] {
                assert_eq!(initial["actuators"][side].as_f64(), Some(0.0));
            }
            let ticket = c.call("input_send", call_args(plan["press"].clone()));
            let status = json!({"session":created["session"],"input_tickets":[ticket["ticket"]]});
            assert_eq!(
                c.call("session_status", status.clone())["inputs"][0]["status"],
                "pending"
            );
            let after = c.call("sim_step", call_args(plan["after"].clone()));
            assert_eq!(after["clock"]["committed_ns"], plan["stop_ns"]);
            let delivered = c.call("session_status", status);
            assert_eq!(delivered["inputs"][0]["at_ns"], plan["delivery_ns"]);
            assert_eq!(delivered["inputs"][0]["release_ns"], plan["release_ns"]);
            let observation = c.call("robot_state", read.clone());
            assert_eq!(observation["clock"]["committed_ns"], plan["stop_ns"]);
            assert!(observation["sensors"]["imu"]["accel_m_s2"].is_array());
            assert!(observation["actuators"]["wheel.left.duty"].is_number());
            assert_eq!(observation["truth"]["at_ns"], plan["stop_ns"]);
            let dx = |i: usize| {
                observation["truth"]["position_m"][i].as_f64().unwrap()
                    - initial["truth"]["position_m"][i].as_f64().unwrap()
            };
            let distance = dx(0).hypot(dx(1));
            assert!(
                distance > 0.01,
                "the command did not move the robot on the floor"
            );
            println!("model={model} request_metadata={uses_request_metadata} displacement={distance:.6} m");
            assert_eq!(c.call("session_close", key)["state"], "stopped");
            assert_eq!(
                c.call("robot_state", read)["error"]["code"],
                "unknown_session"
            );
            make.as_object_mut().unwrap().remove("start_now");
            assert_eq!(c.call("session_create", make)["state"], "paused");
            // EOF destroys this second session without a close call.
        }
    }
}

#[test]
fn discovery_and_policy_need_no_session() {
    let mut c = Client::new("roborock_s50");
    let discover: Value =
        serde_json::from_str(include_str!("mcp/2026-07-28/discover.json")).unwrap();
    c.meta = discover["params"]["_meta"].clone();
    let listing = c.request("tools/list", json!({}));
    let tools = listing["result"]["tools"].as_array().unwrap();
    let spec: Value = serde_json::from_str(include_str!("mcp/contract.json")).unwrap();
    assert_eq!(tools.len(), spec["tools"].as_array().unwrap().len());
    assert!(tools
        .iter()
        .all(|tool| tool["outputSchema"]["type"] == "object"));
    assert_eq!(c.request("other", json!({}))["error"]["code"], -32601);
    let list = c.call("session_status", json!({}));
    assert_eq!(list, json!({"sessions":[]}));
    let catalog = c.call("sim_catalog", json!({}));
    assert_eq!(catalog["slots"], json!({"all":"minimal_universal"}));
    assert_eq!(
        c.call("sim_catalog", json!({"model":"no_such_robot"}))["error"]["code"],
        "invalid_argument"
    );
    assert_eq!(
        c.call(
            "session_create",
            json!({"model":"no_such_robot","scene":"bathroom","slots":{"ap":"CANNOT_ECHO"}})
        )["error"]["code"],
        "invalid_argument"
    );
    assert_eq!(
        c.call("session_status", json!({"input_tickets":["x"]}))["rpc_error"],
        -32602
    );
    assert_eq!(
        c.call(
            "sim_step",
            json!({"unit":"native_tick","count": 0,"generation":"1","session":"x"})
        )["rpc_error"],
        -32602
    );
    assert_eq!(
        c.call(
            "input_send",
            json!({"kind":"bus","channel":"CANNOT_ECHO","bytes_hex":"aa"})
        )["rpc_error"],
        -32602
    );
    c.meta["io.modelcontextprotocol/protocolVersion"] = json!("2099-12-31");
    assert_eq!(c.request("ping", json!({}))["error"]["code"], -32022);
    c.meta = json!({"io.modelcontextprotocol/protocolVersion":"2026-07-28"});
    assert_eq!(c.request("ping", json!({}))["error"]["code"], -32602);
    c.meta = Value::Null;
    assert_eq!(c.request("tools/list", json!({}))["error"]["code"], -32602);
    let init = serde_json::from_str(include_str!("mcp/2025-11-25/initialize.json")).unwrap();
    assert_eq!(c.rpc(init)["result"]["protocolVersion"], "2025-11-25");
    c.send(json!({"jsonrpc":"2.0","method":"notifications/initialized"}));
    assert_eq!(c.request("ping", json!({}))["result"], json!({}));
    for (line, code) in [("{".to_string(), -32700), ("x".repeat(68000), -32600)] {
        writeln!(c.proc.stdin.as_mut().unwrap(), "{line}").unwrap();
        let mut reply = String::new();
        c.reader.read_line(&mut reply).unwrap();
        assert_eq!(
            serde_json::from_str::<Value>(&reply).unwrap()["error"]["code"],
            code
        );
        assert_eq!(c.request("ping", json!({}))["result"], json!({}));
    }
}
