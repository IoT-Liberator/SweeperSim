// SPDX-License-Identifier: Apache-2.0
//! A minimal Model Context Protocol client over stdio: one JSON-RPC message
//! per line.
use serde_json::{json, Value};
use std::io::{BufRead, BufReader, Write};
use std::path::Path;
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};

pub type Result<T> = std::result::Result<T, String>;

pub struct Server {
    child: Child,
    input: Option<ChildStdin>,
    output: BufReader<ChildStdout>,
    id: u64,
}

impl Server {
    /// Start `sweepersim mcp` on the workspace, allowed to run our library.
    pub fn start(sweepersim: &Path, workspace: &Path) -> Result<Self> {
        let mut child = Command::new(sweepersim)
            .args(["mcp", "--robot", "roborock_s50", "--robot", "switchbot_k10_plus", "--allow-code", "--workspace"])
            .arg(workspace)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .map_err(|e| format!("cannot start {}: {e}", sweepersim.display()))?;
        let input = child.stdin.take();
        let output = BufReader::new(child.stdout.take().ok_or("no pipe")?);
        let mut server = Server { child, input, output, id: 0 };
        server.request(
            "initialize",
            json!({"protocolVersion": "2025-11-25", "capabilities": {},
                   "clientInfo": {"name": "sweep-client", "version": env!("CARGO_PKG_VERSION")}}),
        )?;
        server.send(&json!({"jsonrpc": "2.0", "method": "notifications/initialized"}))?;
        Ok(server)
    }

    fn send(&mut self, message: &Value) -> Result<()> {
        let pipe = self.input.as_mut().ok_or("server input closed")?;
        writeln!(pipe, "{message}").and_then(|()| pipe.flush()).map_err(|e| e.to_string())
    }

    fn request(&mut self, method: &str, params: Value) -> Result<Value> {
        self.id += 1;
        self.send(&json!({"jsonrpc": "2.0", "id": self.id, "method": method, "params": params}))?;
        loop {
            let mut line = String::new();
            if self.output.read_line(&mut line).map_err(|e| e.to_string())? == 0 {
                return Err("the server closed the connection".into());
            }
            let mut reply: Value = serde_json::from_str(&line).map_err(|e| e.to_string())?;
            // anything else is a notification
            if reply["id"] == self.id {
                if !reply["error"].is_null() {
                    return Err(format!("{method}: {}", reply["error"]));
                }
                return Ok(reply["result"].take());
            }
        }
    }

    /// Call a tool; a refusal or failure is an error.
    pub fn tool(&mut self, name: &str, arguments: Value) -> Result<Value> {
        let mut result = self.request("tools/call", json!({"name": name, "arguments": arguments}))?;
        if result["isError"] == true {
            return Err(format!("{name}: {}", result["content"][0]["text"].as_str().unwrap_or("failed")));
        }
        Ok(result["structuredContent"].take())
    }
}

impl Drop for Server {
    fn drop(&mut self) {
        // closing the input ends the server and its session
        self.input.take();
        let _ = self.child.wait();
    }
}
