// SPDX-License-Identifier: Apache-2.0
//! One session of the simulator with the sweep library in both slots.
use crate::mcp::{Result, Server};
use serde_json::{json, Value};

/// What to create.
pub struct Setup {
    /// None is the S50 with its two processors; else the model name of a robot
    /// whose one processor takes the whole-robot library.
    pub one_processor_model: Option<&'static str>,
    pub scene: String,
    pub start_pose: Option<[f64; 3]>,
    pub battery_soc: Option<f64>,
    /// Workspace path of an input recording to write, and its length.
    pub record: Option<(String, u64)>,
}

impl Setup {
    pub fn scene(scene: &str) -> Self {
        Setup { one_processor_model: None, scene: scene.into(), start_pose: None, battery_soc: None, record: None }
    }
}

pub struct Session<'a> {
    pub server: &'a mut Server,
    id: Value,
    generation: Value,
}

impl<'a> Session<'a> {
    pub fn create(server: &'a mut Server, setup: &Setup) -> Result<Self> {
        let mut args = match setup.one_processor_model {
            Some(model) => json!({"model": model, "scene": setup.scene, "slots": {"all": "sweep-whole"}}),
            // The two processors talk over the wire between them, and nothing else.
            None => json!({"model": "roborock_s50", "scene": setup.scene,
                "slots": {"ap": "sweep", "mcu": "sweep"}, "link": {"baud": 115200}}),
        };
        if let Some(pose) = setup.start_pose {
            args["start_pose"] = json!(pose);
        }
        if let Some(soc) = setup.battery_soc {
            args["battery_soc"] = json!(soc);
        }
        if let Some((path, ms)) = &setup.record {
            args["record_inputs"] = json!({"path": path, "to_ms": ms});
        }
        let reply = server.tool("session_create", args)?;
        Ok(Session { id: reply["session"].clone(), generation: reply["generation"].clone(), server })
    }

    /// A tool that changes the session.
    fn change(&mut self, name: &str, mut args: Value) -> Result<Value> {
        args["session"] = self.id.clone();
        args["generation"] = self.generation.clone();
        self.server.tool(name, args)
    }

    /// A tool that reads it.
    pub fn read(&mut self, name: &str, mut args: Value) -> Result<Value> {
        args["session"] = self.id.clone();
        self.server.tool(name, args)
    }

    pub fn press(&mut self, button: &str) -> Result<()> {
        self.change("input_send", json!({"kind": "button", "button": button, "hold": "200ms"}))?;
        Ok(())
    }

    /// Inject a fault now, for `ms` milliseconds or for good.
    pub fn fault(&mut self, fault: &str, target: &str, ms: Option<u64>, values: Value) -> Result<()> {
        let mut args = json!({"kind": "fault", "fault": fault, "target": target});
        if let Some(ms) = ms {
            args["for_ms"] = json!(ms);
        }
        if !values.is_null() {
            args["values"] = values;
        }
        self.change("input_send", args)?;
        Ok(())
    }

    /// Advance virtual time.
    pub fn run(&mut self, ms: u64) -> Result<()> {
        self.change("sim_run", json!({"for_ms": ms}))?;
        Ok(())
    }

    /// Advance until the robot charges; false when `ms` passed without.
    pub fn run_until_charging(&mut self, ms: u64) -> Result<bool> {
        let reply = self.change("sim_run", json!({"for_ms": ms, "until": [{"type": "charging"}]}))?;
        Ok(reply["stop"]["reason"] == "condition")
    }

    /// True position and heading, which the firmware never sees.
    pub fn truth(&mut self) -> Result<[f64; 3]> {
        let state = self.read("robot_state", json!({"layers": ["truth"]}))?;
        let t = &state["truth"];
        let number = |v: &Value| v.as_f64().ok_or_else(|| format!("unexpected robot_state: {t}"));
        Ok([number(&t["position_m"][0])?, number(&t["position_m"][1])?, number(&t["rpy_rad"][2])?])
    }

    /// Run for `ms` and say whether the robot stayed where it was.
    pub fn stays_put(&mut self, ms: u64) -> Result<bool> {
        let a = self.truth()?;
        self.run(ms)?;
        let b = self.truth()?;
        Ok((a[0] - b[0]).hypot(a[1] - b[1]) < 0.01 && (a[2] - b[2]).abs() < 0.02)
    }

    /// Console lines containing `text`.
    pub fn console(&mut self, text: &str) -> Result<Vec<String>> {
        let mut lines = Vec::new();
        let mut after = 0;
        loop {
            let page = self.read("console_read", json!({"contains": text, "after": after, "limit": 500}))?;
            let found = page["lines"].as_array().cloned().unwrap_or_default();
            lines.extend(found.iter().map(|l| l["text"].as_str().unwrap_or("").to_string()));
            match page["next"].as_u64() {
                Some(next) if next > after && !found.is_empty() => after = next,
                _ => return Ok(lines),
            }
        }
    }

    pub fn metrics(&mut self) -> Result<Value> {
        Ok(self.read("run_evaluate", json!({}))?["metrics"].take())
    }

    /// Save a picture (`top`, `coverage`, `scan` or `map`) in the workspace.
    pub fn picture(&mut self, view: &str, path: &str) -> Result<()> {
        self.read("render", json!({"view": view, "format": "png", "max_px": 900, "save_as": path}))?;
        Ok(())
    }

    pub fn close(mut self) -> Result<()> {
        self.change("session_close", json!({}))?;
        Ok(())
    }
}
