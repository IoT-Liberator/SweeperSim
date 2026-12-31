// SPDX-License-Identifier: Apache-2.0
//! Discovers a starter crate over MCP, adds odometry and phase reports,
//! builds it offline and evaluates a drive. After a rebuild, resetting the
//! session loads the new firmware and batch runs check the Start button. Set SWEEPERSIM_TRANSCRIPT=FILE to record the exchange.

#[path = "common/mcp_client.rs"]
mod client;

use client::{press, with, Client, Scratch};
use serde_json::{json, Value};
use std::process::Command;

fn build(dir: &std::path::Path) {
    let status = Command::new(env!("CARGO"))
        .args([
            "build",
            "--release",
            "--offline",
            "-j",
            "3",
            "--manifest-path",
        ])
        .arg(dir.join("Cargo.toml"))
        .arg("--target-dir")
        .arg(dir.join("target"))
        .status()
        .unwrap();
    assert!(status.success(), "the starter crate must build as written");
}

/// Shorten long strings and arrays so that the transcript stays readable.
fn shorten(value: &mut Value) {
    match value {
        Value::String(text) if text.chars().count() > 160 => {
            *text = format!(
                "{}… ({} characters)",
                text.chars().take(120).collect::<String>(),
                text.chars().count()
            );
        }
        Value::Array(items) => {
            let total = items.len();
            if total > 4 {
                items.truncate(3);
                items.push(json!(format!("… {} more", total - 3)));
            }
            items.iter_mut().for_each(shorten);
        }
        Value::Object(map) => map.values_mut().for_each(shorten),
        _ => {}
    }
}

fn transcript(c: &Client) -> String {
    let mut out = String::new();
    let mut replies = c.received.iter();
    for sent in &c.sent {
        let mut request: Value = serde_json::from_str(sent).unwrap();
        if request.get("id").is_none() || request["method"] != "tools/call" {
            if request.get("id").is_some() {
                replies.next();
            }
            continue;
        }
        let reply: Value = serde_json::from_str(replies.next().unwrap()).unwrap();
        let mut args = request["params"]["arguments"].take();
        let mut answer = reply["result"]["structuredContent"].clone();
        if answer.is_null() {
            answer = reply["error"].clone();
        }
        shorten(&mut args);
        shorten(&mut answer);
        out.push_str(&format!(
            "> {} {args}\n< {answer}\n\n",
            request["params"]["name"].as_str().unwrap()
        ));
    }
    out
}

#[test]
fn discovered_firmware_template_builds_runs_and_evaluates_over_mcp() {
    let ws = Scratch::new("firmware-template");
    let mut c = Client::new(&["--workspace", ws.0.to_str().unwrap(), "--allow-code"]);

    // Discover.
    let catalog = c.ok("sim_catalog", json!({}));
    assert_eq!(catalog["permissions"]["client_code"], true);
    c.ok(
        "resource_read",
        json!({"uri":"sweepersim://firmware-names"}),
    );
    c.ok(
        "resource_read",
        json!({"uri":"sweepersim://example/src/lib.rs"}),
    );

    // Starter firmware, extended with what the guide asks firmware to report.
    let template = c.ok("firmware_template", json!({"directory":"fw"}));
    let fw = ws.0.join("fw");
    let lib = fw.join("src/lib.rs");
    let source = std::fs::read_to_string(&lib).unwrap();
    // Dead reckoning from the encoders (for the distance) and the gyro (for
    // the turn, once its zero is known from standing still), printed on the console.
    let added = [
        ("use sweepersim_firmware::{firmware, Firmware, Input, Output,", "use sweepersim_firmware::{firmware, Firmware, Input, Output, Port,"),
        ("struct Minimal {\n", "struct Minimal {\n    pulses: [Input; 2],\n    gyro: Input,\n    console: Port,\n    pulse_m: f64,\n    last: [f64; 2],\n    pose: [f64; 3],\n    still: [f64; 2],\n"),
        ("        Ok(Self {\n", "        Ok(Self {\n            pulses: [robot.input(\"wheel.left.pulses\")?, robot.input(\"wheel.right.pulses\")?],\n            gyro: robot.input(\"imu.gyro.z\")?,\n            console: robot.port(\"console\")?,\n            pulse_m: std::f64::consts::TAU * robot.figure(\"wheel.radius\")? / robot.figure(\"wheel.pulses_per_turn\")?,\n            last: [0.0; 2],\n            pose: [0.0; 3],\n            still: [0.0; 2],\n"),
        ("        self.going |= step.is_on(self.start);\n", "        self.report(step);\n        self.going |= step.is_on(self.start);\n"),
        ("            [0.3, 0.3]\n", "            [0.5, 0.5]\n"),
    ];
    let mut source = source;
    for (old, new) in added {
        assert!(source.contains(old), "{old}");
        source = source.replace(old, new);
    }
    source += r#"
impl Minimal {
    fn report(&mut self, step: &mut Step) {
        let pulses = self.pulses.map(|input| step.raw(input));
        // Both wheels drive forward or brake here, so the pulses have a sign.
        let forward = 0.5 * (pulses[0] - self.last[0] + pulses[1] - self.last[1]) * self.pulse_m;
        self.last = pulses;
        let [x, y, yaw] = &mut self.pose;
        let ms = step.time_ns() / 1_000_000;
        // The gyro's zero is what it read on average while the robot waited.
        let rate = step.read(self.gyro);
        if !self.going {
            self.still = [self.still[0] + rate, self.still[1] + 1.0];
        }
        *yaw += (rate - self.still[0] / self.still[1].max(1.0)) * 0.001;
        let sign = if step.time_ns() < self.back_until_ns { -1.0 } else { 1.0 };
        *x += sign * forward * yaw.cos();
        *y += sign * forward * yaw.sin();
        if ms == 0 {
            step.send(self.console, b"@phase explore\n");
        }
        if ms % 500 == 0 {
            let line = format!("@pose {:.3} {:.3} {:.3}\n", *x, *y, *yaw);
            step.send(self.console, line.as_bytes());
        }
    }
}
"#;
    std::fs::write(&lib, source).unwrap();
    build(&fw);
    c.ok("firmware_register", template["register"].clone());

    // First wheel turn.
    let whole = |c: &mut Client| {
        let made = c.ok(
            "session_create",
            json!({"model":"roborock_s50","scene":"bathroom","slots":{"all":"mine"}}),
        );
        json!({"session":made["session"],"generation":made["generation"]})
    };
    let key = whole(&mut c);
    let s = key["session"].clone();
    c.ok("sim_run", with(&key, json!({"for_ms":1000})));
    press(&mut c, &key);
    c.ok("sim_run", with(&key, json!({"for_ms":2000})));
    let wheels = c.ok(
        "telemetry_query",
        json!({"session":s,"fields":["wheel.left.duty","wheel.left.speed","x"],"max_points":6}),
    );
    assert!(
        wheels["rows"].as_array().unwrap().last().unwrap()[2]
            .as_f64()
            .unwrap()
            > 0.05
    );

    // Sensors, the first contact, the picture.
    let bump = c.ok(
        "sim_run",
        with(&key, json!({"for_ms":90000,"until":[{"type":"contact"}]})),
    );
    assert_eq!(bump["stop"]["reason"], "condition", "{bump}");
    c.ok(
        "robot_state",
        json!({"session":s,"layers":["truth","actuators"]}),
    );
    c.ok(
        "events_read",
        json!({"session":s,"kinds":["bumper","key","input_applied"]}),
    );
    c.ok("sim_run", with(&key, json!({"for_ms":60000})));
    c.ok("console_read", json!({"session":s,"limit":3}));
    let first = c.ok("run_evaluate", json!({"session":s}));
    let error = first["metrics"]["odometry"]["max_m"].as_f64().unwrap();
    assert!(error < 1.0, "odometry drifts {error} m");
    assert_eq!(first["metrics"]["phases"][0]["name"], "explore");
    c.ok(
        "render",
        json!({"session":s,"view":"coverage","save_as":"coverage.png"}),
    );

    // Change the firmware, rebuild, reset: the same session runs the new build.
    let source = std::fs::read_to_string(&lib).unwrap();
    std::fs::write(&lib, source.replace("[0.5, 0.5]", "[0.4, 0.4]")).unwrap();
    build(&fw);
    let reset = c.ok("session_reset", with(&key, json!({})));
    let key = json!({"session":s,"generation":reset["generation"]});
    c.ok("sim_run", with(&key, json!({"for_ms":1000})));
    press(&mut c, &key);
    c.ok("sim_run", with(&key, json!({"for_ms":30000})));
    let compare = c.ok("run_compare", json!({"a":reset["previous_run"],"b":s}));
    assert_eq!(compare["identical"], false);
    c.ok("session_close", with(&key, json!({})));

    // Pressing Start moves the robot in both scenes. Without Start it waits.
    let press_start = json!([{"at_ms":1000,"button":"start","hold_ms":200}]);
    let suite = c.ok("batch_run", json!({"slots":{"all":"mine"},"scenarios":[
        {"name":"room moves","scene":"bathroom","duration_ms":31000,"inputs":press_start,
         "assert":[{"metric":"distance_m","op":">","value":2},{"metric":"odometry.max_m","op":"<","value":1}]},
        {"name":"house moves","scene":"house","duration_ms":31000,"inputs":press_start,
         "assert":[{"metric":"coverage.fraction","op":">","value":0.004}]},
        {"name":"waits for start","scene":"bathroom","duration_ms":2000,
         "assert":[{"metric":"distance_m","op":"<","value":0.01}]}]}));
    assert_eq!(suite["passed"], true, "{suite}");

    if let Some(path) = std::env::var_os("SWEEPERSIM_TRANSCRIPT") {
        std::fs::write(path, transcript(&c)).unwrap();
    }
}
