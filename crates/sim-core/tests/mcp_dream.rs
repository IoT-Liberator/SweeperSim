#![cfg(all(feature = "mcp", any(target_os = "macos", target_os = "linux")))]
//! A client that knows only what the server tells it does the first half of
//! a firmware job: discover, take the starter crate, add odometry and phase
//! reports, build it with cargo, drive, evaluate, compare and keep a small
//! regression suite. Set SWEEPERSIM_TRANSCRIPT=FILE to record the exchange.

#[path = "mcp_bench/client.rs"]
mod client;

use client::{press, with, Client, Scratch};
use serde_json::{json, Value};
use std::process::Command;

fn build(dir: &std::path::Path) {
    let status = Command::new(env!("CARGO"))
        .args(["build", "--release", "--offline", "-j", "3", "--manifest-path"])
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
            *text = format!("{}… ({} characters)", text.chars().take(120).collect::<String>(), text.chars().count());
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
        out.push_str(&format!("> {} {args}\n< {answer}\n\n", request["params"]["name"].as_str().unwrap()));
    }
    out
}

#[test]
fn the_first_half_of_the_job_through_the_protocol_alone() {
    let ws = Scratch::new("dream");
    let mut c = Client::new(&["--workspace", ws.0.to_str().unwrap(), "--allow-code"]);

    // Discover.
    let catalog = c.ok("sim_catalog", json!({}));
    assert_eq!(catalog["permissions"]["client_code"], true);
    c.ok("resource_read", json!({"uri":"sweepersim://robot/roborock_s50/io"}));
    c.ok("resource_read", json!({"uri":"sweepersim://abi/sil.h"}));

    // Starter firmware, extended with what the guide asks firmware to report.
    let template = c.ok("firmware_template", json!({"directory":"fw"}));
    let fw = ws.0.join("fw");
    let lib = fw.join("src/lib.rs");
    let source = std::fs::read_to_string(&lib).unwrap();
    let anchor = "            Context::Navigation(navigation) => navigation.step(sensors, result),\n";
    assert!(source.contains(anchor));
    let odometry = r#"            Context::Navigation(navigation) => {
                navigation.step(sensors, result);
                report(sensors);
            }
"#;
    let report = r#"
/// Dead reckoning from rim speeds (for the distance) and the gyro (for the turn).
fn report(sensors: &Sensors) {
    use std::cell::Cell;
    thread_local!(static POSE: Cell<(f64, f64, f64)> = const { Cell::new((0.0, 0.0, 0.0)) });
    let ms = sensors.tick / 72_000;
    let (mut x, mut y, mut yaw) = if ms == 0 { (0.0, 0.0, 0.0) } else { POSE.get() };
    let forward = 0.5 * (sensors.wheels[0] + sensors.wheels[1]) * sensors.dt;
    yaw += sensors.gyro[2] * sensors.dt;
    x += forward * yaw.cos();
    y += forward * yaw.sin();
    POSE.set((x, y, yaw));
    if ms == 0 {
        eprintln!("@phase explore");
    }
    if ms % 500 == 0 {
        eprintln!("@pose {x:.3} {y:.3} {yaw:.3}");
    }
}
"#;
    std::fs::write(&lib, source.replace(anchor, odometry) + report).unwrap();
    build(&fw);
    c.ok("firmware_register", template["register"].clone());

    // First wheel turn.
    let key = c.session("room", "mine", "mine");
    let s = key["session"].clone();
    press(&mut c, &key);
    c.ok("sim_run", with(&key, json!({"for_ms":2000})));
    let wheels = c.ok("telemetry_query", json!({"session":s,"fields":["duty_left","wheel_left","x"],"max_points":6}));
    assert!(wheels["rows"].as_array().unwrap().last().unwrap()[2].as_f64().unwrap() > 0.05);

    // Sensors, the first contact, the picture.
    let bump = c.ok("sim_run", with(&key, json!({"for_ms":90000,"until":[{"type":"contact"}]})));
    assert_eq!(bump["stop"]["reason"], "condition", "{bump}");
    c.ok("robot_state", json!({"session":s,"layers":["truth","actuators"]}));
    c.ok("events_read", json!({"session":s,"kinds":["bumper","key","input_applied"]}));
    c.ok("sim_run", with(&key, json!({"for_ms":60000})));
    c.ok("console_read", json!({"session":s,"limit":3}));
    let first = c.ok("run_evaluate", json!({"session":s}));
    let error = first["metrics"]["odometry"]["max_m"].as_f64().unwrap();
    assert!(error < 1.0, "odometry drifts {error} m");
    assert_eq!(first["metrics"]["phases"][0]["name"], "explore");
    c.ok("render", json!({"session":s,"view":"coverage","save_as":"coverage.png"}));

    // Change the firmware, rebuild, reset: the same session runs the new build.
    let nav = fw.join("src/navigation.rs");
    let source = std::fs::read_to_string(&nav).unwrap();
    std::fs::write(&nav, source.replace("const CRUISE: f64 = 0.25;", "const CRUISE: f64 = 0.20;")).unwrap();
    build(&fw);
    let reset = c.ok("session_reset", with(&key, json!({})));
    let key = json!({"session":s,"generation":reset["generation"]});
    press(&mut c, &key);
    c.ok("sim_run", with(&key, json!({"for_ms":30000})));
    let compare = c.ok("run_compare", json!({"a":reset["previous_run"],"b":s}));
    assert_eq!(compare["identical"], false);
    c.ok("session_close", with(&key, json!({})));

    // The regression suite.
    let press_start = json!([{"at_ms":0,"button":"start","hold_ms":200}]);
    let suite = c.ok("batch_run", json!({"slots":{"ap":"mine","mcu":"mine"},"scenarios":[
        {"name":"room moves","scene":"room","duration_ms":30000,"inputs":press_start,
         "assert":[{"metric":"distance_m","op":">","value":2},{"metric":"odometry.max_m","op":"<","value":1}]},
        {"name":"house moves","scene":"house","duration_ms":30000,"inputs":press_start,
         "assert":[{"metric":"coverage.fraction","op":">","value":0.01}]},
        {"name":"waits for start","scene":"room","duration_ms":2000,
         "assert":[{"metric":"distance_m","op":"<","value":0.01}]}]}));
    assert_eq!(suite["passed"], true, "{suite}");

    // Dock and charge, with the docking starter and nothing else.
    let template = c.ok("firmware_template", json!({"directory":"dockfw","variant":"dock"}));
    build(&ws.0.join("dockfw"));
    let mut register = template["register"].clone();
    register["id"] = json!("dock");
    c.ok("firmware_register", register);
    let made = c.ok("session_create", json!({"model":"roborock_s50","scene":"dock_room","battery_soc":0.2,
        "start_pose":[0.8, 2.56, 3.141592653589793],"slots":{"ap":"dock","mcu":"dock"}}));
    let key = json!({"session":made["session"],"generation":made["generation"]});
    let s = key["session"].clone();
    let found = c.ok("sim_run", with(&key, json!({"for_ms":120000,"until":[{"type":"charging"}]})));
    assert_eq!(found["stop"]["reason"], "condition", "{found}");
    c.ok("sim_run", with(&key, json!({"for_ms":60000})));
    let state = c.ok("robot_state", json!({"session":s,"layers":["board","truth"]}));
    let board = &state["board"];
    assert_eq!(board["dock.present"], 1.0, "{state}");
    assert_eq!(board["charge.charging"], 1.0, "{state}");
    assert!(board["battery.current"].as_f64().unwrap() > 0.5, "{state}");
    assert!(board["battery.soc"].as_f64().unwrap() > 0.2, "{state}");
    let charged = c.ok("run_evaluate", json!({"session":s,"assert":[
        {"metric":"battery.docked","op":"==","value":1},
        {"metric":"battery.charging_s","op":">","value":55},
        {"metric":"dock.distance_m","op":"<","value":0.3}]}));
    assert_eq!(charged["passed"], true, "{charged}");
    c.ok("events_read", json!({"session":s,"kinds":["board"]}));
    c.ok("session_close", with(&key, json!({})));

    if let Some(path) = std::env::var_os("SWEEPERSIM_TRANSCRIPT") {
        std::fs::write(path, transcript(&c)).unwrap();
    }
}
