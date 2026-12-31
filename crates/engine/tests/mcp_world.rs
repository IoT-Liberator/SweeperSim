// SPDX-License-Identifier: Apache-2.0
//! World authoring and reading, assertions, map error in metres, parallel
//! batches, the offline-buildable firmware template, docking figures and the rejection of
//! arguments nothing uses. Build the public firmware artifacts into the same
//! target directory first (docs/mcp.md, Tests).

#[path = "common/mcp_client.rs"]
mod client;

use client::{with, Client, Scratch};
use serde_json::{json, Value};
use std::path::Path;
use std::process::Command;

/// Builds the drive firmware. The `good` variant drives straight ahead indefinitely.
fn compile(dir: &Path, kind: &str) -> String {
    client::compile_firmware(
        dir,
        "fixtures/mcp_drive_firmware.rs",
        kind,
        Some(&format!("kind=\"{kind}\"")),
    )
}

fn server(ws: &Scratch, kinds: &[&str]) -> Client {
    let mut c = Client::new(&["--workspace", ws.0.to_str().unwrap(), "--allow-code"]);
    for kind in kinds {
        let path = compile(&ws.0, kind);
        c.ok(
            "firmware_register",
            json!({"id":kind,"kind":"firmware_library","path":path}),
        );
    }
    c
}

/// A 3 x 1 m corridor, the robot at its left end looking right.
fn corridor(more: Value) -> Value {
    with(
        &json!({"width_m":3,"height_m":1,"start_pose":[0.5,0.5,0]}),
        more,
    )
}

fn scene_data(c: &mut Client, id: &str) -> Value {
    let uri = format!("sweepersim://scene/{id}.json");
    let mut text = String::new();
    let mut offset = 0;
    loop {
        let part = c.ok(
            "resource_read",
            json!({"uri":uri,"offset":offset,"limit":32000}),
        );
        text.push_str(part["text"].as_str().unwrap());
        match part["next_offset"].as_u64() {
            Some(next) => offset = next,
            None => return serde_json::from_str(&text).unwrap(),
        }
    }
}

struct Drive {
    x: f64,
    bumps: usize,
    cliffs: usize,
}

/// Drive straight across a scene for `ms`.
fn drive(c: &mut Client, id: &str, scene: Value, ms: u64) -> Drive {
    c.ok("scene_register", json!({"id":id,"scene":scene}));
    let key = c.session(id, "good", "good");
    c.ok("sim_run", with(&key, json!({"for_ms":ms})));
    let metrics = c.ok("run_evaluate", json!({"session":key["session"]}))["metrics"].clone();
    c.ok("session_close", key);
    Drive {
        x: metrics["final_pose"]["x"].as_f64().unwrap(),
        bumps: metrics["collisions"]["count"].as_u64().unwrap() as usize,
        cliffs: metrics["cliff_events"].as_u64().unwrap() as usize,
    }
}

#[test]
fn authored_features_act_on_the_robot() {
    let ws = Scratch::new("world");
    let mut c = server(&ws, &["good", "strong"]);
    // Flat floor materials and a low strip are passed by a firmware with the
    // duty for it; a weak one stalls on the strip.
    c.ok("scene_register", json!({"id":"carpet","scene":corridor(json!({
        "surfaces":[{"rect":[0.9,0.1,1.2,0.9],"material":"low_pile_carpet"},{"rect":[1.3,0.1,1.6,0.9],"material":"dry_tile","height_m":0.006}],
        "thresholds":[{"from":[2.3,0.05],"to":[2.3,0.95],"height_m":0.008,"material":"metal"}]}))}));
    let key = c.session("carpet", "strong", "strong");
    c.ok(
        "input_send",
        with(
            &key,
            json!({"kind":"button","button":"start","hold":"200ms"}),
        ),
    );
    c.ok("sim_run", with(&key, json!({"for_ms":14000})));
    let flat = c.ok("run_evaluate", json!({"session":key["session"]}))["metrics"].clone();
    let x = flat["final_pose"]["x"].as_f64().unwrap();
    assert!(x > 2.5 && flat["cliff_events"] == 0, "{flat}");
    c.ok("session_close", key);
    let leg = drive(
        &mut c,
        "leg",
        corridor(json!({"legs":[{"at":[1.5,0.5],"radius_m":0.02}]})),
        14000,
    );
    assert!(leg.bumps > 0 && leg.x < 1.45, "{} {}", leg.x, leg.bumps);
    let low = drive(
        &mut c,
        "low",
        corridor(json!({"overhangs":[{"rect":[1.4,0.1,1.8,0.9],"clearance_m":0.06}]})),
        14000,
    );
    assert!(low.bumps > 0 && low.x < 1.4, "{} {}", low.x, low.bumps);
    let high = drive(
        &mut c,
        "high",
        corridor(json!({"overhangs":[{"rect":[1.4,0.1,1.8,0.9],"clearance_m":0.15}]})),
        14000,
    );
    assert!(high.bumps == 0 && high.x > 1.8, "{} {}", high.x, high.bumps);
    let drop = drive(
        &mut c,
        "drop",
        corridor(json!({"drops":[{"rect":[1.5,0,2.2,1]}]})),
        14000,
    );
    assert!(drop.cliffs > 0, "no cliff seen, x {}", drop.x);
    let sofa = drive(
        &mut c,
        "sofa",
        corridor(json!({"soft":[{"kind":"sofa","at":[1.9,0.5],"size_m":[0.5,0.7,0.35]}]})),
        14000,
    );
    assert!(sofa.bumps > 0, "{}", sofa.x);
    let pane = drive(
        &mut c,
        "pane",
        corridor(json!({"glass":[{"from":[1.5,0],"to":[1.5,1]}]})),
        14000,
    );
    assert!(pane.bumps > 0 && pane.x < 1.45, "{} {}", pane.x, pane.bumps);
    // A door is an opening in a wall.
    let shut = drive(
        &mut c,
        "shut",
        corridor(json!({"walls":[[1.4,0,1.5,1]]})),
        14000,
    );
    let door = drive(
        &mut c,
        "door",
        corridor(json!({"walls":[[1.4,0,1.5,1]],"doors":[[1.4,0.1,1.5,0.9]]})),
        14000,
    );
    assert!(
        shut.bumps > 0 && door.bumps == 0 && door.x > 1.8,
        "{} {} {}",
        shut.bumps,
        door.bumps,
        door.x
    );
    // Registering gives the same data back, and the drawing marks it.
    let data = scene_data(&mut c, "carpet");
    assert_eq!(data["scene"]["thresholds"][0]["height_m"], 0.008);
    assert!(data["legend"].as_str().unwrap().contains("overhangs"));
    let drawn = c.ok("resource_read", json!({"uri":"sweepersim://scene/leg"}))["text"]
        .as_str()
        .unwrap()
        .to_owned();
    assert!(drawn.lines().skip(2).any(|l| l.contains('o')), "{drawn}");

    // What cannot be done is an error that says so.
    for (scene, word) in [
        (corridor(json!({"stairs":[]})), "no use for"),
        (corridor(json!({"version":2})), "reads version 1"),
        (
            corridor(json!({"legs":[{"at":[1.5,0.5],"radius_m":0.02,"colour":"red"}]})),
            "no use for",
        ),
        (
            corridor(json!({"surfaces":[{"rect":[1,0.1,1.5,0.9],"material":"shag"}]})),
            "material",
        ),
        (
            corridor(json!({"soft":[{"kind":"curtain","at":[1.5,0.5]}]})),
            "sofa or beanbag",
        ),
        (
            corridor(json!({"drop":[1,1,1,0],"legs":[{"at":[1.5,0.5],"radius_m":0.02}]})),
            "drops",
        ),
        (
            corridor(json!({"legs":[{"at":[0.55,0.5],"radius_m":0.02}]})),
            "start",
        ),
        (corridor(json!({"drops":[{"rect":[0.4,0,0.9,1]}]})), "start"),
        (corridor(json!({"walls":[[0,0,"x",1]]})), "rectangle"),
        (
            corridor(json!({"thresholds":[{"from":[1,0],"to":[1,1],"height_m":0.2}]})),
            "height_m",
        ),
        (corridor(json!({"doors":[[0,0.2,0.1,0.8]]})), "border"),
        (
            corridor(json!({"glass":[{"from":[0.6,0],"to":[0.6,1]}]})),
            "start",
        ),
    ] {
        let error = c.fails(
            "scene_register",
            json!({"id":"bad","scene":scene}),
            "invalid_argument",
        );
        assert!(format!("{error}").contains(word), "{error}");
    }
}

#[test]
fn the_default_house_can_be_read() {
    let ws = Scratch::new("house");
    let mut c = server(&ws, &[]);
    let data = scene_data(&mut c, "house");
    let scene = &data["scene"];
    let count = |key: &str| scene[key].as_array().map_or(0, Vec::len);
    assert!(
        scene["surfaces"]
            .as_array()
            .unwrap()
            .iter()
            .any(|s| s["material"] == "low_pile_carpet"),
        "{scene}"
    );
    assert!(count("thresholds") >= 3, "{}", scene["thresholds"]);
    let kinds: Vec<&str> = scene["soft"]
        .as_array()
        .unwrap()
        .iter()
        .filter_map(|s| s["kind"].as_str())
        .collect();
    assert_eq!(kinds, ["beanbag", "sofa"]);
    assert!(count("legs") >= 4, "{}", scene["legs"]);
    assert!(count("overhangs") >= 1);
    let drawn = c.ok(
        "resource_read",
        json!({"uri":"sweepersim://scene/house","limit":32000}),
    )["text"]
        .as_str()
        .unwrap()
        .to_owned();
    let plan: String = drawn.lines().skip(2).collect();
    for mark in ['c', '~', '=', 'o'] {
        assert!(plan.contains(mark), "no {mark}\n{drawn}");
    }
    // Every built-in scene can be registered again from what is read.
    for id in ["bathroom", "dock_room", "house", "house_dock"] {
        let data = scene_data(&mut c, id);
        c.ok(
            "scene_register",
            json!({"id":format!("copy_{id}"),"scene":data["scene"]}),
        );
    }
    let key = c.demo("copy_house");
    c.ok("sim_run", with(&key, json!({"for_ms":500})));
    c.ok("session_close", key);
}

#[test]
fn assertions_say_what_was_seen() {
    let ws = Scratch::new("assert");
    let mut c = server(&ws, &["mapper"]);
    c.ok(
        "scene_register",
        json!({"id":"corridor","scene":corridor(json!({}))}),
    );
    let key = c.session("corridor", "mapper", "mapper");
    c.ok("sim_run", with(&key, json!({"for_ms":20000})));
    let session = key["session"].clone();
    let metrics = c.ok("run_evaluate", json!({"session":session}))["metrics"].clone();

    // Map error in metres, before and after the best rigid offset.
    let map = &metrics["map"];
    let n = |v: &Value| v.as_f64().unwrap();
    assert!(
        n(&map["wall_error_rms_m"]) > 0.04
            && n(&map["wall_error_p95_m"]) >= n(&map["wall_error_rms_m"]),
        "{map}"
    );
    assert!(n(&map["aligned"]["wall_error_rms_m"]) < 0.04, "{map}");
    assert!(
        (n(&map["aligned"]["offset"]["dx_m"]) + 0.1).abs() < 0.02,
        "{map}"
    );
    assert!(
        (n(&map["aligned"]["offset"]["dy_m"]) + 0.05).abs() < 0.02,
        "{map}"
    );

    let end = metrics["final_pose"].clone();
    let good = json!([
        {"metric":"map.aligned.wall_error_rms_m","op":"<","value":0.04},
        {"event":"bumper","op":">=","value":1},
        {"event":"cliff","op":"==","value":0},
        {"console":"@phase mapped"},
        {"console":"@pose","op":">","value":3,"from_ms":1000},
        {"still_after_ms":19000,"tolerance_m":0.05},
        {"pose_within":{"x":end["x"],"y":end["y"],"radius_m":0.05}},
        {"phase_order":["forward","mapped"]},
    ]);
    let checked = c.ok("run_evaluate", json!({"session":session,"assert":good}));
    assert_eq!(checked["passed"], true, "{checked}");
    let bad = json!([
        {"event":"bumper","op":"==","value":0},
        {"console":"never printed"},
        {"still_after_ms":0},
        {"pose_within":{"x":0.5,"y":0.5,"radius_m":0.1}},
        {"docked":true},
        {"charging":true},
        {"phase_order":["mapped","forward"]},
        {"still_after_ms":30000},
    ]);
    let checked = c.ok("run_evaluate", json!({"session":session,"assert":bad}));
    let results = checked["assertions"].as_array().unwrap();
    assert!(
        results
            .iter()
            .all(|r| r["pass"] == false && r["seen"].as_str().is_some_and(|s| s.len() > 8)),
        "{checked}"
    );
    assert!(
        results[6]["seen"]
            .as_str()
            .unwrap()
            .contains("forward, mapped"),
        "{checked}"
    );
    for wrong in [
        json!([{"metric":"distance_m","op":">","value":0,"which":"left"}]),
        json!([{"event":"bumper","console":"x"}]),
        json!([{"event":"sneeze"}]),
        json!([{"pose_within":{"x":0,"y":0}}]),
        json!([{}]),
    ] {
        c.fails(
            "run_evaluate",
            json!({"session":session,"assert":wrong}),
            "invalid_argument",
        );
    }
    c.ok("session_close", json!({"session":session}));
}

/// Without host times, which differ between any two runs.
fn timeless(mut v: Value) -> Value {
    match &mut v {
        Value::Object(o) => {
            o.retain(|k, _| !matches!(k.as_str(), "wall_ms" | "wall_rate" | "parallel"));
            for x in o.values_mut() {
                *x = timeless(x.take());
            }
        }
        Value::Array(a) => a.iter_mut().for_each(|x| *x = timeless(x.take())),
        _ => {}
    }
    v
}

#[test]
fn parallel_batches_equal_sequential_ones_and_pin_the_build() {
    let ws = Scratch::new("parallel");
    let mut c = server(&ws, &["good", "crash"]);
    let scenarios = json!([
        {"name":"room","scene":"bathroom","duration_ms":3000,"inputs":[{"at_ms":500,"button":"start"}],
         "assert":[{"metric":"distance_m","op":">","value":100}]},
        {"name":"house","scene":"house","duration_ms":2000,"inputs":[
            {"at_ms":200,"kind":"fault","fault":"push","target":"robot","values":{"force_x":2},"for_ms":100},
            {"at_ms":900,"button":"dock","hold":"50ms"}]},
        {"name":"faulted","scene":"bathroom","duration_ms":2000,"faults":[{"fault":"lift","target":"robot","at_ms":100}],
         "assert":[{"event":"disturbance","value":1}]},
        {"name":"seeded","scene":"dock_room","duration_ms":1500,"seed":4},
    ]);
    let slots = json!({"ap":"good","mcu":"good"});
    let one = c.ok("batch_run", json!({"slots":slots,"scenarios":scenarios}));
    assert_eq!(
        (one["parallel"].as_u64(), one["failed"].as_u64()),
        (Some(1), Some(1)),
        "{one}"
    );
    assert!(
        one["results"][0]["failed_assertions"][0]["seen"]
            .as_str()
            .unwrap()
            .contains("distance_m ="),
        "{one}"
    );
    let two = c.ok(
        "batch_run",
        json!({"slots":slots,"scenarios":scenarios,"parallel":2}),
    );
    assert_eq!(two["parallel"], 2);
    // The run ids differ: they count over the server's life.
    let strip = |v: &Value| {
        let mut v = timeless(v.clone());
        for row in v["results"].as_array_mut().unwrap() {
            assert!(row.as_object_mut().unwrap().remove("run").is_some());
        }
        v
    };
    assert_eq!(strip(&one), strip(&two));
    for i in 0..4 {
        let same = c.ok(
            "run_compare",
            json!({"a":one["results"][i]["run"],"b":two["results"][i]["run"]}),
        );
        assert_eq!(same["identical"], true, "{i}: {same}");
    }
    c.fails(
        "batch_run",
        json!({"slots":slots,"scenarios":scenarios,"parallel":10000}),
        "limit_exceeded",
    );
    c.fails("batch_run", json!({"slots":slots,"scenarios":[{"scene":"bathroom","duration_ms":100,"inputs":[{"at_ms":10,"kind":"uart","text":"x"}]}]}), "unsupported");
    for bad in [
        json!({"at_ms":10,"button":"start","for_ms":5}),
        json!({"at_ms":10,"kind":"fault","fault":"lift","target":"robot","button":"start"}),
        json!({"at_ms":500,"button":"start"}),
    ] {
        c.fails("batch_run", json!({"slots":slots,"scenarios":[{"scene":"bathroom","duration_ms":100,"inputs":[bad]}]}), "invalid_argument");
    }

    // A rebuild while the batch runs does not reach its later scenarios.
    let good =
        ws.0.join(format!("libgood{}", std::env::consts::DLL_SUFFIX));
    let crash =
        ws.0.join(format!("libcrash{}", std::env::consts::DLL_SUFFIX));
    let original = std::fs::read(&good).unwrap();
    let many: Vec<Value> = (0..6)
        .map(|_| json!({"scene":"house","duration_ms":8000}))
        .collect();
    let rebuild = std::thread::spawn(move || {
        std::thread::sleep(std::time::Duration::from_millis(400));
        std::fs::copy(&crash, &good).unwrap();
        good
    });
    let pinned = c.ok("batch_run", json!({"slots":slots,"scenarios":many}));
    let good = rebuild.join().unwrap();
    assert_eq!(pinned["failed"], 0, "{pinned}");
    assert_eq!(
        pinned["artifacts"]["ap"]["digest"],
        one["artifacts"]["ap"]["digest"]
    );
    std::fs::write(good, original).unwrap();
}

#[test]
fn the_template_builds_offline_and_drives() {
    let ws = Scratch::new("template");
    let mut c = server(&ws, &[]);
    let template = c.ok("firmware_template", json!({"directory":"fw"}));
    let fw = ws.0.join("fw");
    let status = Command::new(env!("CARGO"))
        .args([
            "build",
            "--release",
            "--offline",
            "-j",
            "3",
            "--manifest-path",
        ])
        .arg(fw.join("Cargo.toml"))
        .arg("--target-dir")
        .arg(fw.join("target"))
        .status()
        .unwrap();
    assert!(status.success(), "the starter crate must build as written");
    c.ok("firmware_register", template["register"].clone());
    let made = c.ok(
        "session_create",
        json!({"model":"roborock_s50","scene":"bathroom","slots":{"all":"mine"}}),
    );
    let key = json!({"session":made["session"],"generation":made["generation"]});
    c.ok(
        "input_send",
        with(
            &key,
            json!({"kind":"button","button":"start","hold":"200ms"}),
        ),
    );
    c.ok("sim_run", with(&key, json!({"for_ms":8000})));
    let metrics = c.ok("run_evaluate", json!({"session":made["session"]}))["metrics"].clone();
    assert!(metrics["distance_m"].as_f64().unwrap() > 0.3, "{metrics}");
    c.ok("session_close", key);
}

#[test]
fn docking_figures_are_zero_when_seated() {
    let ws = Scratch::new("seated");
    let mut c = server(&ws, &[]);
    let dock = scene_data(&mut c, "dock_room")["scene"]["dock"].clone();
    let [x, y, yaw] = [0, 1, 2].map(|i| dock[i].as_f64().unwrap());
    let seated = [
        x + 0.232 * yaw.cos(),
        y + 0.232 * yaw.sin(),
        yaw + std::f64::consts::PI,
    ];
    let made = c.ok(
        "session_create",
        json!({"model":"roborock_s50","scene":"dock_room","start_pose":seated,
        "slots":{"all":"minimal_universal"}}),
    );
    let key = json!({"session":made["session"],"generation":made["generation"]});
    c.ok("sim_run", with(&key, json!({"for_ms":500})));
    let state = c.ok("robot_state", json!({"session":made["session"]}));
    for figures in [
        state["dock"].clone(),
        c.ok("run_evaluate", json!({"session":made["session"]}))["metrics"]["dock"].clone(),
    ] {
        assert!(figures["distance_m"].as_f64().unwrap() < 0.005, "{figures}");
        assert!(
            figures["heading_error_rad"].as_f64().unwrap() < 0.02,
            "{figures}"
        );
        assert!(
            (figures["from_station_origin_m"].as_f64().unwrap() - 0.232).abs() < 0.005,
            "{figures}"
        );
    }
    let other = c.ok(
        "robot_state",
        json!({"session":made["session"],"layers":["sensors"]}),
    );
    assert!(other.get("dock").is_none(), "{other}");
    c.ok("session_close", key);
}

/// Every schema object that lists members refuses others.
fn closed(schema: &Value, at: &str) {
    if schema["properties"].is_object() {
        assert_eq!(schema["additionalProperties"], false, "{at}");
    }
    for (name, inner) in schema["properties"].as_object().into_iter().flatten() {
        closed(inner, &format!("{at}.{name}"));
    }
    if schema["items"].is_object() {
        closed(&schema["items"], &format!("{at}[]"));
    }
}

#[test]
fn every_tool_refuses_arguments_it_does_not_use() {
    let ws = Scratch::new("strict");
    let mut c = server(&ws, &["good"]);
    let tools = c.tools.clone();
    // A member outside the schema, for every tool.
    for tool in &tools {
        let name = tool["name"].as_str().unwrap();
        closed(&tool["inputSchema"], name);
        let mut args = serde_json::Map::new();
        for required in tool["inputSchema"]["required"]
            .as_array()
            .into_iter()
            .flatten()
        {
            let required = required.as_str().unwrap();
            let property = &tool["inputSchema"]["properties"][required];
            let value = match (property["type"].as_str(), property["enum"].as_array()) {
                (_, Some(choices)) => choices[0].clone(),
                (Some("object"), _) if required == "slots" => json!({"ap":"good"}),
                (Some("array"), _) => json!([{"scene":"bathroom","duration_ms":1}]),
                _ => json!("0"),
            };
            args.insert(required.into(), value);
        }
        args.insert("nonsense".into(), json!(1));
        let reply = c.call(name, Value::Object(args));
        assert_eq!(reply["rpc_error"], -32602, "{name}: {reply}");
        assert!(
            reply["rpc_message"]
                .as_str()
                .unwrap()
                .contains("unknown member"),
            "{name}: {reply}"
        );
    }

    // Members of the schema that the chosen mode does not use.
    let made = c.ok(
        "session_create",
        json!({"model":"roborock_s50","scene":"bathroom","slots":{"ap":"good","mcu":"good"}}),
    );
    let key = json!({"session":made["session"],"generation":made["generation"]});
    let create =
        json!({"model":"roborock_s50","scene":"bathroom","slots":{"ap":"good","mcu":"good"}});
    let batch = |scenario: Value| json!({"slots":{"ap":"good","mcu":"good"},"scenarios":[with(&json!({"scene":"bathroom","duration_ms":100}), scenario)]});
    c.ok("session_close", key.clone());
    for args in [
        with(&create, json!({"duration_ms":100})),
        with(&create, json!({"sync":"serial"})),
        with(&create, json!({"sync":"parallel"})),
        with(
            &create,
            json!({"link":{"faults":[{"kind":"drop","delay_ms":5}]}}),
        ),
    ] {
        c.fails("session_create", args, "invalid_argument");
    }
    let made = c.ok("session_create", create.clone());
    let key = json!({"session":made["session"],"generation":made["generation"]});
    let s = made["session"].clone();
    let input = |more: Value| with(&key, more);
    let cases: Vec<(&str, Vec<Value>)> = vec![
        ("sim_catalog", vec![]),
        // Checked above, with no session open.
        ("session_create", vec![]),
        ("session_start", vec![]),
        (
            "session_status",
            vec![json!({"wait_ms":5}), json!({"input_tickets":["i1"]})],
        ),
        ("sim_step", vec![]),
        (
            "sim_run",
            vec![
                input(json!({"until":[{"type":"contact","x":1}]})),
                input(json!({"until":[{"type":"distance","meters":1,"text":"a"}]})),
            ],
        ),
        ("sim_pause", vec![]),
        (
            "input_send",
            vec![
                input(json!({"kind":"button","button":"start","hold":"1ms","for_ms":5})),
                input(json!({"kind":"fault","fault":"lift","target":"robot","button":"start"})),
                input(
                    json!({"kind":"fault","fault":"lift","target":"robot","active":false,"for_ms":5}),
                ),
                input(json!({"kind":"uart","text":"x","hold":"1ms"})),
            ],
        ),
        (
            "mcu_inspect",
            vec![with(&key, json!({"what":"registers","address":0}))],
        ),
        ("robot_state", vec![]),
        ("session_reset", vec![]),
        ("session_replay", vec![json!({"session":s,"run":"run1"})]),
        ("session_close", vec![]),
        (
            "events_read",
            vec![
                json!({"session":s,"run":"run1"}),
                json!({"session":s,"kinds":["sneeze"]}),
            ],
        ),
        ("console_read", vec![json!({"session":s,"run":"run1"})]),
        ("telemetry_query", vec![json!({"session":s,"run":"run1"})]),
        (
            "render",
            vec![
                json!({"session":s,"format":"svg","max_px":100}),
                json!({"session":s,"run":"run1"}),
            ],
        ),
        ("run_evaluate", vec![json!({"session":s,"run":"run1"})]),
        ("run_compare", vec![]),
        (
            "run_export",
            vec![
                json!({"session":s,"path":"a","slot":"ap"}),
                json!({"session":s,"path":"a","from_ms":1}),
                json!({"session":s,"path":"a","to_ms":1}),
                json!({"session":s,"run":"run1","path":"a","what":"steps"}),
            ],
        ),
        ("batch_run", vec![]),
        (
            "firmware_register",
            vec![json!({"id":"x","kind":"firmware_library","path":"libgood.so","kernel":"x"})],
        ),
        ("firmware_replay", vec![]),
        ("firmware_template", vec![]),
        (
            "scene_register",
            vec![json!({"id":"x","scene":{},"path":"x"})],
        ),
        ("resource_read", vec![]),
    ];
    for tool in &tools {
        assert!(
            cases.iter().any(|c| tool["name"] == c.0),
            "no cases listed for {}",
            tool["name"]
        );
    }
    for (name, calls) in cases {
        for args in calls {
            let reply = c.call(name, args.clone());
            let code = reply["error"]["code"].as_str().unwrap_or("");
            assert!(
                matches!(code, "invalid_argument" | "not_found") || reply["rpc_error"] == -32602,
                "{name} {args}: {reply}"
            );
            assert!(
                code != "not_found" || name == "firmware_register",
                "{name} {args}: {reply}"
            );
        }
    }
    c.ok("session_close", json!({"session":s}));
    // Batch scenarios are as strict, and nothing runs before the refusal.
    for scenario in [
        json!({"until":[{"type":"cliff","radius_m":1}]}),
        json!({"inputs":[{"at_ms":1,"button":"start","hold_ms":5,"hold":"5ms"}]}),
        json!({"inputs":[{"at_ms":1,"button":"start","text":"a"}]}),
        json!({"assert":[{"docked":true,"value":1}]}),
    ] {
        c.fails("batch_run", batch(scenario), "invalid_argument");
    }
}
