// SPDX-License-Identifier: Apache-2.0
//! MCP discovery, run control, telemetry and export, with checks for
//! deterministic runs, resource limits and firmware failure containment. Build the public firmware artifacts into the
//! same target directory first (docs/mcp.md, Tests).

#[path = "common/mcp_client.rs"]
mod client;
#[path = "common/echo.rs"]
mod echo_image;

use client::{press, with, Client, Scratch};
use serde_json::{json, Value};
use std::path::Path;

fn compile(dir: &Path, kind: &str) -> String {
    client::compile_firmware(
        dir,
        "fixtures/mcp_drive_firmware.rs",
        kind,
        Some(&format!("kind=\"{kind}\"")),
    )
}

fn register(c: &mut Client, id: &str, kind: &str, path: &str) {
    c.ok(
        "firmware_register",
        json!({"id":id,"kind":kind,"path":path}),
    );
}

fn open_server(ws: &Scratch) -> Client {
    Client::new(&[
        "--workspace",
        ws.0.to_str().unwrap(),
        "--allow-code",
        "--hang-timeout-s",
        "10",
    ])
}

#[test]
fn discovery_needs_no_repository() {
    let mut c = Client::new(&[]);
    let catalog = c.ok("sim_catalog", json!({}));
    assert_eq!(catalog["permissions"]["client_code"], false);
    // The packaged scenes, the default also with its dock, and the dock room.
    let scenes = catalog["scenes"].as_array().unwrap();
    assert_eq!(scenes.len(), sweepersim_engine::PACKAGED_SCENES.len() + 2);
    let room = scenes.iter().find(|s| s["id"] == catalog["scene"]).unwrap();
    assert_eq!(room["class"], catalog["class"]);
    // One spelling for what a session does not provide.
    assert!(
        catalog["not_modelled"].is_array() && catalog.get("not_modeled").is_none(),
        "{catalog}"
    );
    let listed = c.rpc("resources/list", json!({}))["result"]["resources"]
        .as_array()
        .unwrap()
        .clone();
    assert!(listed.len() >= 16);
    for resource in &listed {
        let read = c.rpc("resources/read", json!({"uri":resource["uri"]}));
        assert!(
            read["result"]["contents"][0]["text"]
                .as_str()
                .is_some_and(|t| t.len() > 100),
            "{resource}"
        );
    }
    let first = c.ok(
        "resource_read",
        json!({"uri":"sweepersim://firmware-names","limit":100}),
    );
    assert_eq!(first["next_offset"], 100);
    let rest = c.ok(
        "resource_read",
        json!({"uri":"sweepersim://firmware-names","offset":100}),
    );
    assert!(rest["text"].as_str().unwrap().contains("battery.voltage"));
    c.fails(
        "resource_read",
        json!({"uri":"sweepersim://nope"}),
        "not_found",
    );
    assert_eq!(
        c.rpc("resources/read", json!({"uri":"file:///etc/passwd"}))["error"]["code"],
        -32602
    );
    let prompts = c.rpc("prompts/list", json!({}))["result"]["prompts"]
        .as_array()
        .unwrap()
        .clone();
    assert_eq!(prompts.len(), 3);
    for prompt in &prompts {
        let got = c.rpc("prompts/get", json!({"name":prompt["name"]}));
        let text = got["result"]["messages"][0]["content"]["text"]
            .as_str()
            .unwrap();
        // A scene a prompt asks for is one the catalog has.
        if let Some((_, after)) = text.split_once("over scenes ") {
            for name in after.split_once(" and your own").unwrap().0.split(", ") {
                assert!(
                    scenes.iter().any(|s| s["id"] == name),
                    "{}: no scene {name}",
                    prompt["name"]
                );
            }
        }
    }
    // Argument errors name the schema, never the client's values.
    let bad = c.call(
        "sim_run",
        json!({"session":"x","generation":"0","for_ms":"CANNOT_ECHO"}),
    );
    assert_eq!(bad["rpc_error"], -32602);
    assert!(
        bad["rpc_message"].as_str().unwrap().contains("for_ms"),
        "{bad}"
    );
    let bad = c.call("sim_catalog", json!({"CANNOT_ECHO":1}));
    assert!(!bad.to_string().contains("CANNOT_ECHO"));
    // Without launch options nothing touches files or runs client code.
    c.fails(
        "firmware_register",
        json!({"id":"x","kind":"firmware_library","path":"x"}),
        "permission_denied",
    );
    c.fails(
        "firmware_template",
        json!({"directory":"x"}),
        "permission_denied",
    );
    let key = c.demo("bathroom");
    c.fails(
        "render",
        json!({"session":key["session"],"save_as":"a.png"}),
        "permission_denied",
    );
    c.fails(
        "run_export",
        json!({"session":key["session"],"path":"a.ndjson"}),
        "permission_denied",
    );
}

#[test]
fn observe_evaluate_render_and_export() {
    let ws = Scratch::new("observe");
    let mut c = open_server(&ws);
    let key = c.demo("bathroom");
    let s = key["session"].clone();
    press(&mut c, &key);
    let step = c.ok(
        "sim_step",
        with(&key, json!({"unit":"native_tick","count":100})),
    );
    assert_eq!(step["clock"]["committed_ns"], "100000000");
    let run = c.ok("sim_run", with(&key, json!({"for_ms":30000})));
    assert_eq!(run["stop"]["reason"], "time");
    assert_eq!(run["clock"]["committed_ns"], "30100000000");
    assert!(run["summary"]["bumps"].is_u64());

    let state = c.ok("robot_state", json!({"session":s}));
    for field in [
        "imu",
        "wheel.left.pulses",
        "bumper.right",
        "cliff_front_left.drop",
        "lidar",
    ] {
        assert!(state["sensors"][field].is_object(), "{field}: {state}");
    }
    // On z a level robot reads one g, shaken by 1 m/s² RMS while it drives.
    assert!((state["sensors"]["imu"]["accel_m_s2"][2].as_f64().unwrap() - 9.81).abs() < 4.0);
    let only = c.ok("robot_state", json!({"session":s,"layers":["truth"]}));
    assert!(only.get("sensors").is_none());

    let t = c.ok("telemetry_query", json!({"session":s,"fields":["x","y","wheel.left.duty","bumper"],"from_ms":0,"to_ms":1000,"max_points":10}));
    assert_eq!(
        t["columns"],
        json!(["t_ms", "x", "y", "wheel.left.duty", "bumper"])
    );
    assert!(
        (5..=11).contains(&t["rows"].as_array().unwrap().len()),
        "{t}"
    );
    c.fails(
        "telemetry_query",
        json!({"session":s,"fields":["nope"]}),
        "invalid_argument",
    );

    let events = c.ok(
        "events_read",
        json!({"session":s,"kinds":["key"],"limit":1}),
    );
    assert_eq!(events["events"][0]["which"], "start");
    assert_eq!(events["more"], true);
    let next = c.ok(
        "events_read",
        json!({"session":s,"kinds":["key"],"after":events["next"]}),
    );
    assert_eq!(next["events"][0]["active"], false);

    for view in ["top", "coverage", "scan"] {
        let reply = c.rpc(
            "tools/call",
            json!({"name":"render","arguments":{"session":s,"view":view,"max_px":200}}),
        );
        let image = &reply["result"]["content"][1];
        assert_eq!(image["mimeType"], "image/png");
        assert!(
            image["data"].as_str().unwrap().starts_with("iVBORw0KGgo"),
            "{view}"
        );
    }
    c.fails("render", json!({"session":s,"view":"map"}), "not_found");
    let svg = c.ok("render", json!({"session":s,"format":"svg"}));
    assert!(svg["svg"].as_str().unwrap().starts_with("<svg"));
    c.ok("render", json!({"session":s,"save_as":"pictures/top.png"}));
    assert!(std::fs::read(ws.0.join("pictures/top.png"))
        .unwrap()
        .starts_with(b"\x89PNG"));

    let eval = c.ok("run_evaluate", json!({"session":s,"assert":[
        {"metric":"coverage.fraction","op":">","value":0.01},{"metric":"distance_m","op":">","value":1000}]}));
    assert_eq!(eval["passed"], false);
    assert_eq!(eval["assertions"][0]["pass"], true);
    assert!(eval["metrics"]["distance_m"].as_f64().unwrap() > 0.5);
    let hint = c.fails(
        "run_evaluate",
        json!({"session":s,"assert":[{"metric":"speed","op":">","value":0}]}),
        "invalid_argument",
    );
    assert!(hint["hint"].as_str().unwrap().contains("coverage.fraction"));

    let export = c.ok("run_export", json!({"session":s,"path":"run.ndjson"}));
    let text = std::fs::read_to_string(ws.0.join("run.ndjson")).unwrap();
    assert_eq!(
        text.lines().count() as u64,
        export["lines"].as_u64().unwrap()
    );
    assert!(text
        .lines()
        .all(|l| serde_json::from_str::<Value>(l).is_ok()));

    let closed = c.ok("session_close", with(&key, json!({})));
    let kept = c.ok("run_evaluate", json!({"run":closed["run"]}));
    assert_eq!(kept["metrics"]["distance_m"], eval["metrics"]["distance_m"]);
    c.fails("robot_state", json!({"session":s}), "unknown_session");
    c.fails("events_read", json!({"run":"run99"}), "unknown_run");
}

#[test]
fn run_conditions_async_runs_and_the_turret_cap() {
    let mut c = Client::new(&[]);
    let key = c.demo("bathroom");
    let s = key["session"].clone();
    let still = c.ok(
        "sim_run",
        with(
            &key,
            json!({"for_ms":5000,"until":[{"type":"stationary","for_ms":300}]}),
        ),
    );
    assert_eq!(still["stop"]["condition"]["type"], "stationary", "{still}");
    press(&mut c, &key);
    let far = c.ok(
        "sim_run",
        with(
            &key,
            json!({"for_ms":60000,"until":[{"type":"distance","meters":0.3}]}),
        ),
    );
    assert_eq!(far["stop"]["matched"], 0, "{far}");
    let bump = c.ok(
        "sim_run",
        with(&key, json!({"for_ms":120000,"until":[{"type":"contact"}]})),
    );
    assert_eq!(bump["stop"]["reason"], "condition", "{bump}");
    let at = c.ok("robot_state", json!({"session":s}))["truth"]["position_m"].clone();
    let near = c.ok(
        "sim_run",
        with(
            &key,
            json!({"for_ms":1000,"until":[{"type":"position","x":at[0],"y":at[1],"radius_m":0.5}]}),
        ),
    );
    assert_eq!(near["advanced_ms"], 10);
    c.fails(
        "sim_run",
        with(&key, json!({"until":[{"type":"position","x":1.0}]})),
        "invalid_argument",
    );

    let cap = c.ok(
        "input_send",
        with(&key, json!({"kind":"button","button":"cap","hold":"20ms"})),
    );
    c.ok(
        "sim_step",
        with(&key, json!({"unit":"native_tick","count":30})),
    );
    let status = c.ok(
        "session_status",
        json!({"session":s,"input_tickets":[cap["ticket"]]}),
    );
    assert_eq!(status["inputs"][0]["status"], "applied", "{status}");
    c.fails(
        "input_send",
        with(&key, json!({"kind":"uart","text":"x"})),
        "unsupported",
    );

    // An asynchronous run can be watched and paused.
    let started = c.ok(
        "sim_run",
        with(&key, json!({"for_ms":3600000,"wait":false})),
    );
    assert_eq!(started["state"], "running");
    c.fails(
        "sim_step",
        with(&key, json!({"unit":"native_tick"})),
        "invalid_state",
    );
    let watch = c.ok("session_status", json!({"session":s,"wait_ms":300}));
    assert_eq!(watch["state"], "running");
    let paused = c.ok("sim_pause", json!({"session":s}));
    assert_eq!(paused["state"], "paused");
    assert_eq!(paused["stop"]["reason"], "paused");
    let short = c.ok("sim_run", with(&key, json!({"for_ms":200,"wait":false})));
    assert_eq!(short["state"], "running");
    let done = c.ok("session_status", json!({"session":s,"wait_ms":30000}));
    assert_eq!(done["state"], "paused");
    assert_eq!(done["stop"]["reason"], "time");

    // Progress notifications and cancellation on a blocking call.
    c.send(
        &json!({"jsonrpc":"2.0","id":900,"method":"tools/call","params":{"name":"sim_run",
        "arguments":with(&key, json!({"for_ms":3600000})),"_meta":{"progressToken":"p"}}}),
    );
    let note = c.receive();
    assert_eq!(note["method"], "notifications/progress", "{note}");
    c.send(&json!({"jsonrpc":"2.0","method":"notifications/cancelled","params":{"requestId":900}}));
    loop {
        let reply = c.receive();
        if reply["id"] == 900 {
            assert_eq!(
                reply["result"]["structuredContent"]["stop"]["reason"], "paused",
                "{reply}"
            );
            break;
        }
    }
}

/// The same calls give the same bytes, across server processes.
#[test]
fn separate_servers_and_replay_produce_matching_run_data() {
    let script = |c: &mut Client| {
        let key = c.demo("house");
        let s = key["session"].clone();
        press(c, &key);
        c.ok("sim_run", with(&key, json!({"for_ms":15000})));
        c.ok(
            "sim_step",
            with(&key, json!({"unit":"native_tick","count":7})),
        );
        c.ok(
            "sim_run",
            with(&key, json!({"for_ms":60000,"until":[{"type":"contact"}]})),
        );
        c.ok("robot_state", json!({"session":s}));
        c.ok("events_read", json!({"session":s}));
        c.ok("telemetry_query", json!({"session":s,"max_points":50}));
        c.ok("run_evaluate", json!({"session":s}));
        c.rpc(
            "tools/call",
            json!({"name":"render","arguments":{"session":s,"view":"coverage"}}),
        );
        let digest = c.ok("session_status", json!({"session":s}))["digest"].clone();
        (s, digest)
    };
    let (mut a, mut b) = (Client::new(&[]), Client::new(&[]));
    script(&mut a);
    let (session, digest) = script(&mut b);
    // `wall_ms` and `wall_rate` are host time by definition; everything else
    // must be equal.
    let timeless = |lines: &[String]| -> Vec<String> {
        lines
            .iter()
            .map(|line| {
                let mut line = line.clone();
                for key in ["wall_ms", "wall_rate"] {
                    let mut out = String::new();
                    let mut rest = line.as_str();
                    while let Some(at) = rest.find(key) {
                        let (head, tail) = rest.split_at(at + key.len());
                        out.push_str(head);
                        rest = tail.trim_start_matches(|c: char| {
                            c == '\\' || c == '"' || c == ':' || c == '.' || c.is_ascii_digit()
                        });
                    }
                    line = out + rest;
                }
                line
            })
            .collect()
    };
    assert_eq!(timeless(&a.received), timeless(&b.received));

    let replay = b.ok("session_replay", json!({"session":session}));
    assert_eq!(replay["identical_to_source"], true, "{replay}");
    assert_eq!(replay["digest"], digest);
    let compare = b.ok(
        "run_compare",
        json!({"a":replay["source_run"],"b":replay["session"]}),
    );
    assert_eq!(compare["identical"], true);
    assert_eq!(compare["first_divergence_ms"], Value::Null);
    // A clone at a point shares the prefix.
    let closed = b.ok("session_close", json!({"session":replay["session"]}));
    let clone = b.ok(
        "session_replay",
        json!({"run":closed["run"],"upto_ms":5000}),
    );
    assert_eq!(clone["clock"]["committed_ns"], "5000000000");
    let diff = b.ok(
        "run_compare",
        json!({"a":closed["run"],"b":clone["session"]}),
    );
    assert_eq!(diff["identical"], false);
    assert_eq!(diff["first_divergence_ms"], Value::Null);
}

#[test]
fn client_firmware_crashes_are_contained() {
    let ws = Scratch::new("crash");
    let mut c = open_server(&ws);
    for kind in [
        "good", "crash", "panic", "hang", "garbage", "status", "nocreate",
    ] {
        let file = compile(&ws.0, kind);
        register(&mut c, kind, "firmware_library", &file);
    }
    std::fs::write(ws.0.join("junk.so"), b"not a library").unwrap();
    register(&mut c, "junk", "firmware_library", "junk.so");

    // The reporting firmware: console, pose, map and phase reach evaluation.
    let key = c.session("bathroom", "good", "good");
    let s = key["session"].clone();
    c.ok(
        "sim_run",
        with(
            &key,
            json!({"for_ms":2000,"until":[{"type":"console","text":"@pose"}]}),
        ),
    );
    c.ok("sim_run", with(&key, json!({"for_ms":2000})));
    let lines = c.ok(
        "console_read",
        json!({"session":s,"contains":"@pose","limit":3}),
    );
    assert_eq!(lines["lines"].as_array().unwrap().len(), 3);
    let after = c.ok("console_read", json!({"session":s,"after":0,"limit":2}));
    assert_eq!(after["next"], 2);
    let metrics = c.ok("run_evaluate", json!({"session":s}))["metrics"].clone();
    assert!(
        metrics["odometry"]["final_m"].as_f64().unwrap() < 0.05,
        "{metrics}"
    );
    assert_eq!(metrics["map"]["known_cells"], 4);
    assert_eq!(metrics["phases"][0]["name"], "forward");
    c.ok("render", json!({"session":s,"view":"map"}));
    c.ok("session_close", json!({"session":s}));

    for (id, code) in [
        ("crash", "firmware_crashed"),
        ("panic", "firmware_error"),
        ("hang", "firmware_hung"),
        ("garbage", "firmware_error"),
        ("status", "firmware_error"),
    ] {
        let key = c.session("bathroom", id, id);
        let s = key["session"].clone();
        let failure = c.fails("sim_run", with(&key, json!({"for_ms":2000})), code);
        assert!(failure["hint"].is_string(), "{failure}");
        if id == "panic" {
            // The interface's crate catches it: the sentence says what.
            let message = failure["message"].as_str().unwrap();
            assert!(
                message.contains("planned panic") && message.contains("0.500 s"),
                "{failure}"
            );
        }
        if id == "crash" {
            assert!(
                failure["message"]
                    .as_str()
                    .unwrap()
                    .contains("after 0.500 s"),
                "{failure}"
            );
            let tail = failure["details"]["console_tail"].to_string();
            assert!(tail.contains("planned firmware crash"), "{tail}");
            // No build-machine path, thread number or stack address.
            assert!(
                !tail.contains("/Users") && !tail.contains("crates/") && !tail.contains("0x1"),
                "{tail}"
            );
        }
        // The server lives, the recording is readable, the session is over.
        let status = c.ok("session_status", json!({"session":s}));
        assert_eq!(status["state"], "failed", "{status}");
        assert_eq!(status["failure"]["code"], code);
        let kept = c.ok("telemetry_query", json!({"session":s}));
        assert!(kept["samples"].as_u64().unwrap() >= 49, "{kept}");
        assert_eq!(
            c.ok("run_evaluate", json!({"session":s}))["metrics"]["crashed"],
            true
        );
        c.fails("sim_run", with(&key, json!({})), "invalid_state");
        let reset = c.ok("session_reset", with(&key, json!({})));
        assert_eq!(reset["generation"], "1");
        c.fails("sim_run", with(&key, json!({})), "stale");
        c.ok("session_close", json!({"session":s}));
    }
    for (id, code) in [("nocreate", "firmware_error"), ("junk", "firmware_error")] {
        let failure = c.fails(
            "session_create",
            json!({"model":"roborock_s50","scene":"bathroom","slots":{"ap":id,"mcu":id}}),
            code,
        );
        assert!(!failure.to_string().contains("bench"), "{failure}");
        assert_eq!(c.ok("session_status", json!({}))["sessions"], json!([]));
    }

    // The watchdog also covers a run nobody is waiting on.
    let key = c.session("bathroom", "hang", "hang");
    c.ok("sim_run", with(&key, json!({"for_ms":2000,"wait":false})));
    let mut status = json!(null);
    for _ in 0..60 {
        status = c.ok(
            "session_status",
            json!({"session":key["session"],"wait_ms":1000}),
        );
        if status["state"] != "running" {
            break;
        }
    }
    assert_eq!(status["failure"]["code"], "firmware_hung", "{status}");
    c.ok("session_close", json!({"session":key["session"]}));

    // Equal calls give equal errors, panic message included.
    let mut twice = Vec::new();
    for _ in 0..2 {
        let key = c.session("bathroom", "panic", "panic");
        twice.push(c.fails(
            "sim_run",
            with(&key, json!({"for_ms":2000})),
            "firmware_error",
        ));
        c.ok("session_close", json!({"session":key["session"]}));
    }
    assert_eq!(twice[0], twice[1]);

    // A crash fails its scenario only.
    let batch = c.ok("batch_run", json!({"slots":{"ap":"crash","mcu":"crash"},"scenarios":[
        {"name":"short","scene":"bathroom","duration_ms":300,"assert":[{"metric":"distance_m","op":">","value":0}]},
        {"name":"long","scene":"bathroom","duration_ms":900},
        {"name":"again","scene":"house","duration_ms":200}]}));
    assert_eq!(batch["failed"], 1, "{batch}");
    assert_eq!(batch["results"][1]["error"]["code"], "firmware_crashed");
    assert_eq!(batch["results"][2]["passed"], true);

    // A rebuilt library is picked up without registering it again.
    let key = c.session("bathroom", "good", "good");
    let first = c.ok("session_status", json!({"session":key["session"]}))["artifacts"]["ap"]
        ["digest"]
        .clone();
    std::fs::copy(
        ws.0.join(compile(&ws.0, "status")),
        ws.0.join(format!("libgood{}", std::env::consts::DLL_SUFFIX)),
    )
    .unwrap();
    let reset = c.ok("session_reset", with(&key, json!({})));
    assert_ne!(reset["artifacts"]["ap"]["digest"], first);
}

#[test]
fn workspace_limits_and_scenes() {
    let ws = Scratch::new("limits");
    let outside = Scratch::new("outside");
    std::fs::write(outside.0.join("lib.so"), b"x").unwrap();
    #[cfg(unix)]
    use std::os::unix::fs::symlink as link_directory;
    #[cfg(windows)]
    use std::os::windows::fs::symlink_dir as link_directory;
    link_directory(&outside.0, ws.0.join("link")).unwrap();
    std::fs::create_dir_all(ws.0.join("boot/app")).unwrap();
    for f in ["params", "fex.bin", "flat.cpio", "app/start", "Image"] {
        std::fs::write(ws.0.join("boot").join(f), b"own").unwrap();
    }
    let mut c = open_server(&ws);
    for path in ["../lib.so", "link/lib.so", "/etc/hosts"] {
        c.fails(
            "firmware_register",
            json!({"id":"x","kind":"firmware_library","path":path}),
            "permission_denied",
        );
    }
    c.fails(
        "firmware_register",
        json!({"id":"x","kind":"firmware_library","path":"nothing"}),
        "not_found",
    );
    c.fails(
        "firmware_register",
        json!({"id":"minimal_universal","kind":"firmware_library","path":"boot/Image"}),
        "invalid_argument",
    );
    c.fails(
        "firmware_template",
        json!({"directory":"link/t"}),
        "permission_denied",
    );
    c.fails(
        "firmware_register",
        json!({"id":"linux","kind":"linux_boot","path":"boot"}),
        "invalid_argument",
    );
    std::fs::write(ws.0.join("boot/sid16.bin"), b"").unwrap();
    c.fails(
        "firmware_register",
        json!({"id":"linux","kind":"linux_boot","path":"boot","kernel":"boot/Image"}),
        "permission_denied",
    );
    std::fs::remove_file(ws.0.join("boot/sid16.bin")).unwrap();
    c.ok(
        "firmware_register",
        json!({"id":"linux","kind":"linux_boot","path":"boot","kernel":"boot/Image"}),
    );
    c.register_libraries(&ws);
    let refused = c.fails("session_create", json!({"model":"roborock_s50","scene":"bathroom","slots":{"ap":"linux","mcu":"mcu_registers"}}), "unsupported");
    assert!(refused["hint"]
        .as_str()
        .unwrap()
        .contains("--unicorn-library"));
    std::fs::write(ws.0.join("boot/sid16.bin"), b"").unwrap();
    c.fails("session_create", json!({"model":"roborock_s50","scene":"bathroom","slots":{"ap":"linux","mcu":"mcu_registers"}}), "permission_denied");
    std::fs::remove_file(ws.0.join("boot/sid16.bin")).unwrap();
    // A linux_boot artifact that is a file is a flash image.
    std::fs::create_dir_all(ws.0.join("disk")).unwrap();
    std::fs::write(ws.0.join("disk/emmc.img"), [0; 4096]).unwrap();
    c.fails(
        "firmware_register",
        json!({"id":"disk","kind":"linux_boot","path":"disk/emmc.img","kernel":"boot/Image"}),
        "invalid_argument",
    );
    std::fs::write(ws.0.join("disk/sid16.bin"), b"").unwrap();
    c.fails(
        "firmware_register",
        json!({"id":"disk","kind":"linux_boot","path":"disk/emmc.img"}),
        "permission_denied",
    );
    std::fs::remove_file(ws.0.join("disk/sid16.bin")).unwrap();
    c.ok(
        "firmware_register",
        json!({"id":"disk","kind":"linux_boot","path":"disk/emmc.img"}),
    );
    // An identity file put beside it later is refused when a session starts.
    std::fs::write(ws.0.join("disk/sid16.bin"), b"").unwrap();
    c.fails("session_create", json!({"model":"roborock_s50","scene":"bathroom","slots":{"ap":"disk","mcu":"mcu_registers"}}), "permission_denied");
    std::fs::remove_file(ws.0.join("disk/sid16.bin")).unwrap();

    let scene = c.ok(
        "scene_register",
        json!({"id":"corridor","scene":{"width_m":3,"height_m":1,"walls":[[1.4,0,1.6,0.3]],
        "start_pose":[0.5,0.5,0],"dock":[0.1,0.5,0]}}),
    );
    // A member that could name a file is refused, not dropped.
    c.fails("scene_register", json!({"id":"files","scene":{"width_m":3,"height_m":1,"start_pose":[0.5,0.5,0],"mesh":"/etc/hosts"}}),
        "invalid_argument");
    assert!(scene["map"].as_str().unwrap().contains('D'));
    c.fails(
        "scene_register",
        json!({"id":"room","scene":{}}),
        "invalid_argument",
    );
    c.fails(
        "scene_register",
        json!({"id":"wall","scene":{"width_m":3,"height_m":1,"start_pose":[0,0,0]}}),
        "invalid_argument",
    );
    let drawn = c.rpc(
        "resources/read",
        json!({"uri":"sweepersim://scene/corridor"}),
    );
    assert!(drawn["result"]["contents"][0]["text"]
        .as_str()
        .unwrap()
        .contains('#'));

    let key = c.demo("corridor");
    let second = c.fails(
        "session_create",
        json!({"model":"roborock_s50","scene":"bathroom","slots":{"all":"minimal_universal"}}),
        "limit_exceeded",
    );
    assert!(second["hint"].as_str().unwrap().contains("s1"));
    c.fails("batch_run", json!({"slots":{"all":"minimal_universal"},"scenarios":[{"scene":"bathroom","duration_ms":10}]}), "limit_exceeded");
    for _ in 0..64 {
        press(&mut c, &key);
    }
    c.fails(
        "input_send",
        with(&key, json!({"kind":"button","button":"start","hold":"1ms"})),
        "limit_exceeded",
    );
    assert_eq!(
        c.call("sim_run", with(&key, json!({"for_ms":3600001})))["rpc_error"],
        -32602
    );
    assert_eq!(
        c.call(
            "sim_step",
            with(&key, json!({"unit":"native_tick","count":10001}))
        )["rpc_error"],
        -32602
    );
    c.ok("session_close", json!({"session":key["session"]}));
    c.fails("batch_run", json!({"slots":{"all":"minimal_universal"},
        "scenarios":(0..5).map(|_| json!({"scene":"bathroom","duration_ms":3600000})).collect::<Vec<_>>()}), "limit_exceeded");
    c.fails(
        "session_create",
        json!({"model":"roborock_s50","scene":"nowhere","slots":{"all":"minimal_universal"}}),
        "invalid_argument",
    );
    c.fails(
        "session_create",
        json!({"model":"roborock_s50","scene":"bathroom","slots":{"ap":"minimal_universal"}}),
        "processor_missing",
    );

    // A created session starts on request; the dock scenes load.
    for scene in ["dock_room", "house_dock", "house"] {
        let made = c.ok(
            "session_create",
            json!({"model":"roborock_s50","scene":scene,"start_now":false,
            "slots":{"all":"minimal_universal"}}),
        );
        let key = json!({"session":made["session"],"generation":made["generation"]});
        assert_eq!(made["state"], "created");
        c.fails("sim_run", with(&key, json!({})), "invalid_state");
        assert_eq!(c.ok("session_start", key.clone())["state"], "paused");
        c.ok("sim_run", with(&key, json!({"for_ms":100})));
        let metrics = c.ok("run_evaluate", json!({"session":key["session"]}))["metrics"].clone();
        assert_eq!(metrics["dock"].is_object(), true, "{scene}: {metrics}");
        c.ok("session_close", key);
    }
}

/// The other public models drive a client's library with no chip emulated.
#[test]
fn library_firmware_drives_s6_pure_and_mijia_g1() {
    let ws = Scratch::new("models");
    let mut c = open_server(&ws);
    let file = compile(&ws.0, "good");
    register(&mut c, "good", "firmware_library", &file);
    for model in ["roborock_s6_pure", "xiaomi_mijia_g1_mjstg1"] {
        assert_eq!(c.ok("sim_catalog", json!({"model":model}))["model"], model);
        let made = c.ok(
            "session_create",
            json!({"model":model,"scene":"bathroom","slots":{"ap":"good","mcu":"good"}}),
        );
        let key = json!({"session":made["session"],"generation":made["generation"]});
        c.ok("sim_run", with(&key, json!({"for_ms":2000})));
        let metrics = c.ok("run_evaluate", json!({"session":made["session"]}))["metrics"].clone();
        assert!(
            metrics["distance_m"].as_f64().unwrap() > 0.1,
            "{model}: {metrics}"
        );
        c.ok("session_close", key);
    }
}

#[test]
fn standalone_mcu_run_and_step_advance_the_requested_time() {
    let ws = Scratch::new("alone");
    std::fs::write(ws.0.join("echo.bin"), echo_image::echo()).unwrap();
    let mut c = open_server(&ws);
    register(&mut c, "echo", "mcu_image", "echo.bin");
    let made = c.ok(
        "session_create",
        json!({"model":"roborock_s50","scene":"bathroom","slots":{"mcu":"echo"}}),
    );
    assert_eq!(made["mode"], "board");
    let key = json!({"session":made["session"],"generation":made["generation"]});
    let step = c.ok(
        "sim_step",
        with(&key, json!({"unit":"native_tick","count":100})),
    );
    assert_eq!(step["clock"]["committed_ns"], "100000000", "{step}");
    let run = c.ok("sim_run", with(&key, json!({"for_ms":1000})));
    assert_eq!(run["clock"]["committed_ns"], "1100000000", "{run}");
    assert_eq!(run["stop"]["reason"], "time", "{run}");
    let state = c.ok("robot_state", json!({"session":made["session"]}));
    assert!(state["board"]["battery.voltage"].is_number(), "{state}");
}

#[test]
fn the_mcu_alone_is_driven_and_given_bytes() {
    let ws = Scratch::new("driven");
    std::fs::write(ws.0.join("echo.bin"), echo_image::echo()).unwrap();
    let mut c = open_server(&ws);
    register(&mut c, "echo", "mcu_image", "echo.bin");
    let made = c.ok(
        "session_create",
        json!({"model":"roborock_s50","scene":"bathroom","slots":{"mcu":"echo"}}),
    );
    let key = json!({"session":made["session"],"generation":made["generation"]});
    c.ok("sim_run", with(&key, json!({"for_ms":100})));
    let inputs = [
        json!({"kind":"drive","forward_m_s":0.1,"yaw_rad_s":0.0}),
        json!({"kind":"uart","port":"mcu.usart2.rx","bytes_hex":"c3"}),
        json!({"kind":"fault","fault":"bin_removed","target":"bin"}),
    ];
    let tickets: Vec<Value> = inputs
        .iter()
        .map(|input| c.ok("input_send", with(&key, input.clone()))["ticket"].clone())
        .collect();
    c.ok("sim_run", with(&key, json!({"for_ms":100})));
    let status = c.ok(
        "session_status",
        json!({"session":made["session"],"input_tickets":tickets}),
    );
    for input in status["inputs"].as_array().unwrap() {
        assert_eq!(input["status"], "applied", "{status}");
    }
    c.fails(
        "input_send",
        with(&key, json!({"kind":"uart","text":"x"})),
        "unsupported",
    );
}

/// Processor slots chosen one by one: register libraries and an emulated MCU image.
#[test]
fn board_slots_accept_a_register_library_or_an_mcu_image() {
    let ws = Scratch::new("board");
    std::fs::write(ws.0.join("echo.bin"), echo_image::echo()).unwrap();
    let mut c = open_server(&ws);
    register(&mut c, "echo", "mcu_image", "echo.bin");
    c.register_libraries(&ws);
    for mcu in ["mcu_registers", "echo"] {
        let made = c.ok(
            "session_create",
            json!({"model":"roborock_s50","scene":"bathroom","duration_ms":1250,"sync":"serial",
            "slots":{"ap":"ap_registers","mcu":mcu}}),
        );
        assert_eq!(made["mode"], "board");
        let key = json!({"session":made["session"],"generation":made["generation"]});
        // A board steps too: it pauses at the first processor slice at or
        // after the deadline.
        let step = c.ok("sim_step", with(&key, json!({"unit":"native_tick"})));
        assert_eq!(step["clock"]["committed_ns"], "1000000", "{step}");
        // UART bytes reach the application processor's console input.
        let sent = c.ok(
            "input_send",
            with(&key, json!({"kind":"uart","text":"ls\n"})),
        );
        let part = c.ok("sim_run", with(&key, json!({"for_ms":10})));
        assert_eq!(
            (part["state"].as_str(), part["advanced_ms"].as_u64()),
            (Some("paused"), Some(10)),
            "{part}"
        );
        let run = c.ok("sim_run", key.clone());
        assert_eq!(run["state"], "stopped", "{run}");
        let status = c.ok(
            "session_status",
            json!({"session":key["session"],"input_tickets":[sent["ticket"]]}),
        );
        assert_eq!(status["inputs"][0]["status"], "applied", "{status}");
        let t = c.ok(
            "telemetry_query",
            json!({"session":key["session"],"fields":["x"]}),
        );
        assert!(t["samples"].as_u64().unwrap() > 2, "{t}");
        let events = c.ok("events_read", json!({"session":key["session"],"limit":500}));
        assert!(events["total"].as_u64().unwrap() > 0, "{events}");
        assert!(!events.to_string().contains("SCAN_RAYS"));
        c.ok("session_close", json!({"session":key["session"]}));
    }
}

/// What a run did when it was not waited for is in its journal, whoever
/// stopped it.
#[test]
fn a_run_closed_while_running_replays_and_exports_whole() {
    let ws = Scratch::new("closed_running");
    let mut c = open_server(&ws);
    let file = compile(&ws.0, "good");
    register(&mut c, "good", "firmware_library", &file);
    let key = c.session("bathroom", "good", "good");
    c.ok("sim_run", with(&key, json!({"for_ms":600000,"wait":false})));
    std::thread::sleep(std::time::Duration::from_millis(200));
    let run = c.ok("session_close", json!({"session":key["session"]}))["run"].clone();
    c.fails(
        "run_export",
        json!({"run":run,"what":"steps","path":"a.rec","slot":"nobody"}),
        "invalid_argument",
    );
    c.ok(
        "run_export",
        json!({"run":run,"what":"steps","path":"a.rec"}),
    );
    let report = c.ok(
        "firmware_replay",
        json!({"recording":"a.rec","slots":{"ap":"good","mcu":"good"}}),
    );
    let virtual_s = report["steps"].as_f64().unwrap() / 1000.0;
    let expected = virtual_s / (report["wall_ms"].as_f64().unwrap().max(1.0) / 1000.0);
    assert!(
        (report["wall_rate"].as_f64().unwrap() / expected - 1.0).abs() < 0.1,
        "{report}"
    );
}

/// A crash is part of a run: it is made again for the export, and neither the
/// export nor a failed replay leaves a session nobody knows of.
#[test]
fn a_crashed_run_exports_its_steps_and_a_replay_names_its_session() {
    let ws = Scratch::new("crashed_export");
    let mut c = open_server(&ws);
    let file = compile(&ws.0, "panic");
    register(&mut c, "panic", "firmware_library", &file);
    let key = c.session("bathroom", "panic", "panic");
    c.fails(
        "sim_run",
        with(&key, json!({"for_ms":2000})),
        "firmware_error",
    );
    let run = c.ok("session_close", json!({"session":key["session"]}))["run"].clone();
    c.ok(
        "run_export",
        json!({"run":run,"what":"steps","path":"a.rec"}),
    );
    let failed = c.fails("session_replay", json!({"run":run}), "firmware_error");
    let open = c.ok("session_status", json!({}))["sessions"][0].clone();
    assert!(
        failed["hint"]
            .as_str()
            .unwrap()
            .contains(open["session"].as_str().unwrap()),
        "{failed} {open}"
    );
    c.ok("session_close", json!({"session":open["session"]}));
}
