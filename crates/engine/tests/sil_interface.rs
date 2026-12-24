//! The firmware interface of software in the loop: a direct-AP robot given by
//! file, the processor link and its faults, and recording and replay.

#[path = "mcp_bench/client.rs"]
mod client;
#[path = "../../firmware/tests/compiler/mod.rs"]
mod compiler;

use client::{sil_rlib, with, Client, Scratch};
use sweepersim_engine::sil_tape::{self as tape, Reader};
use serde_json::{json, Value};
use std::path::{Path, PathBuf};
use std::process::Command;

fn fixture() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/sil_interface/synthetic-direct-ap.sdf")
}

fn compile(dir: &Path, name: &str, cfg: Option<&str>) -> PathBuf {
    let file = dir.join(format!("lib{name}{}", std::env::consts::DLL_SUFFIX));
    let mut rustc = Command::new(std::env::var("RUSTC").unwrap_or_else(|_| "rustc".into()));
    rustc.args(["--edition", "2021", "--crate-type", "cdylib", "-C", "opt-level=2", "-o"]).arg(&file);
    if let Some(cfg) = cfg {
        rustc.args(["--cfg", cfg]);
    }
    rustc.arg("--extern").arg(format!("sweepersim_sil={}", sil_rlib(dir, name).display()));
    let status = rustc.arg(Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/sil_interface/plugin.rs")).status().unwrap();
    assert!(status.success());
    file
}

/// A server that also allows the synthetic robot, with `fw`, `new` (a changed
/// build) and `old` (no v2) registered.
fn server(ws: &Scratch) -> Client {
    compile(&ws.0, "fw", None);
    compile(&ws.0, "new", Some("changed"));
    compile(&ws.0, "old", Some("v1only"));
    let robot = fixture();
    let mut c = Client::new(&[
        "--robot", robot.to_str().unwrap(), "--workspace", ws.0.to_str().unwrap(), "--allow-code",
    ]);
    for id in ["fw", "new", "old"] {
        let path = format!("lib{id}{}", std::env::consts::DLL_SUFFIX);
        c.ok("firmware_register", json!({"id":id,"kind":"sil_library","path":path}));
    }
    c
}

fn create(c: &mut Client, args: Value) -> Value {
    let reply = c.ok("session_create", args);
    json!({"session":reply["session"],"generation":reply["generation"]})
}

fn press(c: &mut Client, key: &Value) {
    client::press(c, key);
}

fn run(c: &mut Client, key: &Value, ms: u64) {
    c.ok("sim_run", with(key, json!({"for_ms":ms})));
}

/// Close and return (run id, digest, distance).
fn finish(c: &mut Client, key: &Value) -> (String, String, f64) {
    let status = c.ok("session_status", json!({"session":key["session"]}));
    let distance = c.ok("run_evaluate", json!({"session":key["session"]}))["metrics"]["distance_m"].as_f64().unwrap();
    let closed = c.ok("session_close", with(key, json!({})));
    (closed["run"].as_str().unwrap().into(), status["digest"].as_str().unwrap().into(), distance)
}

fn console(c: &mut Client, key: &Value) -> String {
    let reply = c.ok("console_read", json!({"session":key["session"],"limit":200}));
    reply["lines"].as_array().unwrap().iter().map(|l| l["text"].as_str().unwrap().to_owned() + "\n").collect()
}

const S50: &str = "roborock_s50";
const DIRECT: &str = "synthetic_direct_ap";

fn linked(c: &mut Client, link: Value) -> Value {
    create(c, json!({"model":S50,"scene":"room","slots":{"ap":"fw","mcu":"fw"},"link":link}))
}

#[test]
fn a_direct_ap_robot_from_a_file_has_the_same_tools_and_says_what_is_not_modelled() {
    let ws = Scratch::new("direct");
    let mut c = server(&ws);
    let catalog = c.ok("sim_catalog", json!({"model":DIRECT}));
    assert_eq!(catalog["model"], DIRECT);
    let robots = catalog["robots"].as_array().unwrap();
    assert_eq!(robots.len(), 4, "{robots:?}");
    let mine = robots.iter().find(|r| r["id"] == DIRECT).unwrap();
    assert_eq!(mine["processors"], 1);
    assert_eq!(mine["lidar"]["bins"], 400);
    assert!(mine["not_modelled"].as_array().unwrap().iter().any(|v| v == "dock infrared"));
    assert!(mine.get("model").is_none(), "the owner's file is not handed out: {mine}");
    assert!(!catalog.to_string().contains("synthetic-direct-ap.sdf"));

    let both = c.call("session_create", json!({"model":DIRECT,"scene":"room","slots":{"ap":"fw","mcu":"fw"}}));
    assert_eq!(both["error"]["code"], "processor_slots", "{both}");
    c.fails("session_create", json!({"model":DIRECT,"scene":"room","slots":{"ap":"fw"},"link":{}}), "unsupported");
    let key = create(&mut c, json!({"model":DIRECT,"scene":"room","slots":{"ap":"fw"}}));
    press(&mut c, &key);
    run(&mut c, &key, 4000);
    let state = c.ok("robot_state", json!({"session":key["session"]}));
    assert!(state["sensors"]["lidar"].is_object() && state["sensors"].get("cliff.3").is_some(), "{state}");
    assert!(state["board"].get("cliff.0.adc").is_none() && state["board"].get("battery.voltage").is_none(), "{state}");
    assert!(state["board"].get("wheel_drop.left").is_some());
    let text = console(&mut c, &key);
    // Not modelled: cliff, wall, dock IR, currents, fan, bin and scanner motor.
    assert!(text.contains("board flags=0xbf0000 cliff=[0, 0, 0, 0] wall=0 battery=[0, 0, 0] current=[0.0, 0.0]"), "{text}");
    assert!(text.contains("bin above 359"), "{text}");
    assert!(text.contains("config role=3 model=synthetic_direct_ap"), "{text}");
    assert!(text.contains("x400 cliffs=4 link=0"), "{text}");
    c.fails("input_send", with(&key, json!({"kind":"fault","fault":"processor_halt","target":"mcu"})), "invalid_argument");
    c.fails("input_send", with(&key, json!({"kind":"fault","fault":"link_drop","target":"link_ap_to_mcu"})), "unsupported");
    let (first, digest, distance) = finish(&mut c, &key);
    assert!(distance > 0.2, "{distance}");
    let again = c.ok("session_replay", json!({"run":first}));
    assert_eq!((again["identical_to_source"].as_bool(), again["digest"].as_str()), (Some(true), Some(digest.as_str())));
    c.ok("session_close", json!({"session":again["session"]}));
    // The S50 is still there on the same server.
    let key = create(&mut c, json!({"model":S50,"scene":"room","slots":{"ap":"fw","mcu":"fw"}}));
    run(&mut c, &key, 100);
    c.ok("session_close", with(&key, json!({})));
}

#[test]
fn the_link_replaces_same_step_delivery_and_is_deterministic() {
    let ws = Scratch::new("link");
    let mut c = server(&ws);
    let drive = |c: &mut Client, link: Value| {
        let key = linked(c, link);
        press(c, &key);
        run(c, &key, 3000);
        let state = c.ok("robot_state", json!({"session":key["session"],"layers":["link","truth"]}));
        let frames = c.ok("events_read", json!({"session":key["session"],"kinds":["link"],"limit":500}));
        let text = console(c, &key);
        let metrics = c.ok("run_evaluate", json!({"session":key["session"]}));
        assert_eq!(metrics["metrics"]["link"], state["link"]);
        let (_, digest, distance) = finish(c, &key);
        (state, frames, text, digest, distance)
    };
    let lossy = json!({"baud":57600,"latency_us":3000,"jitter_us":2000,"seed":5,"faults":[
        {"kind":"drop","probability":0.2},{"kind":"corrupt","probability":0.2},{"kind":"duplicate","probability":0.1},
        {"kind":"reorder","probability":0.1,"delay_ms":30},{"kind":"delay","probability":0.1,"delay_ms":5}]});
    let (state, frames, text, digest, distance) = drive(&mut c, lossy.clone());
    assert!(distance > 0.1, "{distance}");
    let stats = &state["link"]["ap_to_mcu"];
    assert_eq!(stats["sent"], 150, "{state}");
    assert_eq!(state["link"]["mcu_to_ap"]["sent"], 30, "{state}");
    assert!(text.contains("config role=1 model=roborock_s50 track=0.2") && text.contains("link=57600"), "{text}");
    for name in ["dropped", "corrupted", "duplicated", "reordered", "delayed", "delivered"] {
        assert!(stats[name].as_u64().unwrap() > 0, "{name}: {stats}");
    }
    // 9 bytes at 57600 baud are 1.5625 ms of wire, plus 3 ms latency.
    let frame = frames["events"].as_array().unwrap().iter()
        .find(|f| f["dir"] == "ap_to_mcu" && f["arrive_ns"].is_u64() && f["delayed"] == false && f["reordered"] == false)
        .unwrap();
    let ns = frame["arrive_ns"].as_u64().unwrap() - frame["sent_ns"].as_u64().unwrap();
    assert!((4_562_500..=6_562_600).contains(&ns), "{frame}");
    assert!(text.contains("bad checksum") && text.contains("first frame"), "{text}");
    let (_, _, _, same, _) = drive(&mut c, lossy.clone());
    assert_eq!(digest, same);
    let mut other = lossy;
    other["seed"] = json!(6);
    assert_ne!(digest, drive(&mut c, other).3);
    // Without any frame the MCU stands, although the AP asks to drive.
    let (state, _, _, _, distance) = drive(&mut c, json!({"faults":[{"kind":"silence","direction":"ap_to_mcu"}]}));
    assert!(distance < 0.01, "{distance}");
    assert_eq!(state["link"]["ap_to_mcu"]["silenced"], 150);
    assert_eq!(state["link"]["mcu_to_ap"]["silenced"], 0);
    // A fault switched on while running, for a time range.
    let key = linked(&mut c, json!({}));
    press(&mut c, &key);
    c.ok("input_send", with(&key, json!({"kind":"fault","fault":"link_drop","target":"link_ap_to_mcu","at_ms":1000,"for_ms":500})));
    run(&mut c, &key, 3000);
    let state = c.ok("robot_state", json!({"session":key["session"],"layers":["link"]}));
    assert_eq!(state["link"]["ap_to_mcu"]["dropped"], 25, "{state}");
    c.ok("session_close", with(&key, json!({})));
    c.fails("session_create", json!({"model":S50,"scene":"room","slots":{"ap":"old","mcu":"old"},"link":{}}), "firmware_error");
}

#[test]
fn strict_halt_storage_and_timed_keys() {
    let ws = Scratch::new("strict");
    let mut c = server(&ws);
    let key = create(&mut c, json!({"model":S50,"scene":"room","slots":{"ap":"fw","mcu":"fw"},"strict":true,"battery_soc":0.8}));
    run(&mut c, &key, 2000);
    let text = console(&mut c, &key);
    // The AP has the laser and the link; the MCU the rest, without truths.
    let ap = text.lines().find(|l| l.starts_with("role 2 sees")).unwrap();
    assert!(ap.contains("pulses=[0, 0]") && !ap.contains("rays=0") && ap.contains("soc=0.000 volts=0.0"), "{ap}");
    let mcu = text.lines().find(|l| l.starts_with("role 1 sees")).unwrap();
    assert!(mcu.contains("rays=0 wheels=[0.0, 0.0]") && mcu.contains("soc=0.000") && !mcu.contains("pulses=[0, 0]"), "{mcu}");
    assert!(text.contains("boot 1 of role 2") && text.contains("boot 1 of role 1"), "{text}");
    let state = c.ok("robot_state", json!({"session":key["session"],"layers":["link"]}));
    assert!(state["link"]["mcu_to_ap"]["delivered"].as_u64().unwrap() > 10, "{state}");
    // Flash survives a reset.
    let reply = c.ok("session_reset", with(&key, json!({})));
    let key = json!({"session":reply["session"],"generation":reply["generation"]});
    run(&mut c, &key, 10);
    let text = console(&mut c, &key);
    assert!(text.contains("boot 2 of role 2") && text.contains("boot 2 of role 1"), "{text}");
    // A replay starts from the flash its source started with.
    let closed = c.ok("session_close", with(&key, json!({})));
    let again = c.ok("session_replay", json!({"run":closed["run"]}));
    assert_eq!(again["identical_to_source"], true, "{again}");
    c.ok("session_close", json!({"session":again["session"]}));

    // Keys land when asked, and the reply says when.
    let key = create(&mut c, json!({"model":S50,"scene":"room","slots":{"ap":"fw","mcu":"fw"}}));
    let sent = c.ok("input_send", with(&key, json!({"kind":"button","button":"start","hold":"100ms","at_ms":500})));
    assert_eq!(sent["at_ms"], 500);
    c.fails("input_send", with(&key, json!({"kind":"button","button":"start","hold":"100ms","for_ms":5})), "invalid_argument");
    let ran = c.ok("sim_run", with(&key, json!({"for_ms":1000})));
    assert!(ran["wall_ms"].is_u64(), "{ran}");
    c.fails("input_send", with(&key, json!({"kind":"button","button":"start","hold":"100ms","at_ms":5})), "invalid_argument");
    let events = c.ok("events_read", json!({"session":key["session"],"kinds":["key"]}));
    assert_eq!(events["events"][0]["t_ns"], 500_000_000u64, "{events}");
    // A halted AP or MCU is not called; its outputs are nothing.
    let pose = |c: &mut Client, key: &Value| {
        let s = c.ok("robot_state", json!({"session":key["session"],"layers":["truth"]}));
        s["truth"]["position_m"][0].as_f64().unwrap() + s["truth"]["position_m"][1].as_f64().unwrap()
    };
    c.ok("input_send", with(&key, json!({"kind":"fault","fault":"processor_halt","target":"mcu","for_ms":1000})));
    run(&mut c, &key, 300);
    let at = pose(&mut c, &key);
    run(&mut c, &key, 600);
    assert!((pose(&mut c, &key) - at).abs() < 0.002, "a halted MCU drives nothing");
    run(&mut c, &key, 1000);
    assert!((pose(&mut c, &key) - at).abs() > 0.05, "and it carries on afterwards");
    let closed = c.ok("session_close", with(&key, json!({})));

    // A kept run gives its steps afterwards.
    let saved = c.ok("run_export", json!({"run":closed["run"],"what":"steps","path":"steps.rec","slot":"mcu","to_ms":300}));
    assert_eq!(saved["what"], "steps");
    let (reader, blocks) = read(&ws.0.join("steps.rec"));
    assert_eq!(reader.get("robot"), Some(S50));
    assert!(blocks.iter().all(|b| b.slot == 1));
    assert_eq!(blocks.iter().filter(|b| b.kind == tape::INPUT).count(), 300);
}

fn read(path: &Path) -> (Reader<std::io::BufReader<std::fs::File>>, Vec<tape::Block>) {
    let mut reader = Reader::new(std::io::BufReader::new(std::fs::File::open(path).unwrap())).unwrap();
    let mut blocks = Vec::new();
    while let Some(block) = reader.next().unwrap() {
        blocks.push(block);
    }
    (reader, blocks)
}

#[test]
fn a_recording_replays_bit_for_bit_and_finds_the_first_difference() {
    let ws = Scratch::new("tape");
    let mut c = server(&ws);
    let record = |c: &mut Client, model: &str, path: &str, extra: Value, link: bool| {
        let slots = if model == DIRECT { json!({"ap":"fw"}) } else { json!({"ap":"fw","mcu":"fw"}) };
        let mut spec = json!({"path":path});
        spec.as_object_mut().unwrap().extend(extra.as_object().unwrap().clone());
        let mut args = json!({"model":model,"scene":"room","slots":slots,"record_inputs":spec,"seed":3});
        if link {
            args["link"] = json!({"jitter_us":500,"seed":1});
        }
        let key = create(c, args);
        press(c, &key);
        run(c, &key, 2000);
        c.ok("session_close", with(&key, json!({})));
    };
    record(&mut c, S50, "a.rec", json!({}), true);
    record(&mut c, S50, "b.rec", json!({}), true);
    let (a, b) = (std::fs::read(ws.0.join("a.rec")).unwrap(), std::fs::read(ws.0.join("b.rec")).unwrap());
    assert!(a == b, "equal runs record equal bytes");
    assert!(a.len() < 2000 * 800, "{}", a.len());

    let (reader, blocks) = read(&ws.0.join("a.rec"));
    assert_eq!(reader.ended, Some(false));
    for key in ["contract", "robot", "robot_sdf", "scene", "seed", "step_ns", "library.ap", "library.mcu", "link", "slots"] {
        assert!(reader.get(key).is_some(), "{key}");
    }
    assert_eq!((reader.get("seed"), reader.get("step_ns")), (Some("3"), Some("1000000")));
    let inputs: Vec<_> = blocks.iter().filter(|b| b.kind == tape::INPUT && b.slot == 1).collect();
    assert_eq!(inputs.len(), 2000);
    assert_eq!(blocks.iter().filter(|b| b.kind == tape::CONFIG).count(), 2);
    assert_eq!(blocks.iter().filter(|b| b.kind == tape::STORAGE).count(), 2);
    for (step, block) in inputs.iter().enumerate() {
        assert_eq!((block.step, block.bytes.len()), (step as u64, 1824));
        // `Input.sensors.tick` follows the 24-byte head and `abi`, `size`.
        assert_eq!(u64::from_le_bytes(block.bytes[32..40].try_into().unwrap()), step as u64 * 72_000);
    }
    // The C reader sees the same blocks.
    let source = ws.0.join("count.c");
    std::fs::write(
        &source,
        format!(
            "#include \"{0}/../sweepersim-sil/include/sweepersim_tape.h\"\n#include \"{0}/../sweepersim-sil/include/sil.h\"\n\
             int main(int argc, char **argv) {{ SweeperSimTape t; SweeperSimBlock b; long n = 0, bad = 0; int r;\n\
             if (argc != 2 || sweepersim_tape_open(&t, argv[1])) return 2;\n\
             while ((r = sweepersim_tape_next(&t, &b)) == 1) {{ if (b.kind == SWEEPERSIM_TAPE_INPUT) {{ SweeperSimSilInput in;\n\
             if (b.length != sizeof in) return 3; memcpy(&in, b.bytes, sizeof in); bad += in.sensors.tick != b.step * 72000; n++; }} }}\n\
             printf(\"%ld %ld %d %d\\n\", n, bad, r, t.ended); return 0; }}\n",
            env!("CARGO_MANIFEST_DIR")
        ),
    )
    .unwrap();
    let program = ws.0.join(format!("count{}", std::env::consts::EXE_SUFFIX));
    assert!(Command::new(compiler::program(compiler::Language::C99)).arg("-O1").arg("-o").arg(&program).arg(&source).status().unwrap().success());
    let out = Command::new(&program).arg(ws.0.join("a.rec")).output().unwrap();
    assert_eq!(String::from_utf8_lossy(&out.stdout).trim(), "4000 0 0 1");

    let replay = |c: &mut Client, file: &str, slots: Value| c.ok("firmware_replay", json!({"recording":file,"slots":slots}));
    let same = replay(&mut c, "a.rec", json!({"ap":"fw","mcu":"fw"}));
    assert_eq!((same["replay"].as_str(), same["steps"].as_u64()), (Some("match"), Some(2000)), "{same}");
    let differs = replay(&mut c, "a.rec", json!({"ap":"fw","mcu":"new"}));
    assert_eq!(differs["replay"], "differs", "{differs}");
    let first = &differs["first"];
    assert_eq!((first["step"].as_u64(), first["slot"].as_str(), first["field"].as_str()), (Some(1500), Some("mcu"), Some("duty[0]")), "{differs}");

    // A build without v2 cannot take a recording of the link.
    c.fails("firmware_replay", json!({"recording":"a.rec","slots":{"ap":"old","mcu":"old"}}), "firmware_error");

    record(&mut c, DIRECT, "d.rec", json!({}), false);
    assert_eq!(replay(&mut c, "d.rec", json!({"ap":"fw"}))["replay"], "match");
    assert_eq!(replay(&mut c, "d.rec", json!({"ap":"new"}))["first"]["step"], 1500);
    c.fails("firmware_replay", json!({"recording":"d.rec","slots":{"ap":"fw","mcu":"fw"}}), "firmware_error");

    // A range, and the size limit.
    record(&mut c, S50, "r.rec", json!({"from_ms":100,"to_ms":200}), false);
    let (reader, blocks) = read(&ws.0.join("r.rec"));
    assert_eq!((blocks.first().unwrap().step, blocks.last().unwrap().step, reader.ended), (100, 199, Some(false)));
    let ranged = replay(&mut c, "r.rec", json!({"ap":"fw","mcu":"fw"}));
    assert!(ranged["warnings"].to_string().contains("mid-run"), "{ranged}");

    // The command line: exit status says same or different.
    let binary = env!("CARGO_BIN_EXE_sweepersim");
    for (mcu, code) in [("fw", 0), ("new", 1)] {
        let out = Command::new(binary)
            .arg("replay")
            .arg(ws.0.join("a.rec"))
            .arg("--navigation-library")
            .arg(ws.0.join(format!("libfw{}", std::env::consts::DLL_SUFFIX)))
            .arg("--mcu-library")
            .arg(ws.0.join(format!("lib{mcu}{}", std::env::consts::DLL_SUFFIX)))
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(code), "{}", String::from_utf8_lossy(&out.stdout));
    }
}

#[test]
fn the_command_line_takes_the_robot_file_the_link_and_a_recording() {
    let ws = Scratch::new("cli");
    let library = compile(&ws.0, "fw", None);
    std::fs::write(
        ws.0.join("scene.txt"),
        format!("lidar 40 40 0.1 2 2 0 {}", ".".repeat(1600)),
    )
    .unwrap();
    let run = |args: &[&str]| {
        Command::new(env!("CARGO_BIN_EXE_sweepersim"))
            .arg("run")
            .args(["--scene", ws.0.join("scene.txt").to_str().unwrap(), "--for", "1s"])
            .args(["--press-start-at", "10ms", "--navigation-library", library.to_str().unwrap()])
            .args(args)
            .output()
            .unwrap()
    };
    let recording = ws.0.join("cli.rec");
    let robot = fixture();
    let direct = run(&["--robot", robot.to_str().unwrap(), "--record-inputs", recording.to_str().unwrap()]);
    assert!(direct.status.success(), "{}", String::from_utf8_lossy(&direct.stderr));
    let (reader, _) = read(&recording);
    assert_eq!((reader.get("robot"), reader.get("slots")), (Some(DIRECT), Some("ap:3")));
    let link = run(&[
        "--mcu-library", library.to_str().unwrap(), "--link", "baud=115200,latency=1ms,seed=2",
        "--link-fault", "drop,dir=ap_to_mcu,from=200ms,to=400ms",
    ]);
    assert!(link.status.success(), "{}", String::from_utf8_lossy(&link.stderr));
    let text = String::from_utf8_lossy(&link.stdout);
    assert!(text.contains("LINK ") && text.contains("dropped"), "{}", &text[..text.len().min(2000)]);
    // Strict implies the link; storage is kept in a directory between runs.
    let flash = ws.0.join("flash");
    for boot in [1, 2] {
        let out = run(&["--mcu-library", library.to_str().unwrap(), "--strict", "--storage", flash.to_str().unwrap()]);
        let console = String::from_utf8_lossy(&out.stderr);
        assert!(out.status.success() && console.contains(&format!("boot {boot} of role 1")), "{console}");
        assert!(console.contains("link=115200"), "{console}");
    }
    assert_eq!(std::fs::read(flash.join("mcu.bin")).unwrap()[..2], [0, 2]);
    let bad = run(&["--mcu-library", library.to_str().unwrap(), "--link-fault", "drop"]);
    assert_eq!(bad.status.code(), Some(2));
}

/// The S50 with other slot names, and a robot like the K10+: one processor
/// `linux` that navigates and drives, and a radio that is left empty.
fn other_slot_names(dir: &Path) -> [PathBuf; 2] {
    let s50 = include_str!("../../../robots/s50/robot.sdf")
        .replace("<model name=\"roborock_s50\">", "<model name=\"synthetic_renamed\">")
        .replace("sim:processor name=\"ap\"", "sim:processor name=\"linux\"")
        .replace("sim:processor name=\"mcu\"", "sim:processor name=\"motors\"").replace(">mcu:", ">motors:").replace("processor=\"mcu\"", "processor=\"motors\"").replace("processor=\"ap\"", "processor=\"linux\"");
    let k10 = std::fs::read_to_string(fixture()).unwrap();
    let from = k10.find("<sim:processor ").unwrap();
    let to = from + k10[from..].find("/>").unwrap() + 2;
    let k10 = k10.replace(
        &k10[from..to],
        r#"<sim:processor name="linux" chip="RK3308" role="both"/><sim:processor name="radio" chip="RTL8762C" role="neither"/>"#,
    );
    [("renamed.sdf", s50), ("k10.sdf", k10)].map(|(name, text)| {
        let file = dir.join(name);
        std::fs::write(&file, text).unwrap();
        file
    })
}

#[test]
fn a_robot_starts_whatever_its_slots_are_called() {
    let ws = Scratch::new("slots");
    compile(&ws.0, "fw", None);
    let [renamed, k10] = other_slot_names(&ws.0);
    let mut c = Client::new(&[
        "--robot", renamed.to_str().unwrap(), "--robot", k10.to_str().unwrap(),
        "--workspace", ws.0.to_str().unwrap(), "--allow-code",
    ]);
    let path = format!("libfw{}", std::env::consts::DLL_SUFFIX);
    c.ok("firmware_register", json!({"id":"fw","kind":"sil_library","path":path}));
    for (model, slots) in [
        ("synthetic_renamed", json!({"linux":"fw","motors":"fw"})),
        (DIRECT, json!({"linux":"fw"})),
    ] {
        let catalog = c.ok("sim_catalog", json!({"model":model}));
        let names = |v: &Value| v.as_object().unwrap().keys().cloned().collect::<Vec<_>>();
        assert_eq!(names(&catalog["slot_roles"]), names(&slots), "{catalog}");
        let key = create(&mut c, json!({"model":model,"scene":"room","slots":slots}));
        press(&mut c, &key);
        run(&mut c, &key, 200);
        c.ok("session_close", with(&key, json!({})));
    }
    let radio = c.fails("session_create", json!({"model":DIRECT,"scene":"room","slots":{"linux":"fw","radio":"fw"}}), "processor_slots");
    assert!(radio["message"].as_str().unwrap().contains("leave it empty"), "{radio}");
}
