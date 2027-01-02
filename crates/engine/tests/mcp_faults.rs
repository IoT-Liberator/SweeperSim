// SPDX-License-Identifier: Apache-2.0
//! The board view, faults and world changes through MCP, on software in the
//! loop and on a board with register libraries, and who may read back an
//! emulated processor. Build the firmware artifacts first (docs/mcp.md).

#[path = "common/mcp_client.rs"]
mod client;

use client::{with, Client, Scratch};
use serde_json::{json, Value};

fn server(ws: &Scratch, extra: &[&str]) -> Client {
    let path = client::compile_firmware(&ws.0, "mcp_faults/probe.rs", "probe", None);
    let mut args = vec!["--workspace", ws.0.to_str().unwrap(), "--allow-code"];
    args.extend_from_slice(extra);
    let mut c = Client::new(&args);
    c.ok(
        "firmware_register",
        json!({"id":"probe","kind":"firmware_library","path":path}),
    );
    c
}

struct Bench<'a> {
    c: &'a mut Client,
    key: Value,
}

impl Bench<'_> {
    fn open<'a>(c: &'a mut Client, scene: &str, more: Value) -> Bench<'a> {
        let made = c.ok(
            "session_create",
            with(
                &json!({"model":"roborock_s50","scene":scene,"slots":{"ap":"probe","mcu":"probe"}}),
                more,
            ),
        );
        let key = json!({"session":made["session"],"generation":made["generation"]});
        Bench { c, key }
    }

    fn press(&mut self, button: &str) {
        self.c.ok(
            "input_send",
            with(
                &self.key,
                json!({"kind":"button","button":button,"hold":"20ms"}),
            ),
        );
    }

    fn run(&mut self, ms: u64) {
        self.c.ok("sim_run", with(&self.key, json!({"for_ms":ms})));
    }

    fn fault(&mut self, fault: &str, target: &str, more: Value) {
        self.c.ok(
            "input_send",
            with(
                &self.key,
                with(&json!({"kind":"fault","fault":fault,"target":target}), more),
            ),
        );
    }

    fn state(&mut self) -> Value {
        self.c
            .ok("robot_state", json!({"session":self.key["session"]}))
    }

    fn board(&mut self, name: &str) -> f64 {
        let state = self.state();
        state["board"][name]
            .as_f64()
            .unwrap_or_else(|| panic!("no board value {name}: {state}"))
    }

    fn position(&mut self) -> [f64; 2] {
        let p = self.state()["truth"]["position_m"].clone();
        [p[0].as_f64().unwrap(), p[1].as_f64().unwrap()]
    }

    fn close(self) -> String {
        self.c.ok("session_close", self.key)["run"]
            .as_str()
            .unwrap()
            .to_owned()
    }
}

fn apart(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// A fault is offered at the parts a robot has, the ones its firmware is told
/// of, and at no others.
#[test]
fn each_robot_is_offered_the_faults_of_its_own_parts() {
    // The other robots are served as a matter of course.
    let mut c = Client::new(&["--robot", "switchbot_k10_plus"]);
    let parts = [
        ("wall_follow", "wall_follow.code"),
        ("dock_ir.left", "dock_ir.left.level"),
        ("dock_ir.top", "dock_ir.top.level"),
        ("dock_ir.right", "dock_ir.right.level"),
        ("lidar", "lidar.duty"),
        ("imu", "imu.gyro.x"),
        ("bin", "bin.removed"),
        ("cap", "cap.pressed"),
    ];
    for robot in sweepersim_robot_catalog::ROBOTS {
        let names = sweepersim_engine::host::firmware_names(Some(robot.name)).unwrap();
        let facts = sweepersim_engine::host::robot_facts(robot.name).unwrap();
        let catalog = c.ok("sim_catalog", json!({"model":robot.name}));
        let faults = catalog["faults"].as_array().unwrap();
        let offered = |target: &str| {
            faults
                .iter()
                .any(|f| f["targets"].as_array().unwrap().iter().any(|t| t == target))
        };
        for (target, name) in parts {
            assert_eq!(
                offered(target),
                names.contains(name),
                "{}: {target}",
                robot.name
            );
        }
        // One processor has no link to disturb.
        assert_eq!(offered("link_both"), !facts.direct, "{}", robot.name);
        assert!(
            faults
                .iter()
                .all(|f| !f["targets"].as_array().unwrap().is_empty()),
            "{}: {faults:?}",
            robot.name
        );
    }
}

#[test]
fn actuators_and_faults_reach_the_pins() {
    let ws = Scratch::new("faults");
    let mut c = server(&ws, &[]);
    let mut b = Bench::open(&mut c, "bathroom", json!({}));
    b.press("start");
    b.run(1500);
    assert_eq!(b.board("fan.duty"), 0.6);
    assert_eq!(b.board("led.1"), 0.5);
    assert!(b.board("fan.tach") > 100.0);
    let running = b.board("wheel.left.current").abs();
    assert!(running > 0.0);
    assert!(
        b.state()["sensors"]["lidar"]["rays_angle_rad_range_m"]
            .as_array()
            .unwrap()
            .len()
            > 10
    );

    // A stalled wheel draws more; an open winding draws nothing.
    b.fault("wheel_stall", "wheel.left", json!({"for_ms":300}));
    b.fault("wheel_free", "wheel.right", json!({"for_ms":300}));
    b.run(200);
    assert!(b.board("wheel.left.current").abs() > 2.0 * running, "stall");
    assert_eq!(b.board("wheel.right.current"), 0.0);
    b.run(400);

    // A disconnected encoder: the wheel turns, no pulses arrive.
    b.fault("encoder_disconnected", "wheel.left", json!({}));
    b.run(20);
    let before = b.state()["sensors"]["wheel.left.pulses"].clone();
    b.run(300);
    let after = b.state()["sensors"]["wheel.left.pulses"].clone();
    assert_eq!(before["pulses"], after["pulses"]);
    assert_eq!(after["rim_speed_m_s"], 0.0);
    b.fault(
        "encoder_disconnected",
        "wheel.left",
        json!({"active":false}),
    );
    b.press("dock"); // stop
    b.run(500);

    // Floor, wall, bumper, IMU, scanner.
    let floor = b.board("cliff_front_left.code");
    b.fault("sensor_dark", "cliff_front_left", json!({}));
    b.fault("sensor_blocked", "wall_follow", json!({}));
    b.fault("bumper_stuck", "bumper.right", json!({}));
    b.fault("imu_bias", "imu", json!({"values":{"gyro_z":0.5}}));
    b.fault("sensor_dark", "lidar", json!({}));
    b.run(300);
    assert!(b.board("cliff_front_left.code") < floor);
    assert!(b.board("wall_follow.code") > 3000.0);
    let state = b.state();
    assert_eq!(state["sensors"]["bumper.right"]["pressed"], true);
    assert_eq!(state["sensors"]["cliff_front_left.drop"]["no_floor"], true);
    assert!((state["sensors"]["imu"]["gyro_rad_s"][2].as_f64().unwrap() - 0.5).abs() < 0.05);
    let rays = state["sensors"]["lidar"]["rays_angle_rad_range_m"]
        .as_array()
        .unwrap()
        .clone();
    assert!(
        !rays.is_empty() && rays.iter().all(|r| r[1] == 0.0),
        "{rays:?}"
    );
    for (fault, target) in [
        ("sensor_dark", "cliff_front_left"),
        ("sensor_blocked", "wall_follow"),
        ("bumper_stuck", "bumper.right"),
        ("imu_bias", "imu"),
        ("sensor_dark", "lidar"),
    ] {
        b.fault(fault, target, json!({"active":false}));
    }
    b.fault(
        "imu_noise",
        "imu",
        json!({"values":{"gyro_rms":0.2,"seed":7},"for_ms":200}),
    );
    b.run(100);
    assert!(
        b.state()["sensors"]["imu"]["gyro_rad_s"][2]
            .as_f64()
            .unwrap()
            .abs()
            > 1e-3
    );

    // Bin and cap.
    b.run(300);
    b.fault("bin_removed", "bin", json!({}));
    b.fault("cap_pressed", "cap", json!({"for_ms":100}));
    b.run(20);
    assert_eq!(b.board("bin.removed"), 1.0);
    assert_eq!(b.board("cap.pressed"), 1.0);
    b.fault("bin_removed", "bin", json!({"active":false}));
    b.run(300);
    assert_eq!(b.board("bin.removed"), 0.0);
    assert_eq!(b.board("cap.pressed"), 0.0);

    // Push a standing robot.
    let at = b.position();
    b.fault(
        "push",
        "robot",
        json!({"values":{"force_x":30},"for_ms":500}),
    );
    b.run(1000);
    assert!(b.position()[0] - at[0] > 0.02, "{at:?} {:?}", b.position());

    // Lift it: the wheels hang, no floor is seen; put it down elsewhere.
    b.fault("lift", "robot", json!({}));
    b.run(1000);
    assert_eq!(b.board("wheel.left.hanging"), 1.0);
    assert_eq!(b.board("wheel.right.hanging"), 1.0);
    assert_eq!(
        b.state()["sensors"]["cliff_side_right.drop"]["no_floor"],
        true
    );
    let to = [2.0, 1.3];
    b.fault(
        "place",
        "robot",
        json!({"values":{"x":to[0],"y":to[1],"yaw":1.0}}),
    );
    b.run(1000);
    assert!(apart(b.position(), to) < 0.03, "{:?}", b.position());
    assert_eq!(b.board("wheel.left.hanging"), 0.0);
    assert_eq!(
        b.state()["sensors"]["cliff_side_right.drop"]["no_floor"],
        false
    );

    // A place inside a wall is refused.
    let refused = b.c.call(
        "input_send",
        with(
            &b.key,
            json!({"kind":"fault","fault":"place","target":"robot","values":{"x":0,"y":0,"yaw":0}}),
        ),
    );
    assert_eq!(refused["error"]["code"], "invalid_argument", "{refused}");

    // Everything is in the record, at its virtual time.
    let events = b.c.ok(
        "events_read",
        json!({"session":b.key["session"],"kinds":["disturbance","board"],"limit":500}),
    );
    let text = events["events"].to_string();
    for word in [
        "wheel_stall",
        "lift",
        "place",
        "push",
        "bin.removed",
        "wheel.left.hanging",
    ] {
        assert!(text.contains(word), "{word}: {text}");
    }
    let session = b.key["session"].clone();
    let digest = b.c.ok("session_status", json!({"session":session}))["digest"].clone();
    let run = b.close();
    let again = c.ok("session_replay", json!({"run":run}));
    assert_eq!(again["identical_to_source"], true, "{again}");
    assert_eq!(again["digest"], digest);
    c.ok("session_close", json!({"session":again["session"]}));
}

#[test]
fn a_seated_robot_charges_when_enabled_and_discharges_otherwise() {
    let ws = Scratch::new("charge");
    let mut c = server(&ws, &[]);
    // dock_room starts seated on the station.
    let mut b = Bench::open(&mut c, "dock_room", json!({"battery_soc":0.3}));
    b.run(1000);
    assert_eq!(b.board("dock.present"), 1.0);
    assert_eq!(b.board("charger.gate"), 0.0);
    assert!(b.board("battery.cell.current") < 0.0);
    let soc = b.board("battery.soc");
    assert!((soc - 0.3).abs() < 1e-3);
    b.press("spot");
    b.run(60_000);
    assert_eq!(b.board("charger.charging"), 1.0);
    assert!((b.board("battery.cell.current") - 1.472).abs() < 1e-9);
    assert!(b.board("battery.soc") > soc + 0.003);
    // A dark receiver hears nothing while the others do.
    b.fault("sensor_dark", "dock_ir.left", json!({}));
    b.run(100);
    let (left, top) = (
        b.board("dock_ir.left.pulses"),
        b.board("dock_ir.top.pulses"),
    );
    b.run(500);
    assert_eq!(b.board("dock_ir.left.pulses"), left);
    assert!(b.board("dock_ir.top.pulses") > top);
    // Lifted off the pads it discharges although charging stays enabled.
    b.fault("lift", "robot", json!({}));
    b.run(1000);
    assert_eq!(b.board("dock.present"), 0.0);
    assert!(b.board("battery.cell.current") < 0.0);
    b.close();
    // The same conditions give the same bytes.
    let mut digests = Vec::new();
    for _ in 0..2 {
        let mut b = Bench::open(&mut c, "dock_room", json!({"battery_soc":0.3}));
        b.press("spot");
        b.run(2000);
        let soc = b.board("battery.soc");
        let session = b.key["session"].clone();
        digests.push((
            b.c.ok("session_status", json!({"session":session}))["digest"].clone(),
            soc.to_bits(),
        ));
        b.close();
    }
    assert_eq!(digests[0], digests[1]);
}

#[test]
fn boards_take_the_same_faults_and_show_their_pins() {
    let ws = Scratch::new("boardfaults");
    let mut c = server(&ws, &[]);
    c.register_libraries(&ws);
    let mut digests = Vec::new();
    for split in [false, true] {
        let made = c.ok(
            "session_create",
            json!({"model":"roborock_s50","scene":"dock_room","duration_ms":3000,"sync":"serial",
            "battery_soc":0.4,"slots":{"ap":"ap_registers","mcu":"mcu_registers"}}),
        );
        let key = json!({"session":made["session"],"generation":made["generation"]});
        c.ok(
            "input_send",
            with(
                &key,
                json!({"kind":"fault","fault":"bin_removed","target":"bin","at_ms":500}),
            ),
        );
        c.ok(
            "input_send",
            with(
                &key,
                json!({"kind":"fault","fault":"lift","target":"robot","at_ms":1000,"for_ms":1000}),
            ),
        );
        c.ok("sim_run", with(&key, json!({"for_ms":800})));
        let state = c.ok(
            "robot_state",
            json!({"session":key["session"],"layers":["board"]}),
        );
        assert_eq!(state["board"]["bin.removed"], 1.0, "{state}");
        assert!(
            (state["board"]["battery.soc"].as_f64().unwrap() - 0.4).abs() < 1e-3,
            "{state}"
        );
        assert_eq!(state["board"]["wheel.left.hanging"], 0.0);
        c.ok("sim_run", with(&key, json!({"for_ms":1000})));
        let state = c.ok(
            "robot_state",
            json!({"session":key["session"],"layers":["board"]}),
        );
        assert_eq!(state["board"]["wheel.left.hanging"], 1.0, "{state}");
        assert_eq!(state["board"]["dock.present"], 0.0, "{state}");
        // Where and how often the run is paused changes nothing.
        if split {
            for _ in 0..3 {
                c.ok("sim_run", with(&key, json!({"for_ms":137})));
            }
        }
        c.ok("sim_run", key.clone());
        let events = c.ok("events_read", json!({"session":key["session"],"kinds":["disturbance","board","uart","bus","console"],"limit":500}));
        let mut events = events["events"].clone();
        for event in events.as_array_mut().unwrap() {
            event.as_object_mut().unwrap().remove("seq");
        }
        let text = events.to_string();
        assert!(text.contains("lift"), "{text}");
        let truth = c.ok(
            "robot_state",
            json!({"session":key["session"],"layers":["truth","board"]}),
        );
        digests.push((text, truth["truth"].to_string(), truth["board"].to_string()));
        c.ok("session_close", json!({"session":key["session"]}));
    }
    assert_eq!(digests[0], digests[1]);
}

/// Enable USART2 and echo every byte back.
fn echo() -> Vec<u8> {
    let mut image = 0x2001_0000u32.to_le_bytes().to_vec();
    image.extend(0x0800_0009u32.to_le_bytes());
    for op in [
        0x4806u16, 0x4907, 0x6001, 0x4807, 0x2107, 0x6081, 0x4906, 0x60c1, 0x6801, 0x0689, 0xd5fc,
        0x6841, 0x6041, 0xe7f9,
    ] {
        image.extend(op.to_le_bytes());
    }
    for word in [0x4002_101cu32, 1 << 17, 0x4000_4400, 0x200c] {
        image.extend(word.to_le_bytes());
    }
    image
}

#[test]
fn only_an_image_the_owner_declared_can_be_read_back() {
    let ws = Scratch::new("inspect");
    std::fs::write(ws.0.join("mine.bin"), echo()).unwrap();
    std::fs::write(ws.0.join("other.bin"), echo()).unwrap();
    let own = ws.0.join("mine.bin");
    let mut c = server(&ws, &["--own-mcu-image", own.to_str().unwrap()]);
    c.register_libraries(&ws);
    c.ok(
        "firmware_register",
        json!({"id":"other","kind":"mcu_image","path":"other.bin"}),
    );
    for (mcu, allowed) in [("owner_mcu_image", true), ("other", false)] {
        let made = c.ok(
            "session_create",
            json!({"model":"roborock_s50","scene":"bathroom","duration_ms":1000,"sync":"serial",
            "slots":{"ap":"ap_registers","mcu":mcu}}),
        );
        let key = json!({"session":made["session"],"generation":made["generation"]});
        c.ok("sim_run", with(&key, json!({"for_ms":100})));
        let registers = with(&key, json!({"what":"registers"}));
        if !allowed {
            c.fails("mcu_inspect", registers, "permission_denied");
            c.ok("session_close", json!({"session":key["session"]}));
            continue;
        }
        let read = c.ok("mcu_inspect", registers);
        let pc = read["registers"]["pc"].as_str().unwrap();
        let pc = u32::from_str_radix(pc.trim_start_matches("0x"), 16).unwrap();
        assert!((0x0800_0000..0x0800_0100).contains(&pc), "{read}");
        let flash = c.ok(
            "mcu_inspect",
            with(
                &key,
                json!({"what":"memory","address":0x0800_0000u32,"bytes":8}),
            ),
        );
        assert_eq!(flash["hex"], "0000012009000008", "{flash}");
        // USART2's baud rate divider, as the image set it.
        let brr = c.ok(
            "mcu_inspect",
            with(
                &key,
                json!({"what":"memory","address":0x4000_4408u32,"bytes":4}),
            ),
        );
        assert_eq!(brr["hex"], "07000000", "{brr}");
        c.fails(
            "mcu_inspect",
            with(
                &key,
                json!({"what":"memory","address":0x1fff_f000u32,"bytes":4}),
            ),
            "invalid_argument",
        );
        c.ok("session_close", json!({"session":key["session"]}));
    }
}

/// A library in a slot it cannot fill is refused when the session is made,
/// also without a start, under the name the client gave it and with what to
/// write instead.
#[test]
fn a_misplaced_library_is_refused_when_the_session_is_made() {
    let ws = Scratch::new("misplaced");
    let mut c = server(&ws, &[]);
    for (slots, said, write) in [
        (
            json!({"all":"probe"}),
            "probe can be ap or mcu, not all.",
            r#"{"ap":"probe","mcu":"probe"}"#,
        ),
        (
            json!({"ap":"probe","mcu":"minimal_universal"}),
            "minimal_universal can be all, not mcu.",
            r#"{"all":"minimal_universal"}"#,
        ),
    ] {
        let refused = c.fails(
            "session_create",
            json!({"model":"roborock_s50","scene":"bathroom","slots":slots,"start_now":false}),
            "invalid_argument",
        );
        assert_eq!(refused["message"], said);
        assert!(
            refused["hint"].as_str().unwrap().contains(write),
            "{refused}"
        );
    }
    assert_eq!(c.ok("session_status", json!({})), json!({"sessions":[]}));
}

/// The catalogue shows the slots of every robot and which of them each
/// packaged library fills.
#[test]
fn the_catalogue_says_where_each_packaged_library_goes() {
    let mut c = Client::new(&[]);
    let catalog = c.ok("sim_catalog", json!({}));
    for robot in catalog["robots"].as_array().unwrap() {
        assert_eq!(robot["slots"], json!(["ap", "mcu"]), "{robot}");
        assert_eq!(
            robot["libraries"]["minimal_universal"],
            json!(["all"]),
            "{robot}"
        );
    }
}

/// What the schemas and the dock's note say is what the server does.
#[test]
fn the_words_name_what_is_there() {
    let mut c = Client::new(&[]);
    let tool = |name: &str| c.tools.iter().find(|t| t["name"] == name).unwrap().clone();
    for (name, argument, word) in [
        (
            "session_create",
            "duration_ms",
            "refused for firmware libraries",
        ),
        ("input_send", "hold", "Required for kind button"),
    ] {
        let said = tool(name)["inputSchema"]["properties"][argument]["description"].to_string();
        assert!(said.contains(word), "{name} {argument}: {said}");
    }
    assert!(tool("sim_catalog")["description"]
        .as_str()
        .unwrap()
        .contains("size_m"));
    let key = c.demo("dock_room");
    let state = c.ok("robot_state", json!({"session":key["session"]}));
    let note = state["dock"]["note"].as_str().unwrap();
    assert!(
        note.contains("dock.present") && state["board"]["dock.present"].is_number(),
        "{state}"
    );
}

/// After a start that failed, every call that wants to go on names the way on.
#[test]
fn a_failed_start_leaves_the_way_on() {
    let ws = Scratch::new("refusing");
    let path = client::compile_firmware(&ws.0, "mcp_faults/probe.rs", "refusing", Some("refuses"));
    let mut c = Client::new(&["--workspace", ws.0.to_str().unwrap(), "--allow-code"]);
    c.ok(
        "firmware_register",
        json!({"id":"refusing","kind":"firmware_library","path":path}),
    );
    let made = c.ok(
        "session_create",
        json!({"model":"roborock_s50","scene":"bathroom","slots":{"ap":"refusing","mcu":"refusing"},"start_now":false}),
    );
    let key = json!({"session":made["session"],"generation":made["generation"]});
    assert!(c.call("session_start", key.clone())["error"].is_object());
    for (name, more) in [
        ("sim_run", json!({"for_ms":10})),
        (
            "input_send",
            json!({"kind":"button","button":"start","hold":"20ms"}),
        ),
    ] {
        let error = c.call(name, with(&key, more))["error"].clone();
        let hint = error["hint"].as_str().unwrap_or("");
        assert!(hint.contains("session_reset"), "{name}: {error}");
    }
}
