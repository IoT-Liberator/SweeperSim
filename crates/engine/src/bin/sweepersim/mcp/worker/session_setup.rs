// SPDX-License-Identifier: Apache-2.0
//! The session a worker is started for, from the server's first request.

use super::*;

/// The `link` argument of `session_create`; the schema has checked its types.
fn link_of(v: &Value) -> Option<LinkConfig> {
    v.as_object()?;
    let d = LinkConfig::default();
    let faults = v["faults"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|f| {
            let mut rule = LinkFaultRule::new(LinkFaultKind::parse(f["kind"].as_str()?)?);
            rule.direction = match f["direction"].as_str() {
                Some("ap_to_mcu") => Some(0),
                Some("mcu_to_ap") => Some(1),
                _ => None,
            };
            rule.probability = f["probability"].as_f64().unwrap_or(rule.probability);
            rule.from_ms = f["from_ms"].as_u64().unwrap_or(0);
            rule.to_ms = f["to_ms"].as_u64();
            rule.delay_ms = f["delay_ms"].as_f64().unwrap_or(rule.delay_ms);
            Some(rule)
        });
    Some(LinkConfig {
        baud: v["baud"]
            .as_u64()
            .map_or(d.baud, |b| b.min(u64::from(u32::MAX)) as u32),
        latency_us: v["latency_us"].as_u64().unwrap_or(0),
        jitter_us: v["jitter_us"].as_u64().unwrap_or(0),
        seed: v["seed"].as_u64().unwrap_or(0),
        faults: faults.collect(),
    })
}

fn record_of(v: &Value, slots: &[String; 2]) -> Option<RecordInputs> {
    Some(RecordInputs {
        path: path(&v["path"])?,
        from_ms: v["from_ms"].as_u64().unwrap_or(0),
        to_ms: v["to_ms"].as_u64(),
        max_bytes: v["max_mb"].as_u64().unwrap_or(256) << 20,
        slot: v["slot"]
            .as_str()
            .and_then(|given| slots.iter().position(|slot| slot == given))
            .map(|i| i as u8),
    })
}

fn path(v: &Value) -> Option<PathBuf> {
    v.as_str().map(PathBuf::from)
}

/// The `slots` argument that puts the library `id` where it fits.
fn what_to_write(id: &str, fills: &[String]) -> String {
    if fills.is_empty() {
        return "It fills no slot of this robot.".into();
    }
    let whole = fills.iter().any(|slot| slot == "all");
    let slots: Vec<String> = fills
        .iter()
        .filter(|slot| !whole || *slot == "all")
        .map(|slot| format!("\"{slot}\":\"{id}\""))
        .collect();
    format!("Write it as slots {{{}}}.", slots.join(","))
}

pub(super) fn open(init: &Value, console: Console, mut out: Box<dyn Write>) -> Result<Worker, ()> {
    let mut report = |error: Value| {
        let _ = writeln!(
            out,
            "{}",
            json!({"done":{"state":"failed","t":0,"error":error}})
        );
        let _ = out.flush();
    };
    let mut spec = RunSpec {
        robot: init["robot"].as_str().map(String::from),
        scene: path(&init["scene"]),
        seed: init["seed"].as_u64().unwrap_or(0),
        serial: init["serial"].as_bool().unwrap_or(false),
        duration: init["duration_ns"].as_u64().map(VirtualDuration),
        start: init["start"].as_array().map(|a| {
            let n = |i: usize| a.get(i).and_then(Value::as_f64).unwrap_or(0.0);
            [n(0), n(1), n(2)]
        }),
        ..Default::default()
    };
    // The robot's processor slots, the navigating one first.
    let slots = match robot_facts(spec.robot.as_deref().unwrap_or_default()) {
        Ok(facts) => <[String; 2]>::try_from(facts.slots.clone()).unwrap_or_else(|_| {
            [
                facts.slots.first().cloned().unwrap_or_default(),
                String::new(),
            ]
        }),
        Err(message) => {
            report(json!({"code":"invalid_argument","message":message.to_string()}));
            return Err(());
        }
    };
    for (index, slot) in slots.iter().map(String::as_str).chain(["all"]).enumerate() {
        let item = &init["slots"][slot];
        let file = path(&item["path"]);
        match (item["kind"].as_str(), index) {
            (Some(kind @ ("firmware_library" | "register_library")), _) => {
                let registers = kind == "register_library";
                spec.processors.extend(
                    file.map(|file| (slot.to_string(), crate::options::Filled { registers, file })),
                );
            }
            (Some("mcu_image"), _) => {
                spec.firmware = file.map(|f| (f, crate::options::Origin::Custom))
            }
            (Some("linux_boot"), _) if item["tree"].is_string() => {
                spec.linux_image = file;
                spec.device_tree = path(&item["tree"]);
                spec.initrd = path(&item["initrd"]);
            }
            (Some("linux_boot"), _) if item["kernel"].is_null() => {
                spec.flash = file.map(|f| (f, crate::options::Origin::Custom));
            }
            (Some("linux_boot"), _) => {
                spec.root = file.map(|f| (f, crate::options::Origin::Custom));
                spec.linux_image = path(&item["kernel"]);
            }
            _ => {}
        }
    }
    // A library that cannot be what its slot asks is refused here, not at the
    // start. What is no firmware library is left to the start to name.
    let robot = spec.robot.as_deref().unwrap_or_default();
    for (slot, filled) in spec.processors.iter().filter(|(_, f)| !f.registers) {
        for library in read_firmware(std::slice::from_ref(&filled.file)) {
            if let Err(e) = library.fits(robot, slot) {
                let id = init["slots"][slot]["id"].as_str().unwrap_or_default();
                report(json!({"code":"invalid_argument","message":e.to_string(),
                    "hint":what_to_write(id, &library.slots(robot))}));
                return Err(());
            }
        }
    }
    // A session with an emulated chip or a register library runs to deadlines.
    let board = spec.processors.values().any(|p| p.registers)
        || spec.firmware.is_some()
        || spec.root.is_some()
        || spec.flash.is_some()
        || spec.device_tree.is_some();
    spec.link = link_of(&init["link"]);
    let mut config = match session_config(&spec) {
        Ok(config) => config,
        Err(e) => {
            report(json!({"code":"invalid_argument","message":e.message}));
            return Err(());
        }
    };
    config.battery_soc = init["battery_soc"].as_f64();
    config.libraries.record = record_of(&init["record"], &slots);
    config.libraries.storage = path(&init["storage"]);
    request_board_features(&mut config, true, START_PRESS_AT);
    let host = EngineHost::new(HostSettings {
        unicorn_library: path(&init["host"]["unicorn"]),
        shim_dir: path(&init["host"]["shim"]),
        unicorn_worker: path(&init["host"]["worker"]),
    });
    let end = config.end;
    let created = host
        .create(SessionRole::Independent, config)
        .and_then(|session| session.info().map(|info| (session, info)));
    match created {
        Ok((session, info)) => Ok(Worker {
            out,
            console,
            host,
            session,
            key: info.key,
            board,
            slots,
            end,
            cursor: None,
            tickets: Vec::new(),
            pose: [0.0; 3],
            wheels: [0.0; 2],
            last_ray_at: 0,
            truths: Vec::new(),
            sense: Default::default(),
            link: Default::default(),
            slip: Slip::default(),
            counted: (0, 0),
        }),
        Err(e) => {
            report(failure(&e));
            Err(())
        }
    }
}
