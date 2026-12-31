// SPDX-License-Identifier: Apache-2.0
//! Checking what a caller asks for: inputs, faults, conditions.

use super::*;

pub(super) fn stop_of(done: &Value, until: &[Value]) -> Value {
    let mut stop = json!({"reason":done["stop"]});
    if let Some(i) = done["matched"].as_u64() {
        stop["matched"] = json!(i);
        if let Some(c) = until.get(i as usize) {
            stop["condition"] = c.clone();
        }
    }
    stop
}

pub(super) fn triple(value: &Value) -> Answer<[f64; 3]> {
    let v: Vec<f64> = value
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(Value::as_f64)
        .filter(|v| v.is_finite())
        .collect();
    <[f64; 3]>::try_from(v).map_err(|_| invalid("start_pose is [x, y, yaw] in metres and radians"))
}

/// Arguments another mode of the same tool uses.
pub(super) fn only_without(args: &Value, names: &[&str], why: &str) -> Answer<()> {
    match names.iter().find(|n| args.get(**n).is_some()) {
        Some(name) => Err(invalid(format!("{name} is not used here: {why}."))),
        None => Ok(()),
    }
}

/// The worker's form of an input, from `input_send` arguments or a batch
/// scenario's input. `common` names the members every kind shares.
pub(super) fn build_input(
    args: &Value,
    common: &[&str],
    board: bool,
    scene: &Scene,
    robot: &RobotFacts,
) -> Answer<Value> {
    // No argument is dropped without a word.
    let takes: &[&str] = match args["kind"].as_str() {
        Some("fault") => &["fault", "target", "values", "active", "at_ms", "for_ms"],
        Some("uart") => &["port", "text", "bytes_hex", "at_ms"],
        Some("drive") => &["forward_m_s", "yaw_rad_s", "at_ms"],
        Some("command") => &["command", "at_ms"],
        _ => &["button", "hold", "at_ms"],
    };
    let unused = args
        .as_object()
        .into_iter()
        .flatten()
        .map(|(k, _)| k.as_str())
        .find(|k| !common.contains(k) && !takes.contains(k));
    if let Some(name) = unused {
        return Err(invalid(format!("This kind of input does not take {name}."))
            .hint(format!("It takes: {}.", takes.join(", "))));
    }
    let mut input = if args["kind"] == "fault" {
        fault_input(args, scene, robot)?
    } else if args["kind"] == "uart" {
        if !board {
            return Err(
                Fail::new("unsupported", "Firmware libraries have no UART input.")
                    .hint("UART bytes reach the application processor of board sessions only."),
            );
        }
        let mut input = json!({"bytes":uart_bytes(args)?});
        if let Some(port) = args.get("port") {
            input["port"] = port.clone();
        }
        input
    } else if args["kind"] == "command" {
        let id = args["command"]
            .as_str()
            .ok_or_else(|| invalid("A command input needs command."))?;
        if !board || !robot.commands.iter().any(|command| command.id == id) {
            let ids: Vec<&str> = robot.commands.iter().map(|command| command.id).collect();
            return Err(
                Fail::new("unsupported", "This session takes no such command.").hint(
                    match ids[..] {
                        [] => "This robot takes none.".into(),
                        _ => format!("A flash image of this robot takes: {}.", ids.join(", ")),
                    },
                ),
            );
        }
        json!({"command":id})
    } else if args["kind"] == "drive" {
        if !board {
            return Err(
                Fail::new("unsupported", "Firmware libraries drive their own wheels.")
                    .hint("Speeds are asked of the microcontroller alone in a board session."),
            );
        }
        let speed = |name: &str| {
            args[name]
                .as_f64()
                .ok_or_else(|| invalid("A drive input needs forward_m_s and yaw_rad_s."))
        };
        json!({"forward_m_s":speed("forward_m_s")?,"yaw_rad_s":speed("yaw_rad_s")?})
    } else {
        let button = args["button"]
            .as_str()
            .ok_or_else(|| invalid("A button input needs button."))?;
        let hold = args["hold"]
            .as_str()
            .ok_or_else(|| invalid("A button input needs hold, such as \"200ms\"."))?;
        let ns = duration_ns(hold)
            .ok()
            .filter(|n| (1..=3_600_000_000_000).contains(n));
        let ns = ns.ok_or_else(|| {
            invalid("hold must be a positive duration with a unit, such as 200ms, at most 1h.")
        })?;
        if board && button == "cap" {
            // The cap switch of a board is a contact held for a time.
            json!({"fault":"cap_pressed","target":"cap","for_ms":ns.div_ceil(1_000_000)})
        } else {
            json!({"button":button,"hold_ns":ns})
        }
    };
    if let Some(at) = args["at_ms"].as_u64() {
        input["at_ms"] = json!(at);
    }
    Ok(input)
}

pub(super) fn check_conditions(until: &[Value], board: bool) -> Answer<()> {
    for c in until {
        let needs: &[&str] = match c["type"].as_str().unwrap_or("") {
            "position" => &["x", "y", "radius_m"],
            "distance" => &["meters"],
            "stationary" => &["for_ms"],
            "console" => &["text"],
            _ => &[],
        };
        let optional: &[&str] = if c["type"] == "battery_soc" {
            &["at_least", "at_most"]
        } else {
            &[]
        };
        if c.as_object().into_iter().flatten().any(|(k, _)| {
            k != "type" && !needs.contains(&k.as_str()) && !optional.contains(&k.as_str())
        }) {
            return Err(invalid(format!(
                "condition {} does not take all of these members",
                c["type"]
            )));
        }
        if needs.iter().any(|k| c.get(*k).is_none()) {
            return Err(invalid(format!(
                "condition {} needs {}",
                c["type"],
                needs.join(", ")
            )));
        }
        if c["type"] == "battery_soc" && c.get("at_least").is_none() && c.get("at_most").is_none() {
            return Err(invalid("condition battery_soc needs at_least or at_most"));
        }
        if board
            && !["console", "charging", "docked", "battery_soc"]
                .contains(&c["type"].as_str().unwrap_or(""))
        {
            return Err(Fail::new(
                "unsupported",
                "Board sessions stop on console text, charging, docked or battery_soc.",
            ));
        }
    }
    Ok(())
}

/// The worker's form of a fault input, checked against the floor plan.
pub(super) fn fault_input(args: &Value, scene: &Scene, robot: &RobotFacts) -> Answer<Value> {
    let fault = args["fault"]
        .as_str()
        .ok_or_else(|| invalid("A fault input needs fault and target; sim_catalog lists them."))?;
    let target = args["target"]
        .as_str()
        .ok_or_else(|| invalid("A fault input needs target."))?;
    let kinds = sweepersim_engine::host::fault_kinds();
    let (_, listed, names) = kinds.iter().find(|k| k.0 == fault).ok_or_else(|| {
        let known: Vec<&str> = kinds.iter().map(|k| k.0).collect();
        invalid("Unknown fault.").hint(format!("Faults: {}.", known.join(", ")))
    })?;
    let targets = sweepersim_engine::host::fault_targets(fault, listed, robot);
    if targets.is_empty() {
        return Err(
            Fail::new("unsupported", "This robot has nothing this fault acts on.")
                .hint("sim_catalog faults lists what it has."),
        );
    }
    if !targets.contains(&target) {
        return Err(invalid("This fault has no such target.")
            .hint(format!("Targets: {}.", targets.join(", "))));
    }
    if args["active"] == false && (args.get("for_ms").is_some() || args.get("values").is_some()) {
        return Err(invalid(
            "active false ends a fault; it takes no values or for_ms.",
        ));
    }
    let values = args.get("values").cloned().unwrap_or_else(|| json!({}));
    if values
        .as_object()
        .is_some_and(|v| v.keys().any(|k| !names.contains(&k.as_str())))
    {
        return Err(invalid("This fault does not take these values.")
            .hint(format!("Values: {}.", names.join(", "))));
    }
    if fault == "place" {
        let at = |k: &str| {
            values[k]
                .as_f64()
                .ok_or_else(|| invalid("place needs values x, y and yaw."))
        };
        let (x, y, _) = (at("x")?, at("y")?, at("yaw")?);
        // The body's disc must stand on open floor.
        let radius = robot.radius_m;
        let clear = (0..16).all(|i| {
            let a = f64::from(i) * std::f64::consts::TAU / 16.0;
            Scene::open(scene.at(x + radius * a.cos(), y + radius * a.sin()))
        });
        if !clear || !Scene::open(scene.at(x, y)) {
            return Err(invalid(format!(
                "The robot does not fit there: a wall or unknown space is within {radius} m."
            )));
        }
    }
    let mut input =
        json!({"fault":fault,"target":target,"active":args["active"] != false,"values":values});
    for key in ["at_ms", "for_ms"] {
        if let Some(v) = args.get(key) {
            input[key] = v.clone();
        }
    }
    Ok(input)
}

pub(super) fn uart_bytes(args: &Value) -> Answer<Vec<u8>> {
    let bytes = match (args["text"].as_str(), args["bytes_hex"].as_str()) {
        (Some(text), None) => text.as_bytes().to_vec(),
        (None, Some(hex)) if hex.len() % 2 == 0 && hex.is_ascii() => (0..hex.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&hex[i..i + 2], 16))
            .collect::<Result<_, _>>()
            .map_err(|_| invalid("bytes_hex must be hexadecimal."))?,
        _ => return Err(invalid("A uart input needs text or bytes_hex.")),
    };
    if bytes.is_empty() || bytes.len() > 512 {
        return Err(invalid("A uart input holds 1 to 512 bytes."));
    }
    Ok(bytes)
}
