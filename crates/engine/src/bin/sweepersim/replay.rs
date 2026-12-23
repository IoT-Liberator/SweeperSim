// SPDX-License-Identifier: Apache-2.0
//! `sweepersim replay`: feed a recording to new builds of the libraries. Also
//! what the MCP tool `firmware_replay` starts, with `--json`.
use super::{exit, Exit};
use sweepersim_engine::host::{replay, ReplayReport};
use std::path::PathBuf;

const USAGE: &str = "replay RECORDING --navigation-library FILE [--mcu-library FILE] [--json]";

/// The report as one line of JSON, the last line this command prints.
fn json(report: &ReplayReport) -> String {
    use sweepersim_engine::host::json::Object;
    let list = |items: Vec<String>| format!("[{}]", items.join(","));
    let header = report.header.iter().fold(Object::new(), |o, (k, v)| o.str(k, v)).finish();
    let warnings = list(report.warnings.iter().map(|w| Object::new().str("text", w).finish()).collect());
    let first = report.first.as_ref().map(|d| {
        Object::new()
            .int("step", d.step)
            .str("slot", &d.slot)
            .str("field", &d.field)
            .str("recorded", &d.recorded)
            .str("replayed", &d.replayed)
            .finish()
    });
    Object::new()
        .str("replay", if report.first.is_some() { "differs" } else { "match" })
        .int("steps", report.steps)
        .int("compared", report.compared)
        .opt("first", first)
        .raw("warnings", &warnings)
        .raw("header", &header)
        .finish()
}

pub fn run(args: &[String]) -> Exit {
    let (mut recording, mut ap, mut mcu, mut as_json) = (None, None, None, false);
    let mut args = args.iter();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--navigation-library" => ap = args.next().map(PathBuf::from),
            "--mcu-library" => mcu = args.next().map(PathBuf::from),
            "--json" => as_json = true,
            _ if !arg.starts_with("--") && recording.is_none() => recording = Some(PathBuf::from(arg)),
            _ => return exit(2, USAGE),
        }
    }
    let (Some(recording), Some(ap)) = (recording, ap) else { return exit(2, USAGE) };
    let report = match replay(&recording, &ap, mcu.as_deref()) {
        Ok(report) => report,
        Err(message) => return exit(3, format!("replay failure: {message}")),
    };
    if as_json {
        println!("{}", json(&report));
    } else {
        for warning in &report.warnings {
            println!("note: {warning}");
        }
        match &report.first {
            None => println!("match: {} outputs over {} steps are the same bytes", report.compared, report.steps),
            Some(d) => println!(
                "differs at step {} (t = {} ms), {}, field {}: recorded {}, replayed {}",
                d.step, d.step, d.slot, d.field, d.recorded, d.replayed
            ),
        }
    }
    match report.first {
        None => exit(0, "success"),
        Some(_) => exit(1, "the outputs differ"),
    }
}
