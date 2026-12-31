// SPDX-License-Identifier: Apache-2.0
//! The checks of `run_evaluate` and `batch_run`. Each is one of a few kinds;
//! each result says what was seen.

use super::fail::{invalid, Answer};
use crate::run_evaluation::{round, Record, Sample};
use serde_json::{json, Map, Value};
use sweepersim_engine::derived::wrap;

/// The event kinds of a record: what `events_read` filters by.
pub const EVENT_KINDS: [&str; 14] = [
    "bumper",
    "cliff",
    "key",
    "board",
    "disturbance",
    "input_applied",
    "console",
    "uart",
    "bus",
    "fault",
    "estimate",
    "log",
    "link",
    "loss",
];

/// The kinds an assertion can count: all but `estimate`, which samples where
/// the software believes it is at a fixed rate, so its count says nothing.
fn counted_kinds() -> impl Iterator<Item = &'static str> {
    EVENT_KINDS.into_iter().filter(|kind| *kind != "estimate")
}
/// Motion below this is standing still.
const STILL_M: f64 = 0.01;
const STILL_RAD: f64 = 0.05;

/// The member that names each kind, and what else the kind takes.
const KINDS: [(&str, &[&str]); 8] = [
    ("metric", &["op", "value"]),
    ("event", &["op", "value", "which", "from_ms", "to_ms"]),
    ("console", &["op", "value", "from_ms", "to_ms"]),
    ("still_after_ms", &["tolerance_m"]),
    ("pose_within", &[]),
    ("docked", &[]),
    ("charging", &[]),
    ("phase_order", &[]),
];

/// The kind of an assertion; an error for none, two or a member the kind has
/// no use for.
fn kind(a: &Value) -> Answer<&'static str> {
    let object = a
        .as_object()
        .ok_or_else(|| invalid("an assertion is an object"))?;
    let names: Vec<&str> = KINDS.iter().map(|k| k.0).collect();
    let found: Vec<&(&str, &[&str])> = KINDS.iter().filter(|k| object.contains_key(k.0)).collect();
    let [(name, takes)] = found[..] else {
        return Err(invalid("an assertion needs exactly one of its kinds")
            .hint(format!("Kinds: {}.", names.join(", "))));
    };
    if object
        .keys()
        .any(|k| k != name && !takes.contains(&k.as_str()))
    {
        return Err(invalid(format!(
            "a {name} assertion does not take all of these members"
        ))
        .hint(format!(
            "It takes: {}.",
            [&[*name], *takes].concat().join(", ")
        )));
    }
    Ok(name)
}

/// Reject a malformed assertion before anything runs.
pub fn validate(asserts: &[Value]) -> Answer<()> {
    for a in asserts {
        match kind(a)? {
            "metric" if a.get("op").is_none() || a.get("value").is_none() => {
                return Err(invalid("a metric assertion needs op and value"))
            }
            "event" if !counted_kinds().any(|kind| a["event"] == kind) => {
                return Err(invalid("no such event kind").hint(format!(
                    "Events: {}.",
                    counted_kinds().collect::<Vec<_>>().join(", ")
                )))
            }
            "console" if a["console"].as_str().is_none_or(str::is_empty) => {
                return Err(invalid("a console assertion needs the text to look for"))
            }
            "pose_within" => {
                let p = &a["pose_within"];
                if ["x", "y", "radius_m"].iter().any(|k| p.get(k).is_none())
                    || p.get("yaw").is_some() != p.get("yaw_tolerance_rad").is_some()
                {
                    return Err(invalid("pose_within needs x, y and radius_m; yaw and yaw_tolerance_rad go together"));
                }
            }
            "phase_order" if a["phase_order"].as_array().is_none_or(Vec::is_empty) => {
                return Err(invalid("phase_order needs at least one phase name"))
            }
            _ => {}
        }
    }
    Ok(())
}

fn holds(op: &str, x: f64, value: f64) -> bool {
    match op {
        ">=" => x >= value,
        "<=" => x <= value,
        ">" => x > value,
        "<" => x < value,
        "==" => (x - value).abs() < 1e-9,
        _ => false,
    }
}

fn metric_names(metrics: &Value, at: &str, names: &mut Vec<String>) {
    for (k, v) in metrics.as_object().into_iter().flatten() {
        let path = if at.is_empty() {
            k.clone()
        } else {
            format!("{at}.{k}")
        };
        match v {
            Value::Object(_) => metric_names(v, &path, names),
            Value::Number(_) | Value::Bool(_) => names.push(path),
            _ => {}
        }
    }
}

/// Count against `op` and `value`, at least once by default.
fn counted(a: &Value, count: usize, result: &mut Map<String, Value>) -> bool {
    let op = a["op"].as_str().unwrap_or(">=");
    let value = a["value"].as_f64().unwrap_or(1.0);
    result.insert("op".into(), json!(op));
    result.insert("value".into(), json!(value));
    result.insert("actual".into(), json!(count));
    holds(op, count as f64, value)
}

fn window(a: &Value, t_ms: f64) -> bool {
    a["from_ms"].as_f64().is_none_or(|from| t_ms >= from)
        && a["to_ms"].as_f64().is_none_or(|to| t_ms <= to)
}

fn evaluate(
    record: &Record,
    metrics: &Value,
    a: &Value,
    result: &mut Map<String, Value>,
) -> Answer<(bool, String)> {
    let end = record.t_ns as f64 / 1e6;
    let pose = record.samples.last().map_or(record.start, Sample::pose);
    Ok(match kind(a)? {
        "metric" => {
            let metric = a["metric"].as_str().unwrap_or("");
            let found = metric.split('.').try_fold(metrics, |v, k| v.get(k));
            let actual = match found {
                Some(Value::Bool(b)) => Some(f64::from(u8::from(*b))),
                Some(Value::Number(n)) => n.as_f64(),
                Some(Value::Null) => None,
                _ => {
                    let mut names = Vec::new();
                    metric_names(metrics, "", &mut names);
                    return Err(invalid("an assertion names no number in the metrics")
                        .hint(format!("Metrics: {}.", names.join(", "))));
                }
            };
            let value = a["value"]
                .as_f64()
                .ok_or_else(|| invalid("an assertion needs a numeric value"))?;
            let pass = actual.is_some_and(|x| holds(a["op"].as_str().unwrap_or(""), x, value));
            result.insert("actual".into(), json!(actual));
            let seen = actual.map_or(format!("{metric} has no value in this run"), |x| {
                format!("{metric} = {x}")
            });
            (pass, seen)
        }
        "event" => {
            let wanted = a["event"].as_str().unwrap_or("");
            let which = a["which"].as_str();
            let at = |e: &Value| e["t_ns"].as_f64().unwrap_or(0.0) / 1e6;
            let found: Vec<f64> = record
                .events
                .iter()
                .filter(|e| {
                    e["kind"] == wanted
                        // A contact or a switch counts when it closes.
                        && e["active"] != false
                        && which.is_none_or(|w| [&e["which"], &e["target"], &e["fault"]].iter().any(|v| **v == w))
                        && window(a, at(e))
                })
                .map(at)
                .collect();
            let pass = counted(a, found.len(), result);
            let mut seen = format!("{} {wanted} events", found.len());
            if let Some(first) = found.first() {
                seen.push_str(&format!(
                    ", first at {first} ms, last at {} ms",
                    found[found.len() - 1]
                ));
            }
            if record.events_dropped > 0 {
                seen.push_str(&format!(" ({} events were dropped)", record.events_dropped));
            }
            (pass, seen)
        }
        "console" => {
            let text = a["console"].as_str().unwrap_or("");
            let found: Vec<f64> = record
                .lines
                .iter()
                .filter(|(t, l)| l.contains(text) && window(a, *t))
                .map(|(t, _)| *t)
                .collect();
            let pass = counted(a, found.len(), result);
            let mut seen = format!("{} console lines hold the text", found.len());
            if let Some(first) = found.first() {
                seen.push_str(&format!(", first at {first} ms"));
            } else {
                let last: Vec<String> = record
                    .lines
                    .iter()
                    .rev()
                    .take(3)
                    .rev()
                    .map(|(_, l)| l.chars().take(100).collect())
                    .collect();
                seen.push_str(&format!(
                    "; the last of {} lines: {}",
                    record.lines.len(),
                    last.join(" | ")
                ));
            }
            (pass, seen)
        }
        "still_after_ms" => {
            let from = a["still_after_ms"].as_f64().unwrap_or(0.0);
            let tolerance = a["tolerance_m"].as_f64().unwrap_or(STILL_M);
            let later: Vec<&Sample> = record.samples.iter().filter(|s| s.t_ms() >= from).collect();
            match later.first() {
                Some(first) if end > from => {
                    let (mut moved, mut turned, mut when) = (0.0f64, 0.0f64, None);
                    for s in &later {
                        let ([x, y, yaw], [x0, y0, yaw0]) = (s.pose(), first.pose());
                        let d = (x - x0).hypot(y - y0);
                        let t = wrap(yaw - yaw0).abs();
                        moved = moved.max(d);
                        turned = turned.max(t);
                        if when.is_none() && (d > tolerance || t > STILL_RAD) {
                            when = Some(s.t_ms());
                        }
                    }
                    result.insert("actual".into(), json!(round(moved)));
                    let seen = format!(
                        "after {from} ms it moved at most {} m and turned at most {} rad",
                        round(moved),
                        round(turned)
                    );
                    (
                        when.is_none(),
                        when.map_or(seen.clone(), |w| format!("{seen}; first moved at {w} ms")),
                    )
                }
                _ => (
                    false,
                    format!("the run ended at {end} ms, not after {from} ms"),
                ),
            }
        }
        "pose_within" => {
            let p = &a["pose_within"];
            let n = |k: &str| p[k].as_f64().unwrap_or(f64::NAN);
            let away = (pose[0] - n("x")).hypot(pose[1] - n("y"));
            let mut pass = away <= n("radius_m");
            result.insert("actual".into(), json!(round(away)));
            if p.get("yaw").is_some() {
                pass &= wrap(pose[2] - n("yaw")).abs() <= n("yaw_tolerance_rad");
            }
            (
                pass,
                format!(
                    "ended at ({}, {}) yaw {}, {} m from the point",
                    round(pose[0]),
                    round(pose[1]),
                    round(wrap(pose[2])),
                    round(away)
                ),
            )
        }
        name @ ("docked" | "charging") => {
            let key = if name == "docked" {
                "dock.present"
            } else {
                "charger.charging"
            };
            let wanted = a[name] == true;
            match record.observation["board"][key].as_f64() {
                Some(v) => {
                    let now = v != 0.0;
                    result.insert("actual".into(), json!(now));
                    let dock = &metrics["dock"];
                    let place = if dock.is_null() {
                        String::new()
                    } else {
                        format!("; {} m and {} rad from the seated pose", dock["distance_m"], dock["heading_error_rad"])
                    };
                    (now == wanted, format!("{name} is {now} at the end{place}"))
                }
                None => (false, "this session models no dock contacts or charger (its description places no charging contacts of its own)".into()),
            }
        }
        _ => {
            let wanted: Vec<&str> = a["phase_order"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(Value::as_str)
                .collect();
            let seen: Vec<&str> = record.phases.iter().map(|p| p.1.as_str()).collect();
            let mut next = 0;
            for name in &seen {
                if wanted.get(next) == Some(name) {
                    next += 1;
                }
            }
            result.insert("actual".into(), json!(seen));
            let text = if seen.is_empty() {
                "no @phase line was printed".into()
            } else {
                format!("phases in order: {}", seen.join(", "))
            };
            (next == wanted.len(), text)
        }
    })
}

/// Check every assertion against a run and its metrics.
pub fn assertions(
    record: &Record,
    metrics: &Value,
    asserts: &[Value],
) -> Answer<(bool, Vec<Value>)> {
    validate(asserts)?;
    let mut all = true;
    let mut results = Vec::new();
    for a in asserts {
        let mut result = a.as_object().cloned().unwrap_or_default();
        let (pass, seen) = evaluate(record, metrics, a, &mut result)?;
        all &= pass;
        result.insert("pass".into(), json!(pass));
        result.insert("seen".into(), json!(seen));
        results.push(Value::Object(result));
    }
    Ok((all, results))
}
