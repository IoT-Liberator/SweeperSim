// SPDX-License-Identifier: Apache-2.0
//! Options of `sweepersim run`, from the command line and an optional TOML or
//! JSON file. The file uses the same names as the flags, grouped:
//!
//! ```toml
//! robot = "roborock_s50"
//! seed = 7
//! [scene]
//! file = "scenes/room.json"
//! start = [0.8, 1.2, 0.0]          # optional, x y yaw; default: the scene's
//! # magnetic_field_ut = [20, 0, -44]  # optional override for the emulated AP
//! [processors.mcu]
//! native = "libnative_firmware_example.dylib"   # or vendor = / custom = IMAGE
//! [processors.ap]
//! native = "libnative_firmware_example.dylib"   # or vendor = / custom = ROOT, kernel = IMAGE
//! [run]
//! for = "600s"
//! pace = "max"                     # realtime, max or a factor such as 2
//! sync = "parallel"                # emulated only
//! press_start_at = "1s"
//! trace = false
//! wall_limit = "10m"
//! [host]
//! unicorn_library = "..."
//! shim_dir = "..."
//! unicorn_worker = "..."           # optional; default: beside sweepersim
//! # emulated only: guest code per AP slice, x the original model's; default 4
//! # ap_speed = 1                   # or [processors.ap] speed = 1 (original timebase)
//! # map_saving = true              # emulated only: the phone app's "Map saving"; default off
//! [output]
//! events = "run.ndjson"            # "-" for stdout
//! legacy_text = "run.log"
//! ```
//!
//! Relative paths in a file are relative to the file. Flags override it.

use s50_runtime::host::{LinkConfig, LinkFaultKind, LinkFaultRule, RecordInputs};
use s50_runtime::session::*;
use std::{
    collections::BTreeMap,
    num::NonZeroU64,
    path::{Path, PathBuf},
    time::Duration,
};

#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    Text(String),
    Number(f64),
    Bool(bool),
    List(Vec<Value>),
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Origin {
    #[default]
    Vendor,
    Custom,
}

#[derive(Clone, Debug, Default)]
pub struct RunSpec {
    pub robot: Option<String>,
    /// `--link`; faults of `--link-fault` are joined to it.
    pub link: Option<LinkConfig>,
    pub link_faults: Vec<LinkFaultRule>,
    pub record_inputs: Option<PathBuf>,
    pub record_from_ms: u64,
    pub record_to_ms: Option<u64>,
    pub record_max_mb: Option<u64>,
    pub strict: bool,
    pub storage: Option<PathBuf>,
    pub seed: u64,
    pub scene: Option<PathBuf>,
    pub start: Option<[f64; 3]>,
    pub magnetic_field_ut: Option<s50_runtime::host::MagneticField>,
    pub mcu_node: Option<PathBuf>,
    pub ap_node: Option<PathBuf>,
    pub mcu_library: Option<PathBuf>,
    pub navigation_library: Option<PathBuf>,
    pub root: Option<(PathBuf, Origin)>,
    pub linux_image: Option<PathBuf>,
    pub firmware: Option<(PathBuf, Origin)>,
    pub unicorn_library: Option<PathBuf>,
    pub shim_dir: Option<PathBuf>,
    pub unicorn_worker: Option<PathBuf>,
    pub ap_speed: s50_runtime::host::ApSpeed,
    pub map_saving: bool,
    pub serial: bool,
    pub pace: Option<Pace>,
    pub duration: Option<VirtualDuration>,
    pub press_start_at: Option<VirtualTime>,
    pub press_hold: Option<VirtualDuration>,
    pub trace: bool,
    pub output: Option<PathBuf>,
    pub legacy_text: Option<PathBuf>,
    pub wall_limit: Option<Duration>,
    pub pause_at: Option<VirtualTime>,
    pub pause_hold: Option<Duration>,
    pub sample_interval: Option<VirtualDuration>,
    pub max_trace_bytes: Option<u64>,
}

impl RunSpec {
    /// The link asked for, with the faults declared beside it.
    pub fn link_config(&self) -> Result<Option<LinkConfig>, String> {
        match (&self.link, self.link_faults.is_empty()) {
            (None, true) => Ok(None),
            (None, false) => Err("--link-fault needs --link".into()),
            (Some(link), _) => {
                let mut link = link.clone();
                link.faults.extend_from_slice(&self.link_faults);
                Ok(Some(link))
            }
        }
    }

    pub fn recording(&self) -> Result<Option<RecordInputs>, String> {
        let bounded = self.record_from_ms != 0 || self.record_to_ms.is_some() || self.record_max_mb.is_some();
        let Some(path) = self.record_inputs.clone() else {
            return if bounded { Err("--record-from/-to/-max-mb need --record-inputs".into()) } else { Ok(None) };
        };
        if self.record_to_ms.is_some_and(|to| to <= self.record_from_ms) {
            return Err("--record-to must be after --record-from".into());
        }
        let max_bytes = self.record_max_mb.unwrap_or(256).clamp(1, 4096) << 20;
        Ok(Some(RecordInputs { path, from_ms: self.record_from_ms, to_ms: self.record_to_ms, max_bytes, slot: None }))
    }
}

/// `on`, or `baud=115200,latency=2ms,jitter=500us,seed=7`.
pub fn link_config(text: &str) -> Result<LinkConfig, String> {
    let mut link = LinkConfig::default();
    for item in text.split(',').map(str::trim).filter(|i| !i.is_empty() && *i != "on") {
        let (key, value) = item.split_once('=').ok_or_else(|| format!("{item}: expected key=value"))?;
        let number = || value.parse::<u64>().map_err(|_| format!("{item}: expected a whole number"));
        match key {
            "baud" => link.baud = u32::try_from(number()?).map_err(|_| format!("{item}: out of range"))?,
            "latency" => link.latency_us = duration_ns(value)? / 1000,
            "jitter" => link.jitter_us = duration_ns(value)? / 1000,
            "seed" => link.seed = number()?,
            _ => return Err(format!("{key}: link settings are baud, latency, jitter and seed")),
        }
    }
    link.check()?;
    Ok(link)
}

/// `KIND[,dir=ap_to_mcu|mcu_to_ap][,p=0.1][,from=1s][,to=2s][,delay=5ms]`
pub fn link_fault(text: &str) -> Result<LinkFaultRule, String> {
    let mut items = text.split(',').map(str::trim);
    let kind = items.next().unwrap_or("");
    let kind = LinkFaultKind::parse(kind)
        .ok_or_else(|| format!("{kind}: link faults are drop, duplicate, reorder, corrupt, delay, silence"))?;
    let mut rule = LinkFaultRule::new(kind);
    for item in items {
        let (key, value) = item.split_once('=').ok_or_else(|| format!("{item}: expected key=value"))?;
        match key {
            "dir" => {
                rule.direction = Some(match value {
                    "ap_to_mcu" => 0,
                    "mcu_to_ap" => 1,
                    _ => return Err(format!("{item}: ap_to_mcu or mcu_to_ap")),
                })
            }
            "p" => rule.probability = value.parse().map_err(|_| format!("{item}: expected 0..1"))?,
            "from" => rule.from_ms = duration_ns(value)? / 1_000_000,
            "to" => rule.to_ms = Some(duration_ns(value)? / 1_000_000),
            "delay" => rule.delay_ms = duration_ns(value)? as f64 / 1e6,
            _ => return Err(format!("{key}: fault settings are dir, p, from, to and delay")),
        }
    }
    LinkConfig { faults: vec![rule], ..LinkConfig::default() }.check()?;
    Ok(rule)
}

/// `600s`, `250ms`, `12us`, `100ns`, `10m`, `1h`, or `0`.
pub fn duration_ns(text: &str) -> Result<u64, String> {
    let text = text.trim();
    if text == "0" {
        return Ok(0);
    }
    let split = text.find(|c: char| c.is_ascii_alphabetic()).ok_or_else(|| format!("{text}: a duration needs a unit (ns, us, ms, s, m, h)"))?;
    let (number, unit) = text.split_at(split);
    let value: f64 = number.trim().parse().map_err(|_| format!("{text}: not a duration"))?;
    let scale = match unit {
        "ns" => 1.0,
        "us" => 1e3,
        "ms" => 1e6,
        "s" => 1e9,
        "m" | "min" => 60e9,
        "h" => 3600e9,
        _ => return Err(format!("{text}: unknown unit {unit}")),
    };
    let ns = value * scale;
    if !(ns.is_finite() && ns >= 0.0 && ns <= u64::MAX as f64) {
        return Err(format!("{text}: out of range"));
    }
    Ok(ns.round() as u64)
}

pub fn pace(text: &str) -> Result<Pace, String> {
    match text {
        "realtime" | "1x" => Ok(Pace::RealTime),
        "max" | "maximum" => Ok(Pace::Maximum),
        _ => {
            let factor: f64 = text.trim_end_matches('x').parse().map_err(|_| format!("--pace realtime|max|FACTOR, not {text}"))?;
            let thousandths = (factor * 1000.0).round();
            if !(factor.is_finite() && thousandths >= 1.0 && thousandths < 1e15) {
                return Err(format!("pace factor {text} out of range"));
            }
            Ok(Pace::Factor(NonZeroU64::new(thousandths as u64).unwrap()))
        }
    }
}

fn triple(text: &str) -> Result<[f64; 3], String> {
    let parts: Vec<f64> = text.split(',').map(|p| p.trim().parse::<f64>()).collect::<Result<_, _>>().map_err(|_| format!("{text}: expected X,Y,YAW"))?;
    match parts[..] {
        [x, y, yaw] if parts.iter().all(|v| v.is_finite()) => Ok([x, y, yaw]),
        _ => Err(format!("{text}: expected X,Y,YAW")),
    }
}

/// Apply one setting by its flag name (without dashes, `-` or `_`).
fn set(spec: &mut RunSpec, name: &str, value: Value, base: &Path) -> Result<(), String> {
    let text = |value: &Value| match value {
        Value::Text(text) => Ok(text.clone()),
        Value::Number(n) => Ok(n.to_string()),
        Value::Bool(b) => Ok(b.to_string()),
        Value::List(_) => Err(format!("{name}: expected a single value")),
    };
    let path = |value: &Value| -> Result<PathBuf, String> {
        let path = PathBuf::from(text(value)?);
        Ok(if path.is_relative() { base.join(path) } else { path })
    };
    let flag = |value: &Value| match value {
        Value::Bool(b) => Ok(*b),
        Value::Text(t) if t == "true" => Ok(true),
        Value::Text(t) if t == "false" => Ok(false),
        _ => Err(format!("{name}: expected true or false")),
    };
    let time = |value: &Value| -> Result<u64, String> { duration_ns(&text(value)?) };
    let name = name.replace('-', "_");
    match name.as_str() {
        "robot" => spec.robot = Some(text(&value)?),
        "strict" => spec.strict = flag(&value)?,
        "storage" => spec.storage = Some(path(&value)?),
        "link" => spec.link = Some(link_config(&text(&value)?)?),
        "link_fault" => spec.link_faults.push(link_fault(&text(&value)?)?),
        "record_inputs" => spec.record_inputs = Some(path(&value)?),
        "record_from" => spec.record_from_ms = time(&value)? / 1_000_000,
        "record_to" => spec.record_to_ms = Some(time(&value)? / 1_000_000),
        "record_max_mb" => {
            spec.record_max_mb = Some(text(&value)?.parse().map_err(|_| "record_max_mb: expected megabytes")?)
        }
        "seed" => spec.seed = text(&value)?.parse().map_err(|_| "seed: expected an unsigned integer")?,
        "scene" | "scene.file" => spec.scene = Some(path(&value)?),
        "magnetic_field_ut" | "scene.magnetic_field_ut" => {
            let xyz = match value {
                Value::List(items) => match items[..] {
                    [Value::Number(x), Value::Number(y), Value::Number(z)] => format!("{x},{y},{z}"),
                    _ => return Err("magnetic_field_ut expects [x, y, z]".into()),
                },
                other => text(&other)?,
            };
            spec.magnetic_field_ut = Some(xyz.parse()?);
        }
        "start" | "scene.start" => {
            spec.start = Some(match value {
                Value::List(items) => match items[..] {
                    [Value::Number(x), Value::Number(y), Value::Number(yaw)] => [x, y, yaw],
                    _ => return Err("start: expected [x, y, yaw]".into()),
                },
                other => triple(&text(&other)?)?,
            })
        }
        "mcu_node" | "processors.mcu.node" => spec.mcu_node = Some(path(&value)?),
        "ap_node" | "processors.ap.node" => spec.ap_node = Some(path(&value)?),
        "mcu_library" | "processors.mcu.native" => spec.mcu_library = Some(path(&value)?),
        "navigation_library" | "processors.ap.native" => spec.navigation_library = Some(path(&value)?),
        "root" | "processors.ap.vendor" => spec.root = Some((path(&value)?, Origin::Vendor)),
        "processors.ap.custom" => spec.root = Some((path(&value)?, Origin::Custom)),
        "linux_image" | "processors.ap.kernel" => spec.linux_image = Some(path(&value)?),
        "firmware" | "processors.mcu.vendor" => spec.firmware = Some((path(&value)?, Origin::Vendor)),
        "custom_firmware" | "processors.mcu.custom" => spec.firmware = Some((path(&value)?, Origin::Custom)),
        "unicorn_library" | "host.unicorn_library" => spec.unicorn_library = Some(path(&value)?),
        "shim_dir" | "host.shim_dir" => spec.shim_dir = Some(path(&value)?),
        "unicorn_worker" | "host.unicorn_worker" => spec.unicorn_worker = Some(path(&value)?),
        "ap_speed" | "processors.ap.speed" => spec.ap_speed = s50_runtime::host::ApSpeed::parse(&text(&value)?)?,
        "map_saving" | "processors.ap.map_saving" => spec.map_saving = flag(&value)?,
        "sync" | "run.sync" => {
            spec.serial = match text(&value)?.as_str() {
                "serial" => true,
                "parallel" => false,
                other => return Err(format!("sync serial|parallel, not {other}")),
            }
        }
        "pace" | "run.pace" => spec.pace = Some(pace(&text(&value)?)?),
        "for" | "duration" | "run.for" | "run.duration" => spec.duration = Some(VirtualDuration(time(&value)?)),
        "press_start_at" | "run.press_start_at" => spec.press_start_at = Some(VirtualTime(time(&value)?)),
        "press_hold" | "run.press_hold" => spec.press_hold = Some(VirtualDuration(time(&value)?)),
        "trace" | "run.trace" => spec.trace = flag(&value)?,
        "output" | "output.events" => {
            let target = text(&value)?;
            spec.output = Some(if target == "-" { PathBuf::from("-") } else { path(&value)? });
        }
        "legacy_text" | "output.legacy_text" => spec.legacy_text = Some(path(&value)?),
        "wall_limit" | "run.wall_limit" => spec.wall_limit = Some(Duration::from_nanos(time(&value)?)),
        "pause_at" | "run.pause_at" => spec.pause_at = Some(VirtualTime(time(&value)?)),
        "pause_hold" | "run.pause_hold" => spec.pause_hold = Some(Duration::from_nanos(time(&value)?)),
        "sample_interval" | "run.sample_interval" => spec.sample_interval = Some(VirtualDuration(time(&value)?)),
        "max_trace_bytes" | "run.max_trace_bytes" => {
            spec.max_trace_bytes = Some(text(&value)?.parse().map_err(|_| "max_trace_bytes: expected bytes")?)
        }
        _ => return Err(format!("unknown setting {name}")),
    }
    Ok(())
}

const SWITCHES: [&str; 3] = ["trace", "map-saving", "strict"];

/// Parse `sweepersim run` arguments.
pub fn parse(args: &[String]) -> Result<RunSpec, String> {
    let mut spec = RunSpec::default();
    let mut flags = Vec::new();
    let mut i = 0;
    while i < args.len() {
        let arg = &args[i];
        let name = arg.strip_prefix("--").ok_or_else(|| format!("unexpected argument {arg}"))?;
        let (name, inline) = match name.split_once('=') {
            Some((name, value)) => (name, Some(value.to_string())),
            None => (name, None),
        };
        if name == "config" {
            let file = inline.or_else(|| args.get(i + 1).cloned()).ok_or("--config FILE")?;
            if !arg.contains('=') {
                i += 1;
            }
            for (key, value) in read_file(Path::new(&file))? {
                let base = Path::new(&file).parent().map(Path::to_path_buf).unwrap_or_default();
                set(&mut spec, &key, value, &base).map_err(|e| format!("{file}: {e}"))?;
            }
        } else if SWITCHES.contains(&name) && inline.is_none() {
            flags.push((name.to_string(), Value::Bool(true)));
        } else {
            let value = match inline {
                Some(value) => value,
                None => {
                    i += 1;
                    args.get(i).cloned().ok_or_else(|| format!("--{name} needs a value"))?
                }
            };
            flags.push((name.to_string(), Value::Text(value)));
        }
        i += 1;
    }
    // Flags win over the file wherever they appear.
    for (name, value) in flags {
        set(&mut spec, &name, value, Path::new("")).map_err(|e| format!("--{e}"))?;
    }
    Ok(spec)
}

fn read_file(path: &Path) -> Result<Vec<(String, Value)>, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let parsed = if text.trim_start().starts_with('{') { json(&text) } else { toml(&text) };
    parsed.map_err(|e| format!("{}: {e}", path.display()))
}

/// The subset of TOML the run file needs: tables, `key = value` with
/// strings, numbers, booleans and one-line arrays, and comments.
pub fn toml(text: &str) -> Result<Vec<(String, Value)>, String> {
    let mut out = Vec::new();
    let mut table = String::new();
    for (number, raw) in text.lines().enumerate() {
        let line = strip_comment(raw).trim().to_string();
        let at = |e: String| format!("line {}: {e}", number + 1);
        if line.is_empty() {
            continue;
        }
        if let Some(name) = line.strip_prefix('[') {
            let name = name.strip_suffix(']').ok_or_else(|| at("unclosed table header".into()))?.trim();
            if name.is_empty() || !name.split('.').all(bare) {
                return Err(at(format!("invalid table name {name}")));
            }
            table = name.to_string();
            continue;
        }
        let (key, value) = line.split_once('=').ok_or_else(|| at("expected key = value".into()))?;
        let key = key.trim();
        if !key.split('.').all(bare) {
            return Err(at(format!("invalid key {key}")));
        }
        let mut chars = value.trim().chars().peekable();
        let value = toml_value(&mut chars).map_err(at)?;
        if chars.any(|c| !c.is_whitespace()) {
            return Err(at("trailing text after the value".into()));
        }
        out.push((if table.is_empty() { key.to_string() } else { format!("{table}.{key}") }, value));
    }
    Ok(out)
}

fn bare(key: &str) -> bool {
    !key.is_empty() && key.chars().all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
}

fn strip_comment(line: &str) -> &str {
    let mut quoted = false;
    let mut escaped = false;
    for (i, c) in line.char_indices() {
        match c {
            '\\' if quoted => escaped = !escaped,
            '"' if !escaped => quoted = !quoted,
            '#' if !quoted => return &line[..i],
            _ => escaped = false,
        }
    }
    line
}

type Chars<'a> = std::iter::Peekable<std::str::Chars<'a>>;

fn skip_space(chars: &mut Chars) {
    while chars.peek().is_some_and(|c| c.is_whitespace()) {
        chars.next();
    }
}

fn quoted_string(chars: &mut Chars) -> Result<String, String> {
    let mut out = String::new();
    loop {
        match chars.next().ok_or("unterminated string")? {
            '"' => return Ok(out),
            '\\' => match chars.next().ok_or("unterminated string")? {
                'n' => out.push('\n'),
                't' => out.push('\t'),
                'r' => out.push('\r'),
                '"' => out.push('"'),
                '\\' => out.push('\\'),
                '/' => out.push('/'),
                'u' => {
                    let code: String = (0..4).filter_map(|_| chars.next()).collect();
                    let value = u32::from_str_radix(&code, 16).map_err(|_| "invalid \\u escape")?;
                    out.push(char::from_u32(value).ok_or("invalid \\u escape")?);
                }
                other => return Err(format!("unknown escape \\{other}")),
            },
            c => out.push(c),
        }
    }
}

fn scalar(chars: &mut Chars) -> Result<Value, String> {
    let mut word = String::new();
    while let Some(&c) = chars.peek() {
        if c.is_ascii_alphanumeric() || matches!(c, '.' | '-' | '+' | '_') {
            word.push(c);
            chars.next();
        } else {
            break;
        }
    }
    match word.as_str() {
        "true" => Ok(Value::Bool(true)),
        "false" => Ok(Value::Bool(false)),
        _ => word.replace('_', "").parse().map(Value::Number).map_err(|_| format!("invalid value {word}")),
    }
}

fn toml_value(chars: &mut Chars) -> Result<Value, String> {
    skip_space(chars);
    match chars.peek() {
        Some('"') => {
            chars.next();
            quoted_string(chars).map(Value::Text)
        }
        Some('[') => {
            chars.next();
            let mut items = Vec::new();
            loop {
                skip_space(chars);
                if chars.peek() == Some(&']') {
                    chars.next();
                    return Ok(Value::List(items));
                }
                items.push(toml_value(chars)?);
                skip_space(chars);
                match chars.next() {
                    Some(',') => {}
                    Some(']') => return Ok(Value::List(items)),
                    _ => return Err("expected , or ] in array".into()),
                }
            }
        }
        Some(_) => scalar(chars),
        None => Err("missing value".into()),
    }
}

/// A JSON object, flattened to dotted keys like the TOML tables.
pub fn json(text: &str) -> Result<Vec<(String, Value)>, String> {
    let mut chars = text.chars().peekable();
    let mut out = Vec::new();
    skip_space(&mut chars);
    if chars.next() != Some('{') {
        return Err("expected a JSON object".into());
    }
    json_object(&mut chars, "", &mut out)?;
    skip_space(&mut chars);
    if chars.next().is_some() {
        return Err("trailing text after the JSON object".into());
    }
    Ok(out)
}

fn json_object(chars: &mut Chars, prefix: &str, out: &mut Vec<(String, Value)>) -> Result<(), String> {
    let mut seen = BTreeMap::new();
    loop {
        skip_space(chars);
        match chars.next() {
            Some('}') if seen.is_empty() => return Ok(()),
            Some('"') => {}
            _ => return Err("expected a member name".into()),
        }
        let name = quoted_string(chars)?;
        let key = if prefix.is_empty() { name } else { format!("{prefix}.{name}") };
        if seen.insert(key.clone(), ()).is_some() {
            return Err(format!("duplicate member {key}"));
        }
        skip_space(chars);
        if chars.next() != Some(':') {
            return Err("expected :".into());
        }
        skip_space(chars);
        if chars.peek() == Some(&'{') {
            chars.next();
            json_object(chars, &key, out)?;
        } else {
            out.push((key, json_value(chars)?));
        }
        skip_space(chars);
        match chars.next() {
            Some(',') => {}
            Some('}') => return Ok(()),
            _ => return Err("expected , or }".into()),
        }
    }
}

fn json_value(chars: &mut Chars) -> Result<Value, String> {
    skip_space(chars);
    match chars.peek() {
        Some('"') => {
            chars.next();
            quoted_string(chars).map(Value::Text)
        }
        Some('[') => {
            chars.next();
            let mut items = Vec::new();
            loop {
                skip_space(chars);
                if chars.peek() == Some(&']') && items.is_empty() {
                    chars.next();
                    return Ok(Value::List(items));
                }
                items.push(json_value(chars)?);
                skip_space(chars);
                match chars.next() {
                    Some(',') => {}
                    Some(']') => return Ok(Value::List(items)),
                    _ => return Err("expected , or ] in array".into()),
                }
            }
        }
        Some('{') => Err("objects are only allowed as tables".into()),
        Some(_) => scalar(chars),
        None => Err("missing value".into()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn durations_and_paces() {
        assert_eq!(duration_ns("600s"), Ok(600_000_000_000));
        assert_eq!(duration_ns("250ms"), Ok(250_000_000));
        assert_eq!(duration_ns("1.5s"), Ok(1_500_000_000));
        assert_eq!(duration_ns("10m"), Ok(600_000_000_000));
        assert_eq!(duration_ns("0"), Ok(0));
        assert!(duration_ns("60").is_err());
        assert!(duration_ns("-1s").is_err());
        assert!(duration_ns("3 parsecs").is_err());
        assert_eq!(pace("max"), Ok(Pace::Maximum));
        assert_eq!(pace("realtime"), Ok(Pace::RealTime));
        assert_eq!(pace("2.5x"), Ok(Pace::Factor(NonZeroU64::new(2500).unwrap())));
        assert!(pace("0").is_err());
    }

    #[test]
    fn magnetic_field_option_overrides_config_and_rejects_nonfinite_components() {
        let mut spec = RunSpec::default();
        let values = [20., 0., -44.].map(Value::Number);
        set(&mut spec, "scene.magnetic_field_ut", Value::List(values.into()), Path::new("")).unwrap();
        assert_eq!(spec.magnetic_field_ut.unwrap().to_string(), "20,0,-44");
        set(&mut spec, "magnetic-field-ut", Value::Text("10,-3,1".into()), Path::new("")).unwrap();
        assert_eq!(spec.magnetic_field_ut.unwrap().to_string(), "10,-3,1");
        assert_eq!(parse(&["--magnetic-field-ut=10,-3,1".into()]).unwrap().magnetic_field_ut, spec.magnetic_field_ut);
        for bad in ["0,1", "0,NaN,0", "1,2,3,4"] {
            assert!(parse(&["--magnetic-field-ut".into(), bad.into()]).is_err());
        }
    }

    #[test]
    fn map_saving_is_off_unless_asked_for() {
        assert!(!parse(&[]).unwrap().map_saving);
        assert!(parse(&["--map-saving".to_string()]).unwrap().map_saving);
        assert!(!parse(&["--map-saving=false".to_string()]).unwrap().map_saving);
    }

    #[test]
    fn the_ap_speed_comes_from_the_flag_or_the_file() {
        let flag = parse(&["--ap-speed".to_string(), "2.5".to_string()]).unwrap();
        assert_eq!(flag.ap_speed.to_string(), "2.5");
        assert!(parse(&[]).unwrap().ap_speed.is_default());
        assert_eq!(parse(&[]).unwrap().ap_speed.to_string(), "4");
        assert!(!parse(&["--ap-speed".to_string(), "1".to_string()]).unwrap().ap_speed.is_default());
        assert!(parse(&["--ap-speed".to_string(), "0".to_string()]).is_err());
        let dir = std::env::temp_dir().join(format!("sweepersim-ap-speed-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("speed.toml");
        std::fs::write(&file, "[processors.ap]\nspeed = 2\n").unwrap();
        let from_file = parse(&["--config".to_string(), file.display().to_string()]).unwrap();
        assert_eq!(from_file.ap_speed.slice_bytes(), 800_000);
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn toml_and_json_files_flatten_to_the_same_settings() {
        let toml_text = r#"
            robot = "roborock_s50"   # the model
            seed = 7
            [scene]
            file = "scenes/room.json"
            start = [0.8, 1.2, 0.0]
            [processors.mcu]
            native = "lib # not a comment.dylib"
            [run]
            for = "600s"
            trace = true
        "#;
        let json_text = r#"{"robot": "roborock_s50", "seed": 7,
            "scene": {"file": "scenes/room.json", "start": [0.8, 1.2, 0.0]},
            "processors": {"mcu": {"native": "lib # not a comment.dylib"}},
            "run": {"for": "600s", "trace": true}}"#;
        let a = toml(toml_text).unwrap();
        assert_eq!(a, json(json_text).unwrap());
        assert_eq!(a[4], ("processors.mcu.native".into(), Value::Text("lib # not a comment.dylib".into())));
        let mut spec = RunSpec::default();
        for (key, value) in a {
            set(&mut spec, &key, value, Path::new("/cfg")).unwrap();
        }
        assert_eq!(spec.scene, Some(PathBuf::from("/cfg/scenes/room.json")));
        assert_eq!(spec.start, Some([0.8, 1.2, 0.0]));
        assert_eq!(spec.duration, Some(VirtualDuration(600_000_000_000)));
        assert!(spec.trace);
        assert!(toml("[run\nx = 1").is_err());
        assert!(toml("key = ").is_err());
        assert!(json(r#"{"a": 1, "a": 2}"#).is_err());
    }

    #[test]
    fn flags_override_the_file_and_reject_unknown_names() {
        let args: Vec<String> = ["--pace", "realtime", "--trace", "--for=60s", "--start", "1,2,0.5"]
            .iter()
            .map(|s| s.to_string())
            .collect();
        let spec = parse(&args).unwrap();
        assert_eq!(spec.pace, Some(Pace::RealTime));
        assert!(spec.trace);
        assert_eq!(spec.duration, Some(VirtualDuration(60_000_000_000)));
        assert_eq!(spec.start, Some([1.0, 2.0, 0.5]));
        assert!(parse(&["--warp".to_string(), "9".to_string()]).is_err());
        assert!(parse(&["--for".to_string()]).is_err());
    }
}
