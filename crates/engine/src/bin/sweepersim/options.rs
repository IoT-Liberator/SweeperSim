// SPDX-License-Identifier: Apache-2.0
//! Options of `sweepersim run`, from the command line and an optional TOML or
//! JSON file. The file uses the same names as the flags, grouped:
//!
//! ```toml
//! robot = "roborock_s50"
//! seed = 7
//! [scene]
//! file = "scenes/bathroom/bathroom.json"
//! start = [0.8, 1.2, 0.0]          # optional, x y yaw; default: the scene's
//! # magnetic_field_ut = [20, 0, -44]  # optional override for the emulated AP
//! [processors.all]                       # the whole robot
//! library = "libminimal_universal.dylib"
//! # or one table for each processor, [processors.ap] and [processors.mcu]:
//! # library = FILE, registers = FILE, vendor = / custom = IMAGE or ROOT, kernel = IMAGE
//! # [processors.ap]
//! # speed = 1                        # emulated only: guest code per AP slice, x
//! #                                  # the original model's; default 4
//! # map_saving = true                # emulated only: the phone app's "Map saving"; default off
//! # cpu = "emulate"                  # a 64-bit ARM processor: auto, emulate or virtualize
//! [run]
//! for = "600s"
//! pace = "max"                     # realtime, max or a factor such as 2
//! sync = "parallel"                # emulated only
//! press_start_at = "1s"
//! commands = ["2m clean"]          # as --command-at, one for each
//! trace = false
//! wall_limit = "10m"
//! [host]
//! unicorn_library = "..."
//! shim_dir = "..."
//! unicorn_worker = "..."           # optional; default: beside sweepersim
//! [output]
//! events = "run.ndjson"            # "-" for stdout
//! ```
//!
//! Relative paths in a file are relative to the file. Flags override it.

use std::{
    collections::BTreeMap,
    num::NonZeroU64,
    path::{Path, PathBuf},
    time::Duration,
};
use sweepersim_engine::host::{LinkConfig, LinkFaultKind, LinkFaultRule, RecordInputs};
use sweepersim_engine::session::*;
use sweepersim_error::{Context, Error};

/// The one time at which an emulated board that boots Linux takes a
/// Start/Clean press asked for before the start (`--press-start-at`).
pub const START_PRESS_AT: VirtualTime = VirtualTime(120_000_000_000);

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

/// What `--processor` puts in a slot.
#[derive(Clone, Debug)]
pub struct Filled {
    /// A register library, else a firmware library.
    pub registers: bool,
    pub file: PathBuf,
}

fn fill(spec: &mut RunSpec, slot: &str, filled: Filled) -> Result<(), Error> {
    match spec.processors.insert(slot.into(), filled) {
        None => Ok(()),
        Some(_) => Err(Error::refused(format!("processor {slot} is given twice"))),
    }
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
    pub storage: Option<PathBuf>,
    pub seed: u64,
    pub scene: Option<PathBuf>,
    pub start: Option<[f64; 3]>,
    pub magnetic_field_ut: Option<sweepersim_engine::host::MagneticField>,
    /// `--processor`, by slot.
    pub processors: BTreeMap<String, Filled>,
    pub root: Option<(PathBuf, Origin)>,
    pub linux_image: Option<PathBuf>,
    /// With `linux_image`: its device tree and, optionally, its RAM disk, for
    /// a chip that boots them directly.
    pub device_tree: Option<PathBuf>,
    pub initrd: Option<PathBuf>,
    pub flash: Option<(PathBuf, Origin)>,
    pub firmware: Option<(PathBuf, Origin)>,
    pub unicorn_library: Option<PathBuf>,
    pub shim_dir: Option<PathBuf>,
    pub unicorn_worker: Option<PathBuf>,
    /// `--cpu`.
    pub cpu: sweepersim_engine::host::CpuChoice,
    pub ap_speed: sweepersim_engine::host::ApSpeed,
    pub map_saving: bool,
    /// The file of the Linux chip's ID; the ID itself is never an argument.
    pub chip_id_file: Option<PathBuf>,
    /// Leave the MCU alone's link to what `--send` puts there.
    pub no_stand_in: bool,
    pub serial: bool,
    pub pace: Option<Pace>,
    pub duration: Option<VirtualDuration>,
    pub press_start_at: Option<VirtualTime>,
    pub press_hold: Option<VirtualDuration>,
    /// `--command-at`, in the order given.
    pub commands: Vec<TimedCommand>,
    pub trace: bool,
    pub output: Option<PathBuf>,
    /// `--send`, in the order given.
    pub send: Vec<Sent>,
    /// Record the registers of the run's images when it ends.
    pub registers: bool,
    pub record_slam: Option<PathBuf>,
    pub wall_limit: Option<Duration>,
    pub pause_at: Option<VirtualTime>,
    pub pause_hold: Option<Duration>,
    pub sample_interval: Option<VirtualDuration>,
    pub max_trace_bytes: Option<u64>,
}

impl RunSpec {
    /// The link asked for, with the faults declared beside it.
    pub fn link_config(&self) -> Result<Option<LinkConfig>, Error> {
        match (&self.link, self.link_faults.is_empty()) {
            (None, true) => Ok(None),
            (None, false) => Err(Error::refused("--link-fault needs --link")),
            (Some(link), _) => {
                let mut link = link.clone();
                link.faults.extend_from_slice(&self.link_faults);
                Ok(Some(link))
            }
        }
    }

    pub fn recording(&self) -> Result<Option<RecordInputs>, Error> {
        let bounded =
            self.record_from_ms != 0 || self.record_to_ms.is_some() || self.record_max_mb.is_some();
        let Some(path) = self.record_inputs.clone() else {
            return if bounded {
                Err(Error::refused(
                    "--record-from/-to/-max-mb need --record-inputs",
                ))
            } else {
                Ok(None)
            };
        };
        if self
            .record_to_ms
            .is_some_and(|to| to <= self.record_from_ms)
        {
            return Err(Error::refused("--record-to must be after --record-from"));
        }
        let max_bytes = self.record_max_mb.unwrap_or(256).clamp(1, 4096) << 20;
        Ok(Some(RecordInputs {
            path,
            from_ms: self.record_from_ms,
            to_ms: self.record_to_ms,
            max_bytes,
            slot: None,
        }))
    }
}

/// A command of the phone app, given at a time.
#[derive(Clone, Debug, PartialEq)]
pub struct TimedCommand {
    pub at: VirtualTime,
    pub id: String,
}

/// `TIME ID`.
pub fn command(text: &str) -> Result<TimedCommand, Error> {
    let words: Vec<&str> = text.split_whitespace().collect();
    let [time, id] = words[..] else {
        return Err(Error::refused(format!(
            "{text}: expected TIME ID, such as 2m clean"
        )));
    };
    if let Some((name, _)) = id.split_once(':') {
        return Err(Error::refused(format!(
            "the command {name} takes no values"
        )));
    }
    Ok(TimedCommand {
        at: VirtualTime(duration_ns(time)?),
        id: id.into(),
    })
}

/// Bytes for a serial port of the robot.
#[derive(Clone, Debug, PartialEq)]
pub struct Sent {
    pub channel: String,
    pub bytes: Vec<u8>,
    /// When to send them; else as the run starts.
    pub at: Option<VirtualTime>,
}

/// `CHANNEL=HEX` or `CHANNEL=HEX@TIME`.
pub fn sent(text: &str) -> Result<Sent, Error> {
    let usage = || Error::refused(format!("{text}: expected CHANNEL=HEX or CHANNEL=HEX@TIME"));
    let (channel, rest) = text.split_once('=').ok_or_else(usage)?;
    let (hex, at) = match rest.split_once('@') {
        Some((hex, at)) => (hex, Some(VirtualTime(duration_ns(at)?))),
        None => (rest, None),
    };
    if channel.is_empty()
        || hex.is_empty()
        || hex.len() % 2 != 0
        || !hex.bytes().all(|b| b.is_ascii_hexdigit())
    {
        return Err(usage());
    }
    let bytes = (0..hex.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).expect("hex digits"))
        .collect();
    Ok(Sent {
        channel: channel.into(),
        bytes,
        at,
    })
}

/// `on`, or `baud=115200,latency=2ms,jitter=500us,seed=7`.
pub fn link_config(text: &str) -> Result<LinkConfig, Error> {
    let mut link = LinkConfig::default();
    for item in text
        .split(',')
        .map(str::trim)
        .filter(|i| !i.is_empty() && *i != "on")
    {
        let (key, value) = item
            .split_once('=')
            .ok_or_else(|| Error::refused(format!("{item}: expected key=value")))?;
        let number = || {
            value
                .parse::<u64>()
                .map_err(|_| Error::refused(format!("{item}: expected a whole number")))
        };
        match key {
            "baud" => {
                link.baud = u32::try_from(number()?)
                    .map_err(|_| Error::refused(format!("{item}: out of range")))?
            }
            "latency" => link.latency_us = duration_ns(value)? / 1000,
            "jitter" => link.jitter_us = duration_ns(value)? / 1000,
            "seed" => link.seed = number()?,
            _ => {
                return Err(Error::refused(format!(
                    "{key}: link settings are baud, latency, jitter and seed"
                )))
            }
        }
    }
    link.check()?;
    Ok(link)
}

/// `KIND[,dir=ap_to_mcu|mcu_to_ap][,p=0.1][,from=1s][,to=2s][,delay=5ms]`
pub fn link_fault(text: &str) -> Result<LinkFaultRule, Error> {
    let mut items = text.split(',').map(str::trim);
    let kind = items.next().unwrap_or("");
    let kind = LinkFaultKind::parse(kind).ok_or_else(|| {
        Error::refused(format!(
            "{kind}: link faults are drop, duplicate, reorder, corrupt, delay, silence"
        ))
    })?;
    let mut rule = LinkFaultRule::new(kind);
    for item in items {
        let (key, value) = item
            .split_once('=')
            .ok_or_else(|| Error::refused(format!("{item}: expected key=value")))?;
        match key {
            "dir" => {
                rule.direction = Some(match value {
                    "ap_to_mcu" => 0,
                    "mcu_to_ap" => 1,
                    _ => return Err(Error::refused(format!("{item}: ap_to_mcu or mcu_to_ap"))),
                })
            }
            "p" => {
                rule.probability = value
                    .parse()
                    .map_err(|_| Error::refused(format!("{item}: expected 0..1")))?
            }
            "from" => rule.from_ms = duration_ns(value)? / 1_000_000,
            "to" => rule.to_ms = Some(duration_ns(value)? / 1_000_000),
            "delay" => rule.delay_ms = duration_ns(value)? as f64 / 1e6,
            _ => {
                return Err(Error::refused(format!(
                    "{key}: fault settings are dir, p, from, to and delay"
                )))
            }
        }
    }
    LinkConfig {
        faults: vec![rule],
        ..LinkConfig::default()
    }
    .check()?;
    Ok(rule)
}

/// `600s`, `250ms`, `12us`, `100ns`, `10m`, `1h`, or `0`.
pub fn duration_ns(text: &str) -> Result<u64, Error> {
    let text = text.trim();
    if text == "0" {
        return Ok(0);
    }
    let split = text
        .find(|c: char| c.is_ascii_alphabetic())
        .ok_or_else(|| {
            Error::refused(format!(
                "{text}: a duration needs a unit (ns, us, ms, s, m, h)"
            ))
        })?;
    let (number, unit) = text.split_at(split);
    let value: f64 = number
        .trim()
        .parse()
        .map_err(|_| Error::refused(format!("{text}: not a duration")))?;
    let scale = match unit {
        "ns" => 1.0,
        "us" => 1e3,
        "ms" => 1e6,
        "s" => 1e9,
        "m" | "min" => 60e9,
        "h" => 3600e9,
        _ => return Err(Error::refused(format!("{text}: unknown unit {unit}"))),
    };
    let ns = value * scale;
    if !(ns.is_finite() && ns >= 0.0 && ns <= u64::MAX as f64) {
        return Err(Error::refused(format!("{text}: out of range")));
    }
    Ok(ns.round() as u64)
}

pub fn pace(text: &str) -> Result<Pace, Error> {
    match text {
        "realtime" | "1x" => Ok(Pace::RealTime),
        "max" | "maximum" => Ok(Pace::Maximum),
        _ => {
            let factor: f64 = text.trim_end_matches('x').parse().map_err(|_| {
                Error::refused(format!("expected realtime, max or a factor, not {text}"))
            })?;
            let thousandths = (factor * 1000.0).round();
            if !(factor.is_finite() && thousandths >= 1.0 && thousandths < 1e15) {
                return Err(Error::refused(format!("pace factor {text} out of range")));
            }
            Ok(Pace::Factor(NonZeroU64::new(thousandths as u64).unwrap()))
        }
    }
}

fn triple(text: &str) -> Result<[f64; 3], Error> {
    let parts: Vec<f64> = text
        .split(',')
        .map(|p| p.trim().parse::<f64>())
        .collect::<Result<_, _>>()
        .map_err(|_| Error::refused(format!("{text}: expected X,Y,YAW")))?;
    match parts[..] {
        [x, y, yaw] if parts.iter().all(|v| v.is_finite()) => Ok([x, y, yaw]),
        _ => Err(Error::refused(format!("{text}: expected X,Y,YAW"))),
    }
}

/// Apply one setting by its flag name (without dashes, `-` or `_`). `false`:
/// no setting has the name.
fn set(spec: &mut RunSpec, name: &str, value: Value, base: &Path) -> Result<bool, Error> {
    let text = |value: &Value| match value {
        Value::Text(text) => Ok(text.clone()),
        Value::Number(n) => Ok(n.to_string()),
        Value::Bool(b) => Ok(b.to_string()),
        Value::List(_) => Err(Error::refused("expected a single value")),
    };
    let path = |value: &Value| -> Result<PathBuf, Error> {
        let path = PathBuf::from(text(value)?);
        Ok(if path.is_relative() {
            base.join(path)
        } else {
            path
        })
    };
    let flag = |value: &Value| match value {
        Value::Bool(b) => Ok(*b),
        Value::Text(t) if t == "true" => Ok(true),
        Value::Text(t) if t == "false" => Ok(false),
        _ => Err(Error::refused("expected true or false")),
    };
    let time = |value: &Value| -> Result<u64, Error> { duration_ns(&text(value)?) };
    let name = name.replace('-', "_");
    match name.as_str() {
        "robot" => spec.robot = Some(text(&value)?),
        "storage" => spec.storage = Some(path(&value)?),
        "link" => spec.link = Some(link_config(&text(&value)?)?),
        "link_fault" => spec.link_faults.push(link_fault(&text(&value)?)?),
        "record_inputs" => spec.record_inputs = Some(path(&value)?),
        "record_from" => spec.record_from_ms = time(&value)? / 1_000_000,
        "record_to" => spec.record_to_ms = Some(time(&value)? / 1_000_000),
        "record_max_mb" => {
            spec.record_max_mb = Some(
                text(&value)?
                    .parse()
                    .map_err(|_| Error::refused("expected megabytes"))?,
            )
        }
        "seed" => {
            spec.seed = text(&value)?
                .parse()
                .map_err(|_| Error::refused("expected an unsigned integer"))?
        }
        "scene" | "scene.file" => spec.scene = Some(path(&value)?),
        "magnetic_field_ut" | "scene.magnetic_field_ut" => {
            let xyz = match value {
                Value::List(items) => match items[..] {
                    [Value::Number(x), Value::Number(y), Value::Number(z)] => {
                        format!("{x},{y},{z}")
                    }
                    _ => return Err(Error::refused("expected [x, y, z]")),
                },
                other => text(&other)?,
            };
            spec.magnetic_field_ut = Some(xyz.parse()?);
        }
        "start" | "scene.start" => {
            spec.start = Some(match value {
                Value::List(items) => match items[..] {
                    [Value::Number(x), Value::Number(y), Value::Number(yaw)] => [x, y, yaw],
                    _ => return Err(Error::refused("expected [x, y, yaw]")),
                },
                other => triple(&text(&other)?)?,
            })
        }
        "processor" => {
            let given = text(&value)?;
            let parts = given
                .split_once('=')
                .and_then(|(slot, what)| Some((slot, what.split_once(':')?)));
            let Some((slot, (kind @ ("library" | "registers"), file))) = parts else {
                return Err(Error::refused(format!(
                    "expected SLOT=library:FILE or SLOT=registers:FILE, not {given}"
                )));
            };
            let filled = Filled {
                registers: kind == "registers",
                file: path(&Value::Text(file.into()))?,
            };
            fill(spec, slot, filled)?;
        }
        "root" | "processors.ap.vendor" => spec.root = Some((path(&value)?, Origin::Vendor)),
        "processors.ap.custom" => spec.root = Some((path(&value)?, Origin::Custom)),
        "linux_image" | "processors.ap.kernel" => spec.linux_image = Some(path(&value)?),
        "device_tree" | "processors.ap.device_tree" => spec.device_tree = Some(path(&value)?),
        "initrd" | "processors.ap.initrd" => spec.initrd = Some(path(&value)?),
        "flash" | "processors.ap.flash" => spec.flash = Some((path(&value)?, Origin::Vendor)),
        "processors.ap.custom_flash" => spec.flash = Some((path(&value)?, Origin::Custom)),
        "firmware" | "processors.mcu.vendor" => {
            spec.firmware = Some((path(&value)?, Origin::Vendor))
        }
        "custom_firmware" | "processors.mcu.custom" => {
            spec.firmware = Some((path(&value)?, Origin::Custom))
        }
        "unicorn_library" | "host.unicorn_library" => spec.unicorn_library = Some(path(&value)?),
        "shim_dir" | "host.shim_dir" => spec.shim_dir = Some(path(&value)?),
        "unicorn_worker" | "host.unicorn_worker" => spec.unicorn_worker = Some(path(&value)?),
        "cpu" | "processors.ap.cpu" => spec.cpu = text(&value)?.parse()?,
        "ap_speed" | "processors.ap.speed" => {
            spec.ap_speed = sweepersim_engine::host::ApSpeed::parse(&text(&value)?)?
        }
        "map_saving" | "processors.ap.map_saving" => spec.map_saving = flag(&value)?,
        "chip_id_file" | "processors.ap.chip_id_file" => spec.chip_id_file = Some(path(&value)?),
        "no_stand_in" | "processors.mcu.no_stand_in" => spec.no_stand_in = flag(&value)?,
        "sync" | "run.sync" => {
            spec.serial = match text(&value)?.as_str() {
                "serial" => true,
                "parallel" => false,
                other => {
                    return Err(Error::refused(format!(
                        "expected serial or parallel, not {other}"
                    )))
                }
            }
        }
        "pace" | "run.pace" => spec.pace = Some(pace(&text(&value)?)?),
        "for" | "duration" | "run.for" | "run.duration" => {
            spec.duration = Some(VirtualDuration(time(&value)?))
        }
        "press_start_at" | "run.press_start_at" => {
            spec.press_start_at = Some(VirtualTime(time(&value)?))
        }
        "press_hold" | "run.press_hold" => spec.press_hold = Some(VirtualDuration(time(&value)?)),
        "command_at" => spec.commands.push(command(&text(&value)?)?),
        "commands" | "run.commands" => {
            let Value::List(items) = value else {
                return Err(Error::refused("expected a list"));
            };
            for item in items {
                spec.commands.push(command(&text(&item)?)?);
            }
        }
        "trace" | "run.trace" => spec.trace = flag(&value)?,
        "send" => spec.send.push(sent(&text(&value)?)?),
        "registers" | "run.registers" => spec.registers = flag(&value)?,
        "record_slam" | "output.record_slam" => spec.record_slam = Some(path(&value)?),
        "output" | "output.events" => {
            let target = text(&value)?;
            spec.output = Some(if target == "-" {
                PathBuf::from("-")
            } else {
                path(&value)?
            });
        }
        "wall_limit" | "run.wall_limit" => {
            spec.wall_limit = Some(Duration::from_nanos(time(&value)?))
        }
        "pause_at" | "run.pause_at" => spec.pause_at = Some(VirtualTime(time(&value)?)),
        "pause_hold" | "run.pause_hold" => {
            spec.pause_hold = Some(Duration::from_nanos(time(&value)?))
        }
        "sample_interval" | "run.sample_interval" => {
            spec.sample_interval = Some(VirtualDuration(time(&value)?))
        }
        "max_trace_bytes" | "run.max_trace_bytes" => {
            spec.max_trace_bytes = Some(
                text(&value)?
                    .parse()
                    .map_err(|_| Error::refused("expected bytes"))?,
            )
        }
        _ => {
            // [processors.SLOT] library = FILE, or registers = FILE
            let table = name
                .strip_prefix("processors.")
                .and_then(|rest| rest.rsplit_once('.'));
            let Some((slot, kind @ ("library" | "registers"))) = table else {
                return Ok(false);
            };
            fill(
                spec,
                slot,
                Filled {
                    registers: kind == "registers",
                    file: path(&value)?,
                },
            )?;
        }
    }
    Ok(true)
}

const SWITCHES: [&str; 4] = ["trace", "map-saving", "registers", "no-stand-in"];

/// The options the help of `run` lists, without their dashes.
fn listed() -> impl Iterator<Item = &'static str> {
    super::RUN_USAGE
        .split(|c: char| !(c.is_ascii_lowercase() || c == '-'))
        .filter_map(|word| word.strip_prefix("--"))
}

/// Letters to add, drop or change to turn `a` into `b`.
fn distance(a: &str, b: &str) -> usize {
    let mut row: Vec<usize> = (0..=b.len()).collect();
    for (i, x) in a.bytes().enumerate() {
        let mut diagonal = std::mem::replace(&mut row[0], i + 1);
        for (j, y) in b.bytes().enumerate() {
            let changed = diagonal + usize::from(x != y);
            diagonal = row[j + 1];
            row[j + 1] = changed.min(row[j] + 1).min(diagonal + 1);
        }
    }
    row[b.len()]
}

fn unknown(name: &str) -> String {
    let near = listed()
        .map(|o| (distance(name, o), o))
        .min()
        .filter(|(steps, _)| *steps <= 2);
    match near {
        Some((_, option)) => format!("unknown option --{name}; did you mean --{option}?"),
        None => format!("unknown option --{name}"),
    }
}

/// Parse `sweepersim run` arguments.
pub fn parse(args: &[String]) -> Result<RunSpec, Error> {
    let mut spec = RunSpec::default();
    let mut flags = Vec::new();
    let mut i = 0;
    while i < args.len() {
        let arg = &args[i];
        let name = arg
            .strip_prefix("--")
            .ok_or_else(|| Error::refused(format!("unexpected argument {arg}")))?;
        let (name, inline) = match name.split_once('=') {
            Some((name, value)) => (name, Some(value.to_string())),
            None => (name, None),
        };
        if name == "config" {
            let file = inline
                .or_else(|| args.get(i + 1).cloned())
                .ok_or_else(|| Error::refused("--config FILE"))?;
            if !arg.contains('=') {
                i += 1;
            }
            for (key, value) in read_file(Path::new(&file))? {
                let base = Path::new(&file)
                    .parent()
                    .map(Path::to_path_buf)
                    .unwrap_or_default();
                if !set(&mut spec, &key, value, &base).context(format!("{file}: {key}"))? {
                    let key = key.replace('-', "_");
                    return Err(Error::refused(format!("{file}: unknown setting {key}")));
                }
            }
        } else if name == "command-at" && inline.is_none() {
            // The one option of two words.
            let (Some(time), Some(id)) = (args.get(i + 1), args.get(i + 2)) else {
                return Err(Error::refused("--command-at TIME ID"));
            };
            flags.push((name.to_string(), Value::Text(format!("{time} {id}"))));
            i += 2;
        } else if SWITCHES.contains(&name) && inline.is_none() {
            flags.push((name.to_string(), Value::Bool(true)));
        } else {
            let value = match inline {
                Some(value) => value,
                None => {
                    let next = args.get(i + 1);
                    if !listed().any(|o| o == name)
                        && next.is_none_or(|next| next.starts_with("--"))
                    {
                        return Err(Error::refused(unknown(name)));
                    }
                    i += 1;
                    next.cloned()
                        .ok_or_else(|| Error::refused(format!("--{name} needs a value")))?
                }
            };
            flags.push((name.to_string(), Value::Text(value)));
        }
        i += 1;
    }
    // Flags win over the file wherever they appear.
    for (name, value) in flags {
        if !set(&mut spec, &name, value, Path::new(""))
            .map_err(|e| Error::refused(format!("--{name}: {e}")))?
        {
            return Err(Error::refused(unknown(&name)));
        }
    }
    Ok(spec)
}

fn read_file(path: &Path) -> Result<Vec<(String, Value)>, Error> {
    let text = std::fs::read_to_string(path).context(path.display())?;
    let parsed = if text.trim_start().starts_with('{') {
        json(&text)
    } else {
        toml(&text)
    };
    parsed.context(path.display())
}

/// The subset of TOML the run file needs: tables, `key = value` with
/// strings, numbers, booleans and one-line arrays, and comments.
pub fn toml(text: &str) -> Result<Vec<(String, Value)>, Error> {
    let mut out = Vec::new();
    let mut table = String::new();
    for (number, raw) in text.lines().enumerate() {
        let line = strip_comment(raw).trim().to_string();
        let at = |e: Error| Error::refused(format!("line {}: {e}", number + 1));
        if line.is_empty() {
            continue;
        }
        if let Some(name) = line.strip_prefix('[') {
            let name = name
                .strip_suffix(']')
                .ok_or_else(|| at(Error::refused("unclosed table header")))?
                .trim();
            if name.is_empty() || !name.split('.').all(bare) {
                return Err(at(Error::refused(format!("invalid table name {name}"))));
            }
            table = name.to_string();
            continue;
        }
        let (key, value) = line
            .split_once('=')
            .ok_or_else(|| at(Error::refused("expected key = value")))?;
        let key = key.trim();
        if !key.split('.').all(bare) {
            return Err(at(Error::refused(format!("invalid key {key}"))));
        }
        let mut chars = value.trim().chars().peekable();
        let value = toml_value(&mut chars, 0).map_err(at)?;
        if chars.any(|c| !c.is_whitespace()) {
            return Err(at(Error::refused("trailing text after the value")));
        }
        out.push((
            if table.is_empty() {
                key.to_string()
            } else {
                format!("{table}.{key}")
            },
            value,
        ));
    }
    Ok(out)
}

fn bare(key: &str) -> bool {
    !key.is_empty()
        && key
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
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

fn quoted_string(chars: &mut Chars) -> Result<String, Error> {
    let mut out = String::new();
    loop {
        match chars
            .next()
            .ok_or_else(|| Error::refused("unterminated string"))?
        {
            '"' => return Ok(out),
            '\\' => match chars
                .next()
                .ok_or_else(|| Error::refused("unterminated string"))?
            {
                'n' => out.push('\n'),
                't' => out.push('\t'),
                'r' => out.push('\r'),
                '"' => out.push('"'),
                '\\' => out.push('\\'),
                '/' => out.push('/'),
                'u' => {
                    let code: String = (0..4).filter_map(|_| chars.next()).collect();
                    let value = u32::from_str_radix(&code, 16)
                        .map_err(|_| Error::refused("invalid \\u escape"))?;
                    out.push(
                        char::from_u32(value)
                            .ok_or_else(|| Error::refused("invalid \\u escape"))?,
                    );
                }
                other => return Err(Error::refused(format!("unknown escape \\{other}"))),
            },
            c => out.push(c),
        }
    }
}

fn scalar(chars: &mut Chars) -> Result<Value, Error> {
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
        _ => word
            .replace('_', "")
            .parse()
            .map(Value::Number)
            .map_err(|_| Error::refused(format!("invalid value {word}"))),
    }
}

fn toml_value(chars: &mut Chars, depth: u8) -> Result<Value, Error> {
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
                items.push(toml_value(chars, deeper(depth)?)?);
                skip_space(chars);
                match chars.next() {
                    Some(',') => {}
                    Some(']') => return Ok(Value::List(items)),
                    _ => return Err(Error::refused("expected , or ] in array")),
                }
            }
        }
        Some(_) => scalar(chars),
        None => Err(Error::refused("missing value")),
    }
}

/// A JSON object, flattened to dotted keys like the TOML tables.
pub fn json(text: &str) -> Result<Vec<(String, Value)>, Error> {
    let mut chars = text.chars().peekable();
    let mut out = Vec::new();
    skip_space(&mut chars);
    if chars.next() != Some('{') {
        return Err(Error::refused("expected a JSON object"));
    }
    json_object(&mut chars, "", &mut out, 0)?;
    skip_space(&mut chars);
    if chars.next().is_some() {
        return Err(Error::refused("trailing text after the JSON object"));
    }
    Ok(out)
}

fn json_object(
    chars: &mut Chars,
    prefix: &str,
    out: &mut Vec<(String, Value)>,
    depth: u8,
) -> Result<(), Error> {
    let depth = deeper(depth)?;
    let mut seen = BTreeMap::new();
    loop {
        skip_space(chars);
        match chars.next() {
            Some('}') if seen.is_empty() => return Ok(()),
            Some('"') => {}
            _ => return Err(Error::refused("expected a member name")),
        }
        let name = quoted_string(chars)?;
        let key = if prefix.is_empty() {
            name
        } else {
            format!("{prefix}.{name}")
        };
        if seen.insert(key.clone(), ()).is_some() {
            return Err(Error::refused(format!("duplicate member {key}")));
        }
        skip_space(chars);
        if chars.next() != Some(':') {
            return Err(Error::refused("expected :"));
        }
        skip_space(chars);
        if chars.peek() == Some(&'{') {
            chars.next();
            json_object(chars, &key, out, depth)?;
        } else {
            out.push((key, json_value(chars, depth)?));
        }
        skip_space(chars);
        match chars.next() {
            Some(',') => {}
            Some('}') => return Ok(()),
            _ => return Err(Error::refused("expected , or }")),
        }
    }
}

/// One level further into a run file, which nests only a few.
fn deeper(depth: u8) -> Result<u8, Error> {
    if depth < 16 {
        Ok(depth + 1)
    } else {
        Err(Error::refused("the run file nests too deep"))
    }
}

fn json_value(chars: &mut Chars, depth: u8) -> Result<Value, Error> {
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
                items.push(json_value(chars, deeper(depth)?)?);
                skip_space(chars);
                match chars.next() {
                    Some(',') => {}
                    Some(']') => return Ok(Value::List(items)),
                    _ => return Err(Error::refused("expected , or ] in array")),
                }
            }
        }
        Some('{') => Err(Error::refused("objects are only allowed as tables")),
        Some(_) => scalar(chars),
        None => Err(Error::refused("missing value")),
    }
}

#[cfg(test)]
mod tests;
