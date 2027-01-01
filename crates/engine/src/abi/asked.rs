// SPDX-License-Identifier: Apache-2.0
//! What the JSON of `session.h` may say: the configuration of a session and its
//! commands. A key that is not known, a value of another type and one out of
//! range are refused by the key's name, so that no run differs from what its
//! caller thinks was asked for. A member that is null is as if it were not there.

use crate::session::*;
use serde_json::{Map, Value};
use std::{collections::BTreeMap, num::NonZeroU64, path::PathBuf};
use sweepersim_error::Error;

/// The longest a button is held, in milliseconds.
const LONGEST_HOLD_MS: u64 = 3_600_000;

/// The members of one object, under the name of the key that holds it.
struct Object<'a> {
    members: &'a Map<String, Value>,
    /// Empty at the top, else the path to here with its dot.
    at: String,
}

impl<'a> Object<'a> {
    /// `value` as the object at `at`, which holds no key but those of `known`.
    fn new(value: &'a Value, at: &str, known: &[&str]) -> Result<Self, Error> {
        let name = if at.is_empty() { "the request" } else { at };
        let members = value
            .as_object()
            .ok_or_else(|| Error::refused(format!("{name} must be an object")))?;
        let at = if at.is_empty() {
            String::new()
        } else {
            format!("{at}.")
        };
        match members.keys().find(|key| !known.contains(&key.as_str())) {
            Some(key) => Err(Error::refused(format!("{at}{key}: no such key"))),
            None => Ok(Self { members, at }),
        }
    }

    fn name(&self, key: &str) -> String {
        format!("{}{key}", self.at)
    }

    fn get(&self, key: &str) -> Option<&'a Value> {
        self.members.get(key).filter(|value| !value.is_null())
    }

    fn need(&self, key: &str) -> Result<&'a Value, Error> {
        self.get(key)
            .ok_or_else(|| Error::refused(format!("{} is missing", self.name(key))))
    }

    /// The member `key` as `read` takes it, where it is there.
    fn read<T>(
        &self,
        key: &str,
        wanted: &str,
        read: impl FnOnce(&'a Value) -> Option<T>,
    ) -> Result<Option<T>, Error> {
        let taken = |value| {
            read(value)
                .ok_or_else(|| Error::refused(format!("{} must be {wanted}", self.name(key))))
        };
        self.get(key).map(taken).transpose()
    }

    fn text(&self, key: &str) -> Result<Option<&'a str>, Error> {
        self.read(key, "text", |v| v.as_str().filter(|text| !text.is_empty()))
    }

    fn needed_text(&self, key: &str) -> Result<&'a str, Error> {
        self.need(key)?;
        Ok(self.text(key)?.unwrap_or_default())
    }

    fn path(&self, key: &str) -> Result<Option<PathBuf>, Error> {
        Ok(self.text(key)?.map(PathBuf::from))
    }

    fn flag(&self, key: &str) -> Result<Option<bool>, Error> {
        self.read(key, "true or false", Value::as_bool)
    }

    fn whole(&self, key: &str, least: u64, most: u64) -> Result<Option<u64>, Error> {
        let wanted = format!("a whole number from {least} to {most}");
        self.read(key, &wanted, |v| {
            v.as_u64().filter(|n| (least..=most).contains(n))
        })
    }

    /// A time in milliseconds, as the engine counts it.
    fn milliseconds(&self, key: &str, most: u64) -> Result<Option<VirtualDuration>, Error> {
        Ok(self
            .whole(key, 1, most)?
            .and_then(|ms| ms.checked_mul(1_000_000))
            .map(VirtualDuration))
    }
}

/// A session as `sweepersim_open_v1` is asked for it.
pub(super) struct Asked {
    pub robot: String,
    pub scene: PathBuf,
    pub slots: BTreeMap<SlotId, SlotImage>,
    pub unicorn_library: Option<PathBuf>,
    pub shim_dir: Option<PathBuf>,
    pub unicorn_worker: Option<PathBuf>,
    pub pace: Option<Pace>,
    pub map_saving: bool,
    pub cpu: sweepersim_cpu::Choice,
    pub end: Option<VirtualTime>,
    pub signal_interval: Option<VirtualDuration>,
    pub record_power: bool,
    pub record_descriptor: Option<i32>,
    pub events_descriptor: Option<i32>,
}

pub(super) fn session(config: &Value) -> Result<Asked, Error> {
    const KEYS: [&str; 12] = [
        "robot",
        "scene",
        "slots",
        "host",
        "pace",
        "map_saving",
        "cpu",
        "end_ns",
        "signal_interval_ms",
        "record_power",
        "record_descriptor",
        "events_descriptor",
    ];
    let config = Object::new(config, "", &KEYS)?;
    let filled = config
        .need("slots")?
        .as_object()
        .ok_or_else(|| Error::refused("slots must be an object"))?;
    let slots = filled
        .iter()
        .map(|(slot, filled)| Ok((SlotId(slot.clone()), image(slot, filled)?)))
        .collect::<Result<_, Error>>()?;
    let empty = Value::Object(Map::new());
    let host = Object::new(
        config.get("host").unwrap_or(&empty),
        "host",
        &["unicorn_library", "shim_dir", "unicorn_worker"],
    )?;
    let descriptor = |key| {
        let wanted = "an open file descriptor";
        config.read(key, wanted, |v| {
            v.as_u64().and_then(|n| i32::try_from(n).ok())
        })
    };
    Ok(Asked {
        robot: config.needed_text("robot")?.into(),
        scene: config.needed_text("scene")?.into(),
        slots,
        unicorn_library: host.path("unicorn_library")?,
        shim_dir: host.path("shim_dir")?,
        unicorn_worker: host.path("unicorn_worker")?,
        pace: config.get("pace").map(pace).transpose()?,
        map_saving: config.flag("map_saving")?.unwrap_or(false),
        cpu: match config.text("cpu")? {
            Some(text) => text.parse()?,
            None => Default::default(),
        },
        end: config.whole("end_ns", 1, u64::MAX)?.map(VirtualTime),
        signal_interval: config.milliseconds("signal_interval_ms", u64::MAX / 1_000_000)?,
        record_power: config.flag("record_power")?.unwrap_or(false),
        record_descriptor: descriptor("record_descriptor")?,
        events_descriptor: descriptor("events_descriptor")?,
    })
}

/// What fills `slot`: one file of one kind.
fn image(slot: &str, filled: &Value) -> Result<SlotImage, Error> {
    const KINDS: [&str; 6] = [
        "image",
        "vendor_image",
        "boot_directory",
        "flash_image",
        "register_library",
        "firmware_library",
    ];
    let at = format!("slots.{slot}");
    let mut known = KINDS.to_vec();
    known.push("kernel");
    let filled = Object::new(filled, &at, &known)?;
    let mut given = KINDS.into_iter().filter(|kind| filled.get(kind).is_some());
    let (Some(kind), None) = (given.next(), given.next()) else {
        return Err(Error::refused(format!(
            "{at} takes one of {}",
            KINDS.join(", ")
        )));
    };
    if kind != "boot_directory" && filled.get("kernel").is_some() {
        return Err(Error::refused(format!(
            "{at}.kernel goes with boot_directory"
        )));
    }
    let file = PathBuf::from(filled.needed_text(kind)?);
    let vendor = |artifacts| SlotImage::Vendor { artifacts };
    Ok(match kind {
        "image" => SlotImage::Custom {
            artifacts: ImageArtifacts::Raw(file),
        },
        "vendor_image" => vendor(ImageArtifacts::Raw(file)),
        "boot_directory" => vendor(ImageArtifacts::BootDirectory {
            root: file,
            kernel: filled.path("kernel")?,
        }),
        "flash_image" => vendor(ImageArtifacts::FlashImage(file)),
        "register_library" => SlotImage::RegisterLibrary { path: file },
        _ => SlotImage::FirmwareLibrary { path: file },
    })
}

fn pace(value: &Value) -> Result<Pace, Error> {
    let refused =
        || Error::refused("pace must be \"real_time\", \"maximum\" or a factor from 0.001 to 1e12");
    match (value.as_str(), value.as_f64()) {
        (Some("real_time"), _) => Ok(Pace::RealTime),
        (Some("maximum"), _) => Ok(Pace::Maximum),
        (None, Some(factor)) if (0.001..=1e12).contains(&factor) => {
            match (factor * 1000.0).round() as u64 {
                1000 => Ok(Pace::RealTime),
                thousandths => NonZeroU64::new(thousandths)
                    .map(Pace::Factor)
                    .ok_or_else(refused),
            }
        }
        _ => Err(refused()),
    }
}

/// A command as `sweepersim_command_v1` is given it.
pub(super) enum Command {
    Info,
    Start,
    Resume,
    Pause,
    Stop,
    RunUntil(Milestone),
    Step(VirtualDuration),
    Pace(Pace),
    Trace(bool),
    RobotMap(Option<f64>),
    Input(Input),
    /// Bytes for the console that takes them.
    Console(Vec<u8>),
}

/// The one member of an object with one, or the text of a bare name.
fn one<'a>(value: &'a Value, what: &str) -> Result<(&'a str, &'a Value), Error> {
    match value {
        Value::String(name) => Ok((name, &Value::Null)),
        Value::Object(map) if map.len() == 1 => {
            let (name, value) = map.iter().next().expect("one");
            Ok((name, value))
        }
        _ => Err(Error::refused(format!(
            "{what} is one name, alone or with its value"
        ))),
    }
}

pub(super) fn command(command: &Value) -> Result<Command, Error> {
    let (name, value) = one(command, "a command")?;
    let bare = |command| match value {
        Value::Null => Ok(command),
        _ => Err(Error::refused(format!("{name} takes no value"))),
    };
    Ok(match name {
        "info" => bare(Command::Info)?,
        "start" => bare(Command::Start)?,
        "resume" => bare(Command::Resume)?,
        "pause" => bare(Command::Pause)?,
        "stop" => bare(Command::Stop)?,
        "run_until" => Command::RunUntil(match value.as_str() {
            Some("mcu_reply") => Milestone::McuReply,
            Some("imu_read") => Milestone::ImuRead,
            _ => return Err(Error::refused("run_until waits for mcu_reply or imu_read")),
        }),
        "step" => {
            Command::Step(VirtualDuration(value.as_u64().ok_or_else(|| {
                Error::refused("step lasts a whole number of nanoseconds")
            })?))
        }
        "pace" => Command::Pace(pace(value)?),
        "trace" => Command::Trace(
            value
                .as_bool()
                .ok_or_else(|| Error::refused("trace must be true or false"))?,
        ),
        "robot_map" => Command::RobotMap(match value {
            Value::Null => None,
            _ => Some(
                value
                    .as_f64()
                    .filter(|s| *s > 0.0)
                    .ok_or_else(|| Error::refused("robot_map must be seconds above 0, or null"))?,
            ),
        }),
        "input" => input(value)?,
        _ => return Err(Error::refused(format!("no such command: {name}"))),
    })
}

fn input(value: &Value) -> Result<Command, Error> {
    let (kind, value) = one(value, "input")?;
    let at = format!("input.{kind}");
    let numbers = |wanted: usize| -> Option<Vec<f64>> {
        let list = value.as_array().filter(|list| list.len() == wanted)?;
        list.iter().map(Value::as_f64).collect()
    };
    Ok(Command::Input(match kind {
        "button" => {
            let button = Object::new(value, &at, &["id", "hold_ms"])?;
            let hold = button.milliseconds("hold_ms", LONGEST_HOLD_MS)?;
            let id = button.needed_text("id")?.into();
            Input::Button {
                id,
                hold: hold.unwrap_or(VirtualDuration(250_000_000)),
            }
        }
        "command" => {
            let command = Object::new(value, &at, &["id", "values"])?;
            let id: String = command.needed_text("id")?.into();
            if command
                .get("values")
                .is_some_and(|values| values.as_object().is_none_or(|v| !v.is_empty()))
            {
                return Err(Error::refused(format!("the command {id} takes no values")));
            }
            Input::Command { id }
        }
        "drive" => match numbers(2).as_deref() {
            Some(&[forward_m_s, yaw_rad_s]) => Input::Drive {
                forward_m_s,
                yaw_rad_s,
            },
            _ => return Err(Error::refused(format!("{at} must be [m_per_s, rad_per_s]"))),
        },
        "place" => match numbers(3).as_deref() {
            Some(&[x, y, yaw]) => Input::place(x, y, yaw),
            _ => return Err(Error::refused(format!("{at} must be [x_m, y_m, yaw_rad]"))),
        },
        "part" => {
            let part = Object::new(value, &at, &["id", "fitted"])?;
            let id = part.needed_text("id")?;
            let id = Removable::ALL.into_iter().find(|part| part.id() == id);
            let id = id.ok_or_else(|| Error::refused(format!("{at}.id: no such part")))?;
            part.need("fitted")?;
            Input::fit(id, part.flag("fitted")?.unwrap_or_default())
        }
        "console" => {
            let wrong = || Error::refused(format!("{at} must be pairs of hexadecimal digits"));
            let hex = value
                .as_str()
                .filter(|hex| hex.len() % 2 == 0 && hex.bytes().all(|b| b.is_ascii_hexdigit()));
            let hex = hex.ok_or_else(wrong)?;
            let bytes = (0..hex.len())
                .step_by(2)
                .map(|i| u8::from_str_radix(&hex[i..i + 2], 16));
            return Ok(Command::Console(
                bytes.collect::<Result<_, _>>().map_err(|_| wrong())?,
            ));
        }
        _ => return Err(Error::refused(format!("{at}: no such input"))),
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn changed_requests_are_refused_or_taken() {
        let asked = br#"{"robot":"roborock_s50","scene":"a.json","slots":{"mcu":{"image":"m.bin","origin":"vendor"},
            "ap":{"root":"linux"}},"pace":"maximum","map_saving":false,"end_ns":5,"signal_interval_ms":20,
            "record_power":true,"record_descriptor":3,"events_descriptor":4}"#;
        let commands: [&[u8]; 4] = [
            br#"{"input":{"button":{"id":"start","hold_ms":250}}}"#,
            br#"{"input":{"drive":[0.1,0.2]}}"#,
            br#"{"input":{"part":{"id":"bin","fitted":true}}}"#,
            br#"{"step":1000000}"#,
        ];
        let value = |input: &[u8]| serde_json::from_slice::<Value>(input).ok();
        sweepersim_mutated_input::Fuzz::new("session JSON").run(&[asked], |input| {
            value(input).map(|value| session(&value).map(drop));
        });
        sweepersim_mutated_input::Fuzz::new("command JSON").run(&commands, |input| {
            value(input).map(|value| command(&value).map(drop));
        });
    }
}
