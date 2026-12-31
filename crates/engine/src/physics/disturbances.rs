// SPDX-License-Identifier: Apache-2.0
//! Scheduled changes to the world and faults at the physical or electrical
//! interface: one description used by native and board sessions. Times are
//! virtual; nothing here reads a clock or draws an unseeded value.

use crate::library_runner::link::{LinkFaultKind, DEFAULT_DELAY_MS};
use crate::session::{FaultSpec, FaultTarget, FaultValue, Removable};
use sweepersim_error::Error;

/// The line the event record keeps when a change takes effect.
pub(crate) fn record(spec: &FaultSpec, ending: bool) -> String {
    let FaultTarget::ModelPart(target) = &spec.target else {
        return String::new();
    };
    let active = !ending
        && !spec
            .parameters
            .iter()
            .any(|(n, v)| n == "active" && *v == FaultValue::Boolean(false));
    let mut line = format!(
        "DISTURBANCE {} {target} {}",
        spec.kind,
        if active { "on" } else { "off" }
    );
    for (name, value) in &spec.parameters {
        if let FaultValue::Number(n) = value {
            line.push_str(&format!(" {name}={n}"));
        }
    }
    line
}

/// A sensor's optical path: working, receiving nothing, or covered by
/// something that returns the light at point-blank range.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) enum Sight {
    #[default]
    Clear,
    Dark,
    Blocked,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Disturbance {
    WheelStall {
        side: usize,
        on: bool,
    },
    WheelFree {
        side: usize,
        on: bool,
    },
    EncoderCut {
        side: usize,
        on: bool,
    },
    Bumper {
        side: usize,
        stuck: Option<bool>,
    },
    Cliff {
        index: usize,
        sight: Sight,
    },
    Wall(Sight),
    DockIr {
        receiver: usize,
        on: bool,
    },
    Lidar {
        dark: bool,
    },
    ImuBias {
        gyro: [f64; 3],
        accel: [f64; 3],
    },
    ImuNoise {
        gyro_rms: f64,
        accel_rms: f64,
        seed: u64,
    },
    Lift(bool),
    /// Put the robot down (or move it) at x, y, yaw of the scene.
    Place([f64; 3]),
    /// A force on the chassis in the scene frame, N.
    Push([f64; 2]),
    Part {
        part: Removable,
        fitted: bool,
    },
    Cap {
        pressed: bool,
    },
    /// A fault of the processor link; `on` holds probability and hold time.
    Link {
        direction: usize,
        kind: LinkFaultKind,
        on: Option<(f64, f64)>,
    },
    /// A processor held still: it is not called. 0 AP, 1 MCU.
    Halt {
        slot: usize,
        on: bool,
    },
}

/// Every kind, the targets it takes and the numbers it reads. A part is named
/// as the firmware interface names it; `cliff_*` stands for the robot's floor
/// sensors.
pub(crate) const KINDS: &[(&str, &[&str], &[&str])] = &[
    ("wheel_stall", &["wheel.left", "wheel.right"], &[]),
    ("wheel_free", &["wheel.left", "wheel.right"], &[]),
    ("encoder_disconnected", &["wheel.left", "wheel.right"], &[]),
    (
        "bumper_stuck",
        &["bumper.left", "bumper.right"],
        &["closed"],
    ),
    (
        "sensor_dark",
        &[
            "cliff_*",
            "wall_follow",
            "dock_ir.left",
            "dock_ir.top",
            "dock_ir.right",
            "lidar",
        ],
        &[],
    ),
    (
        "sensor_blocked",
        &[
            "cliff_*",
            "wall_follow",
            "dock_ir.left",
            "dock_ir.top",
            "dock_ir.right",
            "lidar",
        ],
        &[],
    ),
    (
        "imu_bias",
        &["imu"],
        &[
            "gyro_x", "gyro_y", "gyro_z", "accel_x", "accel_y", "accel_z",
        ],
    ),
    ("imu_noise", &["imu"], &["gyro_rms", "accel_rms", "seed"]),
    ("lift", &["robot"], &[]),
    ("place", &["robot"], &["x", "y", "yaw"]),
    ("push", &["robot"], &["force_x", "force_y"]),
    ("bin_removed", &["bin"], &[]),
    ("cloth_fitted", &["cloth"], &[]),
    ("tank_fitted", &["tank"], &[]),
    ("cap_pressed", &["cap"], &[]),
    // The targets are the robot's processor slots.
    ("processor_halt", &[], &[]),
    (
        "link_drop",
        &["link_ap_to_mcu", "link_mcu_to_ap", "link_both"],
        &["probability"],
    ),
    (
        "link_duplicate",
        &["link_ap_to_mcu", "link_mcu_to_ap", "link_both"],
        &["probability"],
    ),
    (
        "link_reorder",
        &["link_ap_to_mcu", "link_mcu_to_ap", "link_both"],
        &["probability", "delay_ms"],
    ),
    (
        "link_corrupt",
        &["link_ap_to_mcu", "link_mcu_to_ap", "link_both"],
        &["probability"],
    ),
    (
        "link_delay",
        &["link_ap_to_mcu", "link_mcu_to_ap", "link_both"],
        &["probability", "delay_ms"],
    ),
    (
        "link_silence",
        &["link_ap_to_mcu", "link_mcu_to_ap", "link_both"],
        &["probability"],
    ),
];

/// The targets of `kind` on a robot with these processor slots and floor
/// sensors.
pub(crate) fn targets<'a>(
    kind: &str,
    listed: &[&'a str],
    slots: &'a [String],
    floors: &'a [String],
) -> Vec<&'a str> {
    if kind == "processor_halt" {
        return slots.iter().map(String::as_str).collect();
    }
    let floors = |listed: &&'a str| match *listed {
        "cliff_*" => floors.iter().map(String::as_str).collect(),
        one => vec![one],
    };
    listed.iter().flat_map(floors).collect()
}

impl Disturbance {
    /// `active` false ends what the same kind and target began.
    pub(crate) fn new(
        kind: &str,
        target: &str,
        active: bool,
        values: &[(&str, f64)],
        slots: &[String],
        floors: &[String],
    ) -> Result<Self, Error> {
        let (_, listed, names) = KINDS.iter().find(|k| k.0 == kind).ok_or_else(|| {
            Error::refused(format!(
                "unknown fault kind {kind}; kinds: {}",
                KINDS.map_names()
            ))
        })?;
        let targets = self::targets(kind, listed, slots, floors);
        let index = targets.iter().position(|t| *t == target).ok_or_else(|| {
            Error::refused(format!("{kind} takes one of: {}", targets.join(", ")))
        })?;
        if let Some((name, _)) = values
            .iter()
            .find(|(n, v)| !names.contains(n) || !v.is_finite())
        {
            return Err(Error::fault(format!(
                "{kind} does not take the value {name}; it takes: {}",
                names.join(", ")
            )));
        }
        let get = |name: &str| values.iter().find(|v| v.0 == name).map(|v| v.1);
        let or0 = |name| get(name).unwrap_or(0.0);
        let sight = |blocked: bool| match (active, blocked) {
            (false, _) => Sight::Clear,
            (true, false) => Sight::Dark,
            (true, true) => Sight::Blocked,
        };
        if let Some(fault) = kind.strip_prefix("link_").and_then(LinkFaultKind::parse) {
            let probability = get("probability").unwrap_or(1.0);
            let delay_ms = get("delay_ms").unwrap_or(DEFAULT_DELAY_MS);
            if !(0.0..=1.0).contains(&probability) || !(0.0..=60_000.0).contains(&delay_ms) {
                return Err(Error::fault(
                    "a link fault needs probability 0..1 and delay_ms 0..60000",
                ));
            }
            return Ok(Self::Link {
                direction: index,
                kind: fault,
                on: active.then_some((probability, delay_ms)),
            });
        }
        if let Some(part) = Removable::ALL
            .into_iter()
            .find(|part| part.fault().0 == kind)
        {
            return Ok(Self::Part {
                part,
                fitted: active == part.fault().1,
            });
        }
        Ok(match kind {
            "processor_halt" => Self::Halt {
                slot: index,
                on: active,
            },
            "wheel_stall" => Self::WheelStall {
                side: index,
                on: active,
            },
            "wheel_free" => Self::WheelFree {
                side: index,
                on: active,
            },
            "encoder_disconnected" => Self::EncoderCut {
                side: index,
                on: active,
            },
            "bumper_stuck" => Self::Bumper {
                side: index,
                stuck: active.then(|| get("closed") != Some(0.0)),
            },
            "sensor_dark" | "sensor_blocked" => {
                let blocked = kind == "sensor_blocked";
                match target {
                    "wall_follow" => Self::Wall(sight(blocked)),
                    "lidar" => Self::Lidar { dark: active },
                    "dock_ir.left" | "dock_ir.top" | "dock_ir.right" => {
                        // The floor sensors and the wall come first.
                        Self::DockIr {
                            receiver: index - floors.len() - 1,
                            on: active,
                        }
                    }
                    _ => Self::Cliff {
                        index,
                        sight: sight(blocked),
                    },
                }
            }
            "imu_bias" => {
                let k = f64::from(u8::from(active));
                Self::ImuBias {
                    gyro: [or0("gyro_x") * k, or0("gyro_y") * k, or0("gyro_z") * k],
                    accel: [or0("accel_x") * k, or0("accel_y") * k, or0("accel_z") * k],
                }
            }
            "imu_noise" => {
                let k = f64::from(u8::from(active));
                if or0("gyro_rms") < 0.0 || or0("accel_rms") < 0.0 {
                    return Err(Error::fault("noise RMS must not be negative"));
                }
                Self::ImuNoise {
                    gyro_rms: or0("gyro_rms") * k,
                    accel_rms: or0("accel_rms") * k,
                    seed: or0("seed") as u64,
                }
            }
            "lift" => Self::Lift(active),
            "place" => {
                let (Some(x), Some(y), Some(yaw)) = (get("x"), get("y"), get("yaw")) else {
                    return Err(Error::fault("place needs x, y and yaw"));
                };
                Self::Place([x, y, yaw])
            }
            "push" => {
                let k = f64::from(u8::from(active));
                let force = [or0("force_x") * k, or0("force_y") * k];
                if force[0].hypot(force[1]) > 100.0 {
                    return Err(Error::fault("push at most 100 N"));
                }
                Self::Push(force)
            }
            _ => Self::Cap { pressed: active },
        })
    }

    /// The session contract's form: a model part as the target, numbers and
    /// an optional boolean `active` as parameters. `ending` reverses it.
    pub(crate) fn from_spec(
        spec: &FaultSpec,
        ending: bool,
        slots: &[String],
        floors: &[String],
    ) -> Result<Self, Error> {
        let FaultTarget::ModelPart(target) = &spec.target else {
            return Err(Error::fault("a fault targets a model part"));
        };
        let mut active = !ending;
        let mut values = Vec::new();
        for (name, value) in &spec.parameters {
            match value {
                FaultValue::Boolean(on) if name == "active" => active &= *on,
                FaultValue::Number(n) => values.push((name.as_str(), *n)),
                _ => {
                    return Err(Error::fault(format!(
                        "fault parameter {name} has the wrong type"
                    )))
                }
            }
        }
        if spec.duration.is_some() && !Self::ends(&spec.kind) {
            return Err(Error::fault(format!("{} has no duration", spec.kind)));
        }
        Self::new(&spec.kind, target, active, &values, slots, floors)
    }

    /// Whether a later `active: false` of the same kind means anything.
    pub(crate) fn ends(kind: &str) -> bool {
        kind != "place"
    }
}

trait Names {
    fn map_names(&self) -> String;
}

impl Names for [(&str, &[&str], &[&str])] {
    fn map_names(&self) -> String {
        self.iter().map(|k| k.0).collect::<Vec<_>>().join(", ")
    }
}

/// The state of the faults that live in the physical world, owned by the
/// physics worker.
#[derive(Clone, Debug, Default)]
pub(crate) struct Physical {
    pub encoder_cut: [bool; 2],
    pub bumper: [Option<bool>; 2],
    pub cliff: [Sight; crate::pins::CLIFF_MAX],
    pub wall: Sight,
    pub dock_ir_dark: [bool; 3],
    pub imu_bias: [[f64; 3]; 2],
    /// Gyroscope RMS, accelerometer RMS and seed.
    pub imu_noise: Option<(f64, f64, u64)>,
    /// The height the chassis frame had when the robot was picked up, and
    /// where it is held, world frame.
    pub held: Option<(f64, [f64; 3])>,
}

impl Physical {
    pub(crate) fn switches(&self, bits: u8) -> u8 {
        (0..2).fold(bits, |bits, side| match self.bumper[side] {
            Some(true) => bits | (1 << side),
            Some(false) => bits & !(1 << side),
            None => bits,
        })
    }

    pub(crate) fn ir(&self, mut masks: [u8; 3]) -> [u8; 3] {
        for (mask, dark) in masks.iter_mut().zip(self.dock_ir_dark) {
            if dark {
                *mask = 0;
            }
        }
        masks
    }
}
