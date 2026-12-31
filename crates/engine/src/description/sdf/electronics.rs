// SPDX-License-Identifier: Apache-2.0
//! The processors, their wires and the circuits beside them, and the motors
//! and contacts as the board drives and reads them.
use super::*;
use sweepersim_error::Error;

impl Switches {
    pub(super) fn parse(e: Element) -> Result<Self, Error> {
        Ok(Self {
            revision: e
                .sim("revision")
                .ok()
                .map(|item| {
                    item.node
                        .text()
                        .unwrap_or_default()
                        .trim()
                        .parse::<u8>()
                        .ok()
                        .filter(|&value| value < 4)
                        .ok_or_else(|| {
                            Error::damaged(format!(
                                "{}: expected a two-bit board code (0..3)",
                                item.path
                            ))
                        })
                })
                .transpose()?,
        })
    }
}

impl WheelMotor {
    pub(super) fn parse(e: Element) -> Result<Self, Error> {
        let positive = |name| {
            let item = e.sim(name)?;
            let n = item.number()?;
            if n <= 0. {
                return Err(Error::damaged(format!("{}: must be positive", item.path)));
            }
            Ok(n)
        };
        Ok(Self {
            resistance_ohm: positive("resistance_ohm")?,
            back_emf_v_per_rad_s: positive("back_emf_v_per_rad_s")?,
            torque_nm_per_a: positive("torque_nm_per_a")?,
            reference_v: positive("reference_v")?,
        })
    }
}

impl CleaningDrives {
    pub(super) fn parse(
        e: Element,
        model: &Element,
        motors: &MotorFeedback,
    ) -> Result<Self, Error> {
        let mechanisms = model.sim("cleaning_mechanisms")?;
        let main = mechanisms.sim("main_brush")?;
        let side = mechanisms.sim("side_brush")?;
        let pulses_per_turn = e.sim_num("fan_pulses_per_turn")?;
        let rpm = [
            motors.fan_tach_hz * 60. / pulses_per_turn,
            main.sim_num("rpm")?,
            side.sim_num("rpm_wall_follow")?,
        ];
        let drives = Self {
            reference_v: e.sim_num("reference_v")?,
            inertia: e.sim("inertia_kg_m2")?.numbers()?,
            stall_a: e.sim("stall_a")?.numbers()?,
            speed: rpm.map(|n| n * std::f64::consts::TAU / 60.),
            pulses_per_turn,
            restriction: e.sim_num("airflow_restriction")?,
            drag: e.sim("extra_drag_nm")?.numbers()?,
            position: [
                main.sim("position")?.numbers()?,
                side.sim("position")?.numbers()?,
            ],
            half_width: main.sim_num("width")? * 0.5,
            roller_radius: main.sim_num("diameter")? * 0.5,
            travel: main.sim_num("floating_deck_travel")?,
            sweep: side.sim_num("sweep_radius")?,
        };
        let scales = motors
            .current_ma
            .ok_or_else(|| Error::damaged("rotor_dynamics requires current_ma"))?;
        if !(0.0..=1.0).contains(&drives.restriction)
            || drives.drag.iter().any(|d| *d < 0.)
            || [
                drives.reference_v,
                pulses_per_turn,
                drives.half_width,
                drives.sweep,
                drives.travel,
                drives.position[0][2],
                drives.position[1][2],
            ]
            .iter()
            .any(|n| *n <= 0.)
            || drives.roller_radius <= drives.position[0][2]
            || (0..3).any(|i| {
                let rated = motors.counts[i][1] * scales[i + 2] / 4096. / 1000.;
                !(drives.inertia[i] > 0.
                    && drives.speed[i] > 0.
                    && drives.speed[i].is_finite()
                    && rated > 0.
                    && drives.stall_a[i] > rated)
            })
        {
            return Err(Error::damaged(format!(
                "{}: invalid rotor_dynamics geometry, load or motor parameters",
                e.path
            )));
        }
        Ok(drives)
    }
}

impl MotorFeedback {
    pub(super) fn parse(
        e: Element,
        wheel_motor: Option<WheelMotor>,
        model: &Element,
    ) -> Result<Self, Error> {
        let curve = |tag| {
            let item = e.sim(tag)?;
            let [idle, full] = item.numbers()?;
            if !(0.0..=full).contains(&idle) || full > 4095.0 {
                return Err(Error::damaged(format!(
                    "{}: expected rising 12-bit ADC levels",
                    item.path
                )));
            }
            Ok([idle, full])
        };
        let current_ma: Option<[f64; 5]> =
            e.sim("current_ma").ok().map(|n| n.numbers()).transpose()?;
        let wheel_counts = if wheel_motor.is_some() {
            if !current_ma.is_some_and(|ma| ma.iter().all(|&x| x > 0.)) {
                return Err(Error::damaged(format!(
                    "{}: a wheel motor needs positive current_ma scales",
                    e.path
                )));
            }
            None
        } else {
            Some(curve("wheel_counts")?)
        };
        let fan_tach_hz = e.sim_num("fan_tach_hz")?;
        if fan_tach_hz <= 0.0 {
            return Err(Error::damaged(format!(
                "{}: fan_tach_hz must be positive",
                e.path
            )));
        }
        let mut feedback = Self {
            counts: [
                curve("fan_counts")?,
                curve("main_brush_counts")?,
                curve("side_brush_counts")?,
            ],
            wheel_counts,
            fan_tach_hz,
            current_ma,
            cleaning: None,
        };
        if let Ok(rotors) = e.sim("rotor_dynamics") {
            feedback.cleaning = Some(CleaningDrives::parse(rotors, model, &feedback)?);
        }
        Ok(feedback)
    }
}

/// `sim:wires`: one `sim:wire` for each signal.
pub(super) fn wires(model: &Element) -> Result<std::collections::BTreeMap<String, Wire>, Error> {
    let wire: (&str, &[&str]) = ("wire", &["signal", "active"]);
    let mut all = std::collections::BTreeMap::new();
    let Some(list) = declaration(model, "wires", &[], Some(wire))? else {
        return Ok(all);
    };
    for item in list.elements() {
        let signal = item
            .node
            .attribute("signal")
            .ok_or_else(|| Error::damaged(format!("{}: needs signal", item.path)))?;
        let at = item.node.text().unwrap_or_default().trim().to_string();
        let active_high = match item.node.attribute("active") {
            None => None,
            Some("high") => Some(true),
            Some("low") => Some(false),
            _ => {
                return Err(Error::damaged(format!(
                    "{}: expected active high or low",
                    item.path
                )))
            }
        };
        if all
            .insert(signal.to_string(), Wire { at, active_high })
            .is_some()
        {
            return Err(Error::damaged(format!(
                "{}: {signal} is wired twice",
                item.path
            )));
        }
    }
    Ok(all)
}

/// `sim:circuits`: one `sim:circuit` for each part beside a processor.
pub(super) fn circuits(
    model: &Element,
) -> Result<Vec<(String, sweepersim_worker_link::circuit::Circuit)>, Error> {
    let circuit: (&str, &[&str]) = ("circuit", &["processor"]);
    let Some(list) = declaration(model, "circuits", &[], Some(circuit))? else {
        return Ok(Vec::new());
    };
    list.elements()
        .map(|item| {
            let slot = item
                .node
                .attribute("processor")
                .ok_or_else(|| Error::damaged(format!("{}: needs processor", item.path)))?;
            let line = item.node.text().unwrap_or_default();
            let circuit: sweepersim_worker_link::circuit::Circuit = line
                .trim()
                .parse()
                .map_err(|e| Error::damaged(format!("{}: {e}", item.path)))?;
            Ok((slot.to_string(), circuit))
        })
        .collect()
}

/// What a description without `sim:processors` is told to add.
const ADD_PROCESSORS: &str = r#"no <sim:processors>. Add inside <model> (these are the S50's lines):
    <sim:profile>1</sim:profile>
    <sim:board>s50_mainboard</sim:board>
    <sim:processors tightly_coupled="false">
      <sim:processor name="ap" chip="Allwinner R16" role="navigation"/>
      <sim:processor name="mcu" chip="STM32F103" role="motion"/>
    </sim:processors>
A robot whose one processor drives the wheels has one, named ap, with role="both". Leave out sim:profile if the robot has no number, and sim:board if no built-in wiring fits. See robots/README.md."#;

/// First parts of the engine's own channel and signal names, its two domains,
/// by which events are filed, and the word for one library for the whole
/// robot: no slot may be called so.
const TAKEN: [&str; 9] = [
    "motor",
    "navigation",
    "panel",
    "lidar",
    "sense",
    "link",
    "world",
    "engine",
    crate::description::ALL,
];

/// `sim:processors`: the processors and whether they are tightly coupled.
pub(super) fn processors(model: &Element) -> Result<(Vec<ProcessorSpec>, Option<bool>), Error> {
    let processor: (&str, &[&str]) = ("processor", &["name", "chip", "role", "linux"]);
    let list = declaration(model, "processors", &["tightly_coupled"], Some(processor))?
        .ok_or_else(|| Error::damaged(ADD_PROCESSORS))?;
    let flag = |e: &Element, name: &str, value: Option<&str>| match value {
        Some("true") => Ok(true),
        Some("false") => Ok(false),
        _ => Err(Error::damaged(format!(
            "{}: {name} must be true or false",
            e.path
        ))),
    };
    let tightly_coupled = match list.node.attribute("tightly_coupled") {
        Some("unknown") => None,
        value => Some(flag(&list, "tightly_coupled", value)?),
    };
    let mut all: Vec<ProcessorSpec> = Vec::new();
    for item in list.elements() {
        let text = |name: &str| {
            item.node
                .attribute(name)
                .filter(|v| !v.is_empty())
                .ok_or_else(|| Error::damaged(format!("{}: needs {name}", item.path)))
        };
        let name = text("name")?;
        if !name
            .bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b"_-".contains(&b))
        {
            return Err(Error::damaged(format!(
                "{}: {name:?}: a name is made of a-z, 0-9, _ and -",
                item.path
            )));
        }
        if TAKEN.contains(&name) {
            return Err(Error::damaged(format!(
                "{}: {name:?} is one of the engine's own names",
                item.path
            )));
        }
        if all.iter().any(|p| p.name == name) {
            return Err(Error::damaged(format!(
                "{}: {name:?} must be unique",
                item.path
            )));
        }
        all.push(ProcessorSpec {
            name: name.into(),
            chip: text("chip")?.into(),
            role: match text("role")? {
                "motion" => Role::Motion,
                "navigation" => Role::Navigation,
                "both" => Role::Both,
                "neither" => Role::Neither,
                _ => {
                    return Err(Error::damaged(format!(
                        "{}: role must be motion, navigation, both or neither",
                        item.path
                    )))
                }
            },
            linux: match item.node.attribute("linux") {
                None => false,
                value => flag(&item, "linux", value)?,
            },
        });
    }
    let count = |role| all.iter().filter(|p| p.role == role).count();
    if !matches!(
        [
            count(Role::Navigation),
            count(Role::Motion),
            count(Role::Both)
        ],
        [1, 1, 0] | [0, 0, 1]
    ) {
        return Err(Error::damaged(format!(
            "{}: one navigation and one motion processor, or one with role both",
            list.path
        )));
    }
    Ok((all, tightly_coupled))
}

/// The two contacts of `sim:charging_contacts`, where the description gives both.
pub(super) fn charging_pads(model: &Element) -> Result<Option<[crate::dock::Contact; 2]>, Error> {
    let Ok(pads) = model
        .sim("sensors")
        .and_then(|s| s.sim("charging_contacts"))
    else {
        return Ok(None);
    };
    let (Ok(left), Ok(right)) = (pads.sim("left"), pads.sim("right")) else {
        return Ok(None);
    };
    let contact = |e: Element| {
        let parsed = crate::dock::Contact::parse(e.node.text().unwrap_or_default());
        parsed.ok_or_else(|| {
            Error::damaged(format!(
                "{}: expected x y z, and a yaw for an upright contact",
                e.path
            ))
        })
    };
    Ok(Some([contact(left)?, contact(right)?]))
}
