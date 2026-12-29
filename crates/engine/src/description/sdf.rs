// SPDX-License-Identifier: Apache-2.0
//! Reading a robot description: SDF 1.9 and the `sim:` elements.

use super::*;

pub(super) const SIM: &str = "urn:iot-liberator:sim";

/// A joint limit at least this large stands for no limit: SDF writes an
/// unlimited axis as ±1e16.
pub(super) const UNLIMITED: f64 = 1e15;

impl Switches {
    pub(super) fn parse(e: Element) -> Result<Self, String> {
        Ok(Self {
            revision: e.sim("revision").ok().map(|item| {
                item.node.text().unwrap_or_default().trim().parse::<u8>().ok()
                    .filter(|&value| value < 4)
                    .ok_or_else(|| format!("{}: expected a two-bit board code (0..3)", item.path))
            }).transpose()?,
        })
    }
}

impl WheelMotor {
    pub(super) fn parse(e: Element) -> Result<Self, String> {
        let positive = |name| {
            let item = e.sim(name)?;
            let n = item.number()?;
            if n <= 0. {
                return Err(format!("{}: must be positive", item.path));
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
    pub(super) fn parse(e: Element, model: &Element, motors: &MotorFeedback) -> Result<Self, String> {
        let mechanisms = model.sim("cleaning_mechanisms")?;
        let main = mechanisms.sim("main_brush")?;
        let side = mechanisms.sim("side_brush")?;
        let pulses_per_turn = e.sim_num("fan_pulses_per_turn")?;
        let rpm = [motors.fan_tach_hz * 60. / pulses_per_turn,
                   main.sim_num("rpm")?, side.sim_num("rpm_wall_follow")?];
        let drives = Self {
            reference_v: e.sim_num("reference_v")?,
            inertia: e.sim("inertia_kg_m2")?.numbers()?,
            stall_a: e.sim("stall_a")?.numbers()?,
            speed: rpm.map(|n| n * std::f64::consts::TAU / 60.),
            pulses_per_turn,
            restriction: e.sim_num("airflow_restriction")?,
            drag: e.sim("extra_drag_nm")?.numbers()?,
            position: [main.sim("position")?.numbers()?, side.sim("position")?.numbers()?],
            half_width: main.sim_num("width")? * 0.5,
            roller_radius: main.sim_num("diameter")? * 0.5,
            travel: main.sim_num("floating_deck_travel")?,
            sweep: side.sim_num("sweep_radius")?,
        };
        let scales = motors.current_ma.ok_or("rotor_dynamics requires current_ma")?;
        if !(0.0..=1.0).contains(&drives.restriction)
            || drives.drag.iter().any(|d| *d < 0.)
            || [drives.reference_v, pulses_per_turn, drives.half_width, drives.sweep, drives.travel,
                drives.position[0][2], drives.position[1][2]].iter().any(|n| *n <= 0.)
            || drives.roller_radius <= drives.position[0][2]
            || (0..3).any(|i| {
                let rated = motors.counts[i][1] * scales[i + 2] / 4096. / 1000.;
                !(drives.inertia[i] > 0. && drives.speed[i] > 0. && drives.speed[i].is_finite()
                    && rated > 0. && drives.stall_a[i] > rated)
            })
        {
            return Err(format!("{}: invalid rotor_dynamics geometry, load or motor parameters", e.path));
        }
        Ok(drives)
    }
}

impl MotorFeedback {
    pub(super) fn parse(e: Element, wheel_motor: Option<WheelMotor>, model: &Element) -> Result<Self, String> {
        let curve = |tag| {
            let item = e.sim(tag)?;
            let [idle, full] = item.numbers()?;
            if !(0.0..=full).contains(&idle) || full > 4095.0 {
                return Err(format!("{}: expected rising 12-bit ADC levels", item.path));
            }
            Ok([idle, full])
        };
        let current_ma: Option<[f64; 5]> = e.sim("current_ma").ok().map(|n| n.numbers()).transpose()?;
        let wheel_counts = if wheel_motor.is_some() {
            if !current_ma.is_some_and(|ma| ma.iter().all(|&x| x > 0.)) {
                return Err(format!("{}: a wheel motor needs positive current_ma scales", e.path));
            }
            None
        } else {
            Some(curve("wheel_counts")?)
        };
        let fan_tach_hz = e.sim_num("fan_tach_hz")?;
        if fan_tach_hz <= 0.0 {
            return Err(format!("{}: fan_tach_hz must be positive", e.path));
        }
        let mut feedback = Self {
            counts: [curve("fan_counts")?, curve("main_brush_counts")?, curve("side_brush_counts")?],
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

impl Robot {
    pub fn parse(text: &str) -> Result<Self, String> {
        let document = Document::parse(text).map_err(|e| e.to_string())?;
        let model = Element::root(Element::root(document.root_element()).child("model")?.node);
        let name = model.name().to_string();

        let left = model.named("link", "wheel_left")?;
        let right = model.named("link", "wheel_right")?;
        let [axle, left_y, ..] = left.pose()?;
        let [right_x, right_y, ..] = right.pose()?;
        if axle != right_x || left_y != -right_y || left_y <= 0.0 {
            return Err("drive wheels must mirror each other across the X axis".into());
        }
        let wheel = left.named("collision", "tyre")?.num("geometry/cylinder/radius")?;
        let motor = model.named("joint", "drive_left")?;
        let ticks = motor.sim("encoder")?.sim_num("ticks_per_wheel_revolution")?;

        let bumper = model.named("joint", "front_bumper_slide")?;
        let shell = model.named("link", "front_bumper")?.named("collision", "shell")?;
        let geometry = shell.child("geometry")?;
        if let Some(other) = geometry.elements().find(|e| e.tag() != "cylinder") {
            return Err(format!(
                "{}: a {} is not taken for the bumper's shell, only a cylinder, whose radius is the robot's outline",
                geometry.path,
                other.tag()
            ));
        }
        let radius = shell.num("geometry/cylinder/radius")?;
        let travel = -bumper.num("axis/limit/lower")?;
        let trigger = bumper.sim_num("trigger_displacement")?;
        for (what, value) in [
            ("wheel radius", wheel),
            ("encoder ticks", ticks),
            ("bumper travel", travel),
            ("bumper trigger", trigger),
        ] {
            if !(value > 0.0 && value.is_finite()) {
                return Err(format!("{what} must be positive"));
            }
        }
        if trigger > travel || travel >= radius {
            return Err("bumper trigger and travel must fit inside the shell".into());
        }

        let chassis = model.named("link", "chassis")?;
        let mut cliff = Vec::new();
        let mut lidar = None;
        let mut cap = lidar::Cover::default();
        for sensor in chassis.all("sensor") {
            let [x, y, ..] = sensor.pose()?;
            if sensor.name().starts_with("cliff_") {
                cliff.push([x - axle, y]);
            } else if sensor.name() == "lds" {
                lidar = Some(scanner(&sensor, x - axle, &mut cap)?);
            }
        }

        let (processors, tightly_coupled) = processors(&model)?;
        let board = declaration(&model, "board", &[], None)?.map(|e| {
            e.node.text().map(str::trim).filter(|t| !t.is_empty()).map(str::to_string)
                .ok_or_else(|| format!("{}: empty", e.path))
        }).transpose()?;
        let mechanical = Model::parse(text)?;
        if mechanical.sensors.iter().filter(|s| s.name.starts_with("cliff_")).count() > crate::pins::CLIFF_MAX {
            return Err("at most eight floor sensors".into());
        }
        let wires = wires(&model)?;
        let circuits = circuits(&model)?;
        // What names a processor names one the robot has.
        let missing = |slot: &str| !processors.iter().any(|p| p.name == slot);
        if let Some((signal, (slot, _))) = wires.iter()
            .filter_map(|(signal, wire)| Some((signal, wire.at.split_once(':')?)))
            .find(|(_, (slot, _))| missing(slot))
        {
            return Err(format!("sim:wires: {signal}: there is no processor {slot}"));
        }
        if let Some((slot, circuit)) = circuits.iter().find(|(slot, _)| missing(slot)) {
            return Err(format!("sim:circuits: {}: there is no processor {slot}", circuit.name));
        }
        let station = declaration(&model, "station", &[], None)?.map(|e| {
            let name = e.node.text().map_or("", str::trim);
            let found = sweepersim_robot_catalog::station(name);
            found.map(|s| s.sdf).ok_or_else(|| format!("{}: there is no station {name}", e.path))
        }).transpose()?;
        let pads = charging_pads(&model)?;
        let mut robot = Self {
            station,
            wires,
            circuits,
            power_circuit: None,
            name,
            pitch: std::f64::consts::TAU * wheel / ticks,
            radius,
            shell_x: -axle,
            contacts_ahead_m: pads
                .map(|[left, right]| (left.at[0] + right.at[0]) / 2.0 - axle),
            drive_limits: drive_limits(&model)?,
            mop_attached: mop_says(&model, "attached"),
            cliff,
            lidar,
            cap,
            motor_feedback: model.sim("motor_feedback").ok()
                .map(|e| MotorFeedback::parse(e, mechanical.wheel_motor, &model)).transpose()?,
            switches: model.sim("sensors").and_then(|s| s.sim("switches")).ok()
                .map(Switches::parse).transpose()?,
            charging: crate::sensors::battery::Config::parse(model.node)?.map(|power| {
                Ok::<_, String>(crate::dock::RobotSide {
                    power,
                    receivers: crate::dock::ir_paths::Receivers::parse(model.node)?,
                    pads: pads.ok_or("sim:charging_contacts: needs left and right")?,
                    pad_size: model.sim("sensors")?.sim("charging_contacts")?.sim("size")?.numbers()?,
                })
            }).transpose()?,
            board,
            processors,
            tightly_coupled,
            track: 2.0 * left_y,
            model: mechanical,
        };
        // The S50's board has its figures read and checked with the description.
        if super::board_wired(&robot) && robot.topology() == Topology::Distributed {
            crate::robot_classes::roborock_s50::wiring::pinout::Pinout::resolve(&robot)?;
            robot.power_circuit = robot.charging.is_some()
                .then(|| crate::robot_classes::roborock_s50::wiring::power::PowerCircuit::parse(model.node))
                .transpose()?;
        }
        Ok(robot)
    }
}

/// The scanner `lds`, `forward` of the drive axle. Its blind bins and posts and
/// its cap go into `cap`.
fn scanner(sensor: &Element, forward: f64, cap: &mut lidar::Cover) -> Result<lidar::Sensor, String> {
    let bins = sensor.num("lidar/scan/horizontal/samples")?;
    let hz = sensor.num("update_rate")?;
    if !(hz > 0.0) || bins < 1.0 || bins.fract() != 0.0 {
        return Err("LiDAR needs a positive scan rate and a whole sample count".into());
    }
    for e in sensor.elements().filter(|e| e.node.tag_name().namespace() == Some(SIM)) {
        match e.node.tag_name().name() {
            "blind_bins" => {
                let [first, last] = e.numbers()?;
                if [first, last].iter().any(|b| b.fract() != 0. || !(0.0..bins).contains(b)) {
                    return Err(format!("{}: expected two sample indices in 0..{bins}", e.path));
                }
                cap.fixed.push((first as u64, last as u64));
            }
            "blind_sector_deg" => {
                let [centre, width] = e.numbers()?;
                cap.posts.push((centre.to_radians(), 0.5 * width.to_radians()));
            }
            "cap_radius" => cap.radius = e.number()?,
            "receiver_xy" => cap.receiver = Some(e.numbers()?),
            _ => {}
        }
    }
    // Both are absent on a scanner whose head is not known to
    // have them: the lens then sits on the axis, with no timing.
    let lens = match sensor.sim("lens_offset") {
        Ok(e) => {
            let [radius, degrees] = e.numbers()?;
            if !(0.0..0.05).contains(&radius) {
                return Err("LiDAR lens offset must be under 50 mm".into());
            }
            [radius, degrees.to_radians()]
        }
        Err(_) => [0.0; 2],
    };
    let sector_time = match sensor.sim("sector_time") {
        Ok(e) => e.number()?,
        Err(_) => 0.0,
    };
    if cap.fixed.is_empty() && !cap.posts.is_empty() &&
        (cap.radius <= lens[0] || cap.receiver.is_some_and(|[x, y]| x.hypot(y) >= cap.radius)) {
        return Err("LiDAR transmitter and receiver must lie inside the support circle".into());
    }
    let beam = sensor.sim("beam").ok().map(|e| {
        let beam = lidar::Beam {
            wavelength: e.sim_num("wavelength_nm")?,
            divergence: e.sim_num("divergence_deg")?.to_radians(),
            merge: e.sim_num("merge_step")?,
        };
        let valid = (400.0..=1600.0).contains(&beam.wavelength)
            && (0.0..0.1).contains(&beam.divergence)
            && (0.0..1.0).contains(&beam.merge);
        valid.then_some(beam).ok_or_else(|| {
            format!("{}: expected a wavelength of 400..1600 nm, a divergence under 5.7 degrees and a merge step under 1", e.path)
        })
    });
    // A beam of no divergence is the line.
    let beam = beam.transpose()?.filter(|b| b.divergence > 0.0);
    if !(0.0..0.01).contains(&sector_time) {
        return Err("LiDAR sector time must be under 10 ms".into());
    }
    let noise = match sensor.sim("range_noise") {
        Ok(e) => {
            // In millimetres, and millimetres for each metre.
            let part = |tag: &str| -> Result<[f64; 2], String> {
                let part = e.sim(tag)?;
                let values: [f64; 2] = part.numbers()?;
                if values.iter().any(|v| !(0.0..100.0).contains(v)) {
                    return Err(format!("{}: expected two figures from 0 to 100", part.path));
                }
                Ok(values.map(|v| v / 1000.0))
            };
            lidar::RangeNoise { ray: part("ray_mm")?, turn: part("turn_mm")? }
        }
        Err(_) => lidar::RangeNoise::default(),
    };
    Ok(lidar::Sensor {
        enabled: true,
        forward,
        range: sensor.num("lidar/range/max")?,
        range_min: sensor.num("lidar/range/min")?,
        hz,
        bins: bins as u64,
        lens,
        sector_time,
        beam,
        noise,
    })
}

/// The two contacts of `sim:charging_contacts`, where the description gives both.
fn charging_pads(model: &Element) -> Result<Option<[crate::dock::Contact; 2]>, String> {
    let Ok(pads) = model.sim("sensors").and_then(|s| s.sim("charging_contacts")) else { return Ok(None) };
    let (Ok(left), Ok(right)) = (pads.sim("left"), pads.sim("right")) else { return Ok(None) };
    let contact = |e: Element| {
        let parsed = crate::dock::Contact::parse(e.node.text().unwrap_or_default());
        parsed.ok_or_else(|| format!("{}: expected x y z, and a yaw for an upright contact", e.path))
    };
    Ok(Some([contact(left)?, contact(right)?]))
}

/// Whether `sim:mop_module` says `tag` is true.
fn mop_says(model: &Element, tag: &str) -> bool {
    model.sim("cleaning_mechanisms")
        .and_then(|tools| tools.sim("mop_module"))
        .and_then(|mop| mop.sim(tag))
        .is_ok_and(|v| v.node.text().is_some_and(|t| t.trim() == "true"))
}

/// The main brush that sweeps: a drawing takes its place and width.
fn main_brush(model: &Element) -> Option<crate::session::MainBrush> {
    let tools = model.sim("cleaning_mechanisms").ok()?;
    let covered = mop_says(model, "attached") && mop_says(model, "disables_main_brush");
    let brush = tools.sim("main_brush").ok().filter(|_| !covered)?;
    let positive = |tag| brush.sim_num(tag).ok().filter(|n| *n > 0.0);
    Some(crate::session::MainBrush {
        position: brush.sim("position").ok()?.numbers().ok()?,
        width: positive("width")?,
        rpm: positive("rpm")?,
    })
}

/// The side brushes: one of `sim:side_brush`, or a pair of `sim:side_brushes`.
/// Without `sim:blades` a brush has three, one of them ahead.
fn side_brushes(model: &Element) -> Result<Vec<crate::session::SideBrush>, String> {
    let Ok(tools) = model.sim("cleaning_mechanisms") else { return Ok(Vec::new()) };
    let mut brushes = Vec::new();
    for brush in ["side_brush", "side_brushes"].iter().filter_map(|tag| tools.sim(tag).ok()) {
        let positive = |tag| brush.sim_num(tag).ok().filter(|n| *n > 0.0);
        let (Some(sweep_radius), Some(rpm_normal), Some(rpm_wall_follow)) =
            (positive("sweep_radius"), positive("rpm_normal"), positive("rpm_wall_follow"))
        else {
            continue;
        };
        let blades = match brush.sim("blades") {
            Ok(item) => {
                let n = item.number()?;
                if n.fract() != 0.0 || !(1.0..=crate::view::BLADES as f64).contains(&n) {
                    return Err(format!("{}: a side brush has 1 to {} blades", item.path, crate::view::BLADES));
                }
                n as u8
            }
            Err(_) => 3,
        };
        let blade_yaw = brush.sim("blade_yaw").map_or(Ok(0.0), |item| item.number())?;
        for place in ["position", "left_position", "right_position"] {
            if let Some(position) = brush.sim(place).ok().and_then(|p| p.numbers().ok()) {
                brushes.push(crate::session::SideBrush {
                    position, sweep_radius, rpm_normal, rpm_wall_follow, blades, blade_yaw,
                });
            }
        }
    }
    Ok(brushes)
}

/// The two speed limits of `sim:actuators_and_dynamics`, where it gives both.
fn drive_limits(model: &Element) -> Result<Option<[f64; 2]>, String> {
    let Ok(drives) = model.sim("actuators_and_dynamics") else { return Ok(None) };
    let figure = |tag: &str| match drives.sim(tag) {
        Ok(element) => element.number().map(Some),
        Err(_) => Ok(None),
    };
    Ok(figure("max_linear_velocity_firmware")?.zip(figure("max_angular_velocity")?).map(|(v, w)| [v, w]))
}

/// `sim:wires`: one `sim:wire` for each signal.
fn wires(model: &Element) -> Result<std::collections::BTreeMap<String, Wire>, String> {
    let wire: (&str, &[&str]) = ("wire", &["signal", "active"]);
    let mut all = std::collections::BTreeMap::new();
    let Some(list) = declaration(model, "wires", &[], Some(wire))? else { return Ok(all) };
    for item in list.elements() {
        let signal = item.node.attribute("signal").ok_or_else(|| format!("{}: needs signal", item.path))?;
        let at = item.node.text().unwrap_or_default().trim().to_string();
        let active_high = match item.node.attribute("active") {
            None => None,
            Some("high") => Some(true),
            Some("low") => Some(false),
            _ => return Err(format!("{}: expected active high or low", item.path)),
        };
        if all.insert(signal.to_string(), Wire { at, active_high }).is_some() {
            return Err(format!("{}: {signal} is wired twice", item.path));
        }
    }
    Ok(all)
}

/// `sim:circuits`: one `sim:circuit` for each part beside a processor.
fn circuits(model: &Element) -> Result<Vec<(String, sweepersim_worker_link::circuit::Circuit)>, String> {
    let circuit: (&str, &[&str]) = ("circuit", &["processor"]);
    let Some(list) = declaration(model, "circuits", &[], Some(circuit))? else { return Ok(Vec::new()) };
    list.elements()
        .map(|item| {
            let slot = item.node.attribute("processor").ok_or_else(|| format!("{}: needs processor", item.path))?;
            let line = item.node.text().unwrap_or_default();
            let circuit: sweepersim_worker_link::circuit::Circuit = line.trim().parse().map_err(|e| format!("{}: {e}", item.path))?;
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

/// First parts of the engine's own channel and signal names, and its two
/// domains: events are filed by that part, so no slot may be called so.
const TAKEN: [&str; 8] = ["motor", "navigation", "panel", "lidar", "sense", "link", "world", "engine"];

/// `sim:profile`, `sim:board` or `sim:processors`, read strictly: given at
/// most once, with no attribute or child element it does not define, so that
/// a misspelling is an error and not something left out.
fn declaration<'a, 'input>(
    model: &Element<'a, 'input>, tag: &str, attributes: &[&str], child: Option<(&str, &[&str])>,
) -> Result<Option<Element<'a, 'input>>, String> {
    fn check(e: &Element, attributes: &[&str], child: Option<(&str, &[&str])>) -> Result<(), String> {
        if let Some(a) = e.node.attributes().iter().find(|a| !attributes.contains(&a.name())) {
            return Err(format!("{}: unknown attribute {}", e.path, a.name()));
        }
        for item in e.elements() {
            match child {
                Some((name, allowed)) if item.tag() == name && item.node.tag_name().namespace() == Some(SIM) => {
                    check(&item, allowed, None)?;
                }
                _ => return Err(format!("{}: unknown element {}", e.path, item.tag())),
            }
        }
        Ok(())
    }
    let mut found = model.node.children()
        .filter(|n| n.tag_name().namespace() == Some(SIM) && n.tag_name().name() == tag)
        .map(|n| model.at(n, &format!("sim:{tag}")));
    let Some(first) = found.next() else { return Ok(None) };
    if found.next().is_some() {
        return Err(format!("{}: given twice", first.path));
    }
    check(&first, attributes, child)?;
    Ok(Some(first))
}

/// `sim:processors`: the processors and whether they are tightly coupled.
fn processors(model: &Element) -> Result<(Vec<ProcessorSpec>, Option<bool>), String> {
    let processor: (&str, &[&str]) = ("processor", &["name", "chip", "role", "linux"]);
    let list = declaration(model, "processors", &["tightly_coupled"], Some(processor))?
        .ok_or(ADD_PROCESSORS)?;
    let flag = |e: &Element, name: &str, value: Option<&str>| match value {
        Some("true") => Ok(true),
        Some("false") => Ok(false),
        _ => Err(format!("{}: {name} must be true or false", e.path)),
    };
    let tightly_coupled = match list.node.attribute("tightly_coupled") {
        Some("unknown") => None,
        value => Some(flag(&list, "tightly_coupled", value)?),
    };
    let mut all: Vec<ProcessorSpec> = Vec::new();
    for item in list.elements() {
        let text = |name: &str| {
            item.node.attribute(name).filter(|v| !v.is_empty())
                .ok_or_else(|| format!("{}: needs {name}", item.path))
        };
        let name = text("name")?;
        if !name.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b"_-".contains(&b)) {
            return Err(format!("{}: {name:?}: a name is made of a-z, 0-9, _ and -", item.path));
        }
        if TAKEN.contains(&name) {
            return Err(format!("{}: {name:?} is one of the engine's own names", item.path));
        }
        if all.iter().any(|p| p.name == name) {
            return Err(format!("{}: {name:?} must be unique", item.path));
        }
        all.push(ProcessorSpec {
            name: name.into(),
            chip: text("chip")?.into(),
            role: match text("role")? {
                "motion" => Role::Motion,
                "navigation" => Role::Navigation,
                "both" => Role::Both,
                "neither" => Role::Neither,
                _ => return Err(format!("{}: role must be motion, navigation, both or neither", item.path)),
            },
            linux: match item.node.attribute("linux") {
                None => false,
                value => flag(&item, "linux", value)?,
            },
        });
    }
    let count = |role| all.iter().filter(|p| p.role == role).count();
    if !matches!([count(Role::Navigation), count(Role::Motion), count(Role::Both)], [1, 1, 0] | [0, 0, 1]) {
        return Err(format!("{}: one navigation and one motion processor, or one with role both", list.path));
    }
    Ok((all, tightly_coupled))
}

/// The `sim:position` of every `sim:docking_ir_system` receiver; none without
/// one.
fn dock_receivers(model: &Element) -> Result<Vec<[f64; 3]>, String> {
    let Ok(list) = model.sim("sensors").and_then(|s| s.sim("docking_ir_system")).and_then(|s| s.sim("receivers")) else {
        return Ok(Vec::new());
    };
    list.elements().map(|receiver| receiver.sim("position")?.numbers()).collect()
}

/// `sim:floor_friction`: named surfaces with static and kinetic friction.
pub(super) fn floor_friction(model: &Element) -> Result<Vec<(String, [f64; 2])>, String> {
    let mut surfaces = Vec::new();
    for surface in model.sim("floor_friction")?.elements() {
        surfaces.push((
            surface.tag().to_string(),
            [surface.sim_num("mu_static")?, surface.sim_num("mu_kinetic")?],
        ));
    }
    Ok(surfaces)
}

impl Qmc {
    pub(super) fn parse(sensor: &Element, chip: &Element) -> Result<Self, String> {
        let values = chip.sim("trim")?.numbers::<3>()?;
        if values[0] != 0.0 || values.iter().any(|v| v.fract() != 0.0 || !(-32.0..=31.0).contains(v)) {
            return Err(format!("{}: expected zero and two signed six-bit coefficients", chip.path));
        }
        let c = chip.sim("characteristics")?;
        let whole = |tag: &str| -> Result<u32, String> {
            let e = c.sim(tag)?;
            e.node.text().and_then(|s| s.trim().parse().ok()).filter(|&v| v > 0)
                .ok_or_else(|| format!("{}: expected a positive whole number", e.path))
        };
        let noise_rms_ut = c.sim("noise_rms_ut")?.numbers()?;
        let counts_per_ut = c.sim("counts_per_ut")?.numbers()?;
        let offset_limit_ut = c.sim_num("offset_limit_ut")?;
        if noise_rms_ut.iter().any(|&v| v <= 0.0) || counts_per_ut.iter().any(|&v| v <= 0.0)
            || offset_limit_ut < 0.0
        {
            return Err(format!("{}: expected positive noise and gains and a nonnegative offset limit", c.path));
        }
        Ok(Self {
            trim: values.map(|v| v as i8),
            seed: sensor.sim("noise_seed")?.noise_seed()?,
            noise_rms_ut,
            offset_limit_ut,
            counts_per_ut,
            self_test_ut: c.sim("self_test_ut")?.numbers()?,
            trim_step: c.sim_num("trim_step")?,
            self_test_us: whole("self_test_us")?,
            min_mv: whole("min_mv")?,
        })
    }
}

impl Model {
    pub fn parse(text: &str) -> Result<Self, String> {
        let document = Document::parse(text).map_err(|e| e.to_string())?;
        let model = Element::root(Element::root(document.root_element()).child("model")?.node);
        let name = model.name().to_string();

        let mut links = Vec::new();
        for link in model.all("link") {
            if links.iter().any(|l: &Link| l.name == link.name()) {
                return Err(format!("{}: duplicate name", link.path));
            }
            links.push(Link::parse(&link)?);
        }
        let find = |element: &Element, tag: &str| -> Result<usize, String> {
            let at = element.child(tag)?;
            let name = at.node.text().unwrap_or_default().trim();
            links
                .iter()
                .position(|l| l.name == name)
                .ok_or_else(|| format!("{}: no link named {name:?}", at.path))
        };

        let mut joints = Vec::new();
        for joint in model.all("joint") {
            if joints.iter().any(|j: &Joint| j.name == joint.name()) {
                return Err(format!("{}: duplicate name", joint.path));
            }
            let (parent, child) = (find(&joint, "parent")?, find(&joint, "child")?);
            joints.push(Joint::parse(&joint, parent, child, &links[child])?);
        }
        let root = tree_root(&links, &joints).map_err(|e| format!("model {name}: {e}"))?;
        if root != 0 {
            return Err(format!("model {name}: the root link must come first"));
        }

        let mut sensors = Vec::new();
        for (index, link) in model.all("link").enumerate() {
            for sensor in link.all("sensor") {
                sensors.push(Sensor::parse(&sensor, index)?);
            }
        }

        // The physics reads each as a ray down to the floor, four of them.
        let floor = sensors.iter().filter(|s: &&Sensor| s.name.starts_with("cliff_"));
        if let Some(other) = floor.clone().find(|s| s.kind != "lidar") {
            return Err(format!("{} is a {}: a floor sensor is a ray sensor (type lidar)", other.name, other.kind));
        }
        if floor.count() > 4 {
            return Err("a robot has at most four floor sensors (names starting cliff_)".into());
        }

        // The parts the dynamics drives or reads by name.
        let joint = |name: &str, kind: JointKind| -> Result<(Element, &Joint), String> {
            let element = model.named("joint", name)?;
            match joints.iter().find(|j| j.name == name) {
                Some(joint) if joint.kind == kind => Ok((element, joint)),
                _ => Err(format!("{}: must be {}", element.path, format!("{kind:?}").to_lowercase())),
            }
        };
        joint("caster_swivel", JointKind::Revolute)?;
        let (bumper, bumper_joint) = joint("front_bumper_slide", JointKind::Prismatic)?;
        let bumper_trigger = bumper.sim_num("trigger_displacement")?;
        let bumper_coverage = bumper.sim_num("angular_coverage_rad")?;
        if !(bumper_coverage > 0.0 && bumper_coverage <= std::f64::consts::TAU + 1e-6) {
            return Err(format!("{}/sim:angular_coverage_rad: must be within (0, 2π]", bumper.path));
        }
        let bumper_switches = [
            bumper.sim("left_switch_angle_range")?.numbers()?,
            bumper.sim("right_switch_angle_range")?.numbers()?,
        ];
        let shell = &links[bumper_joint.child];
        if !shell.collisions.iter().any(|c| c.name == "shell" && matches!(c.shape, Shape::Cylinder { .. })) {
            return Err(format!("link {}: needs a cylinder collision named shell", shell.name));
        }
        let mut wheel_drop_trigger = [0.0; 2];
        let mut encoder_ticks = [0.0; 2];
        let mut encoder_rate = [None; 2];
        for (i, side) in ["left", "right"].into_iter().enumerate() {
            let (suspension, _) = joint(&format!("suspension_{side}"), JointKind::Prismatic)?;
            wheel_drop_trigger[i] = suspension.sim_num("wheel_drop_switch_trigger")?;
            let (drive, motor) = joint(&format!("drive_{side}"), JointKind::Revolute)?;
            encoder_ticks[i] = drive.sim("encoder")?.sim_num("ticks_per_wheel_revolution")?;
            encoder_rate[i] = drive.sim("encoder")?.sim("sample_rate_hz").ok().map(|e| e.number()).transpose()?;
            drive.sim("rotor_inertia")?;
            if !(motor.effort > Some(0.0) && motor.damping > 0.0) {
                return Err(format!("{}: a drive needs a positive effort and damping", drive.path));
            }
            let wheel = &links[motor.child];
            match wheel.collisions.iter().find(|c| c.name == "tyre") {
                Some(Collision { shape: Shape::Cylinder { .. }, .. }) => {}
                _ => return Err(format!("link {}: needs a cylinder collision named tyre", wheel.name)),
            }
        }
        let lds_cap_trigger = match model.named("joint", "lds_cap_press") {
            Ok(_) => Some(joint("lds_cap_press", JointKind::Prismatic)?.0.sim_num("trigger_displacement")?),
            Err(_) => None,
        };

        let profile = match declaration(&model, "profile", &[], None)? {
            Some(e) => e.node.text().and_then(|t| t.trim().parse().ok())
                .ok_or_else(|| format!("{}: expected a whole number", e.path))?,
            None => 0,
        };

        Ok(Self {
            name,
            profile,
            links,
            joints,
            sensors,
            bumper_trigger,
            bumper_coverage,
            bumper_switches,
            wheel_drop_trigger,
            wheel_motor: model.sim("wheel_motor").ok().map(WheelMotor::parse).transpose()?,
            encoder_ticks,
            encoder_rate,
            dock_receivers: dock_receivers(&model)?,
            main_brush: main_brush(&model),
            side_brushes: side_brushes(&model)?,
            lds_cap_trigger,
            floor_friction: floor_friction(&model)?,
        })
    }
}

/// The link that is no joint's child, after checking that the joints join
/// all links into one tree.
pub(super) fn tree_root(links: &[Link], joints: &[Joint]) -> Result<usize, String> {
    let mut parent = vec![None; links.len()];
    for joint in joints {
        if joint.parent == joint.child || parent[joint.child].replace(joint.parent).is_some() {
            return Err(format!("link {} has more than one parent", links[joint.child].name));
        }
    }
    let mut roots = (0..links.len()).filter(|&i| parent[i].is_none());
    let (Some(root), None) = (roots.next(), roots.next()) else {
        return Err("the joints must join all links into one tree".into());
    };
    for start in 0..links.len() {
        let (mut at, mut hops) = (start, 0);
        while let Some(up) = parent[at] {
            (at, hops) = (up, hops + 1);
            if hops > links.len() {
                return Err(format!("link {} is part of a loop", links[start].name));
            }
        }
    }
    Ok(root)
}

impl Link {
    pub(super) fn parse(link: &Element) -> Result<Self, String> {
        let inertial = link.child("inertial")?;
        let moments = inertial.child("inertia")?;
        for product in ["ixy", "ixz", "iyz"] {
            if let Some(value) = moments.optional(product)? {
                if value != 0.0 {
                    return Err(format!("{}/{product}: products of inertia are not supported", moments.path));
                }
            }
        }
        let mass = inertial.num("mass")?;
        let inertia = [moments.num("ixx")?, moments.num("iyy")?, moments.num("izz")?];
        if !(mass > 0.0) || inertia.iter().any(|i| !(*i > 0.0)) {
            return Err(format!("{}: mass and inertia must be positive", inertial.path));
        }
        let mut collisions = Vec::new();
        for collision in link.all("collision") {
            let geometry = collision.child("geometry")?;
            let shape = geometry.elements().next().ok_or_else(|| format!("{}: empty", geometry.path))?;
            let shape = match shape.tag() {
                "cylinder" => Shape::Cylinder {
                    radius: shape.num("radius")?,
                    length: shape.num("length")?,
                },
                "sphere" => Shape::Sphere { radius: shape.num("radius")? },
                "box" => Shape::Box { size: shape.child("size")?.numbers()? },
                _ => return Err(format!("{}: unsupported shape", shape.path)),
            };
            let size = match shape {
                Shape::Cylinder { radius, length } => [radius, length, 1.0],
                Shape::Sphere { radius } => [radius; 3],
                Shape::Box { size } => size,
            };
            if size.iter().any(|s| !(*s > 0.0)) {
                return Err(format!("{}: dimensions must be positive", geometry.path));
            }
            collisions.push(Collision {
                name: collision.name().to_string(),
                pose: collision.pose()?,
                shape,
                mu: collision.optional("surface/friction/ode/mu")?.unwrap_or(1.0),
            });
        }
        Ok(Self {
            name: link.name().to_string(),
            pose: link.pose()?,
            mass,
            inertial: inertial.pose()?,
            inertia,
            collisions,
        })
    }
}

impl Joint {
    pub(super) fn parse(joint: &Element, parent: usize, child: usize, link: &Link) -> Result<Self, String> {
        let kind_name = joint.node.attribute("type").unwrap_or_default();
        let kind = match kind_name {
            "revolute" | "continuous" => JointKind::Revolute,
            "prismatic" => JointKind::Prismatic,
            "fixed" => JointKind::Fixed,
            other => return Err(format!("{}: unsupported joint type {other:?}", joint.path)),
        };
        // The joint frame sits in the child link's frame; the axis is given
        // in the joint frame unless it says it is in the model frame.
        let pose = joint.pose()?;
        let frame = rotation(link.pose);
        let offset = rotate(&frame, [pose[0], pose[1], pose[2]]);
        let origin = std::array::from_fn(|i| link.pose[i] + offset[i]);
        let mut axis = [0.0; 3];
        let mut limits = None;
        if kind != JointKind::Fixed {
            let xyz = joint.child("axis/xyz")?;
            let local: [f64; 3] = xyz.numbers()?;
            let length = local.iter().map(|v| v * v).sum::<f64>().sqrt();
            if !(length > 0.0) {
                return Err(format!("{}: the axis must not be zero", xyz.path));
            }
            let local = local.map(|v| v / length);
            axis = match xyz.node.attribute("expressed_in") {
                None | Some("") => rotate(&frame, rotate(&rotation(pose), local)),
                Some("__model__") => local,
                Some(other) => return Err(format!("{}: unsupported frame {other:?}", xyz.path)),
            };
            let range = [joint.optional("axis/limit/lower")?, joint.optional("axis/limit/upper")?];
            limits = match (kind, range) {
                // A continuous joint ignores its limits.
                _ if kind_name == "continuous" => None,
                // SDF's ±1e16 is no limit. A finite range, a multi-turn one
                // included, limits the joint: its coordinate counts turns.
                (JointKind::Revolute, [Some(lo), Some(hi)]) if lo <= -UNLIMITED && hi >= UNLIMITED => None,
                (JointKind::Revolute, [None, None]) => None,
                (_, [Some(lo), Some(hi)]) if lo <= 0.0 && 0.0 <= hi => Some([lo, hi]),
                _ => {
                    return Err(format!(
                        "{}/axis/limit: needs a lower and an upper limit around the model pose",
                        joint.path
                    ))
                }
            };
        }
        let rotor_inertia = match joint.sim("rotor_inertia") {
            Ok(element) => element.number()?,
            Err(_) => 0.0,
        };
        if rotor_inertia < 0.0 {
            return Err(format!("{}/sim:rotor_inertia: must not be negative", joint.path));
        }
        let dynamics = |tag: &str| -> Result<f64, String> {
            let value = joint.optional(&format!("axis/dynamics/{tag}"))?.unwrap_or(0.0);
            if value < 0.0 && tag != "spring_reference" {
                return Err(format!("{}/axis/dynamics/{tag}: must not be negative", joint.path));
            }
            Ok(value)
        };
        Ok(Self {
            name: joint.name().to_string(),
            kind,
            parent,
            child,
            origin,
            axis,
            limits,
            effort: joint.optional("axis/limit/effort")?,
            velocity: joint.optional("axis/limit/velocity")?,
            damping: dynamics("damping")?,
            friction: dynamics("friction")?,
            spring_stiffness: dynamics("spring_stiffness")?,
            spring_reference: dynamics("spring_reference")?,
            rotor_inertia,
        })
    }
}

impl Sensor {
    pub(super) fn parse(sensor: &Element, link: usize) -> Result<Self, String> {
        let lidar = match sensor.child("lidar") {
            Ok(lidar) => {
                let samples = lidar.num("scan/horizontal/samples")?;
                if samples < 1.0 || samples.fract() != 0.0 || samples > f64::from(u32::MAX) {
                    return Err(format!("{}/scan/horizontal/samples: expected a whole number", lidar.path));
                }
                Some(LidarScan {
                    samples: samples as u32,
                    angles: [
                        lidar.num("scan/horizontal/min_angle")?,
                        lidar.num("scan/horizontal/max_angle")?,
                    ],
                    range: [lidar.num("range/min")?, lidar.num("range/max")?],
                })
            }
            Err(_) => None,
        };
        let imu = match sensor.child("imu") {
            Ok(imu) => {
                let axes = |group: &str, tag: &str| -> Result<[f64; 3], String> {
                    let mut values = [0.0; 3];
                    for (value, axis) in values.iter_mut().zip(["x", "y", "z"]) {
                        *value = imu.optional(&format!("{group}/{axis}/noise/{tag}"))?.unwrap_or(0.0);
                    }
                    Ok(values)
                };
                let noise_enabled = match imu.sim("noise_enabled") {
                    Ok(flag) => flag.boolean()?,
                    Err(_) => false,
                };
                let vibration = match sensor.sim("vibration") {
                    Ok(block) => {
                        let rms = |tag: &str| -> Result<f64, String> {
                            let value = block.sim_num(tag)?;
                            if value < 0.0 {
                                return Err(format!("{}/sim:{tag}: must not be negative", block.path));
                            }
                            Ok(value)
                        };
                        Vibration {
                            enabled: block.sim("enabled")?.boolean()?,
                            active_rms: rms("active_rms")?,
                            rest_rms: rms("rest_rms")?,
                        }
                    }
                    Err(_) => Vibration::default(),
                };
                let seed = match sensor.sim("noise_seed") {
                    Ok(element) => element.noise_seed()?,
                    Err(_) => IMU_SEED,
                };
                Some(ImuNoise {
                    gyro_stddev: axes("angular_velocity", "stddev")?,
                    gyro_bias_stddev: axes("angular_velocity", "bias_stddev")?,
                    accel_stddev: axes("linear_acceleration", "stddev")?,
                    accel_bias_stddev: axes("linear_acceleration", "bias_stddev")?,
                    gyro_drift: axes("angular_velocity", "dynamic_bias_stddev")?,
                    gyro_drift_time: axes("angular_velocity", "dynamic_bias_correlation_time")?,
                    accel_drift: axes("linear_acceleration", "dynamic_bias_stddev")?,
                    accel_drift_time: axes("linear_acceleration", "dynamic_bias_correlation_time")?,
                    noise_enabled,
                    vibration,
                    seed,
                })
            }
            Err(_) => None,
        };
        let sim = |tag: &str| sensor.sim(tag).ok().map(|e| e.number()).transpose();
        let wall = sensor.sim("adc_response").ok().map(|e| WallResponse::parse(&e)).transpose()?;
        Ok(Self {
            name: sensor.name().to_string(),
            kind: sensor.node.attribute("type").unwrap_or_default().to_string(),
            link,
            pose: sensor.pose()?,
            update_rate: sensor.optional("update_rate")?,
            lidar,
            imu,
            qmc: sensor.sim("qmc").ok().map(|chip| Qmc::parse(sensor, &chip)).transpose()?,
            threshold: sim("threshold_trigger")?,
            fov: sim("fov_rad")?,
            wall,
        })
    }
}

impl WallResponse {
    pub(super) fn parse(response: &Element) -> Result<Self, String> {
        let whole = |tag: &str, max: f64| -> Result<u32, String> {
            let e = response.sim(tag)?;
            let n = e.number()?;
            if n < 0.0 || n > max || n.fract() != 0.0 {
                return Err(format!("{}: expected a whole number up to {max}", e.path));
            }
            Ok(n as u32)
        };
        let counts_element = response.sim("counts")?;
        let counts = counts_element.numbers::<12>()?;
        if counts.windows(2).any(|p| p[0] <= p[1]) || counts.iter().any(|c| !(0.0..=4096.0).contains(c)) {
            return Err(format!("{}: expected falling counts within 0 to 4096", counts_element.path));
        }
        let spacing = response.sim_num("knot_spacing_mm")?;
        if spacing <= 0.0 {
            return Err(format!("{}: must be positive", response.sim("knot_spacing_mm")?.path));
        }
        Ok(Self {
            counts,
            spacing,
            miss: whole("miss_counts", 4095.0)? as u16,
            near: whole("near_counts", 4095.0)? as u16,
            edge_radius: match response.sim("edge_radius") {
                Ok(e) => {
                    let r = e.number()?;
                    if !(r > 0.0 && r.is_finite()) {
                        return Err(format!("{}: must be positive", e.path));
                    }
                    Some(r)
                }
                Err(_) => None,
            },
        })
    }
}

// ── SDF access ──────────────────────────────────────────────────────
// Errors name the element by its path from the model, such as
// `joint drive_left/axis/limit/effort`.

#[derive(Clone)]
pub(super) struct Element<'a, 'input> {
    pub(super) node: Node<'a, 'input>,
    pub(super) path: String,
}

impl<'a, 'input> Element<'a, 'input> {
    pub(super) fn root(node: Node<'a, 'input>) -> Self {
        Self {
            node,
            path: String::new(),
        }
    }

    pub(super) fn tag(&self) -> &'a str {
        self.node.tag_name().name()
    }

    pub(super) fn name(&self) -> &'a str {
        self.node.attribute("name").unwrap_or_default()
    }

    pub(super) fn at(&self, node: Node<'a, 'input>, label: &str) -> Self {
        let path = if self.path.is_empty() {
            label.to_string()
        } else {
            format!("{}/{label}", self.path)
        };
        Self { node, path }
    }

    pub(super) fn elements(&self) -> impl Iterator<Item = Element<'a, 'input>> + '_ {
        self.node
            .children()
            .filter(|n| n.is_element())
            .map(|n| self.at(n, n.tag_name().name()))
    }

    /// Children in the SDF namespace with this tag.
    pub(super) fn all(&self, tag: &'static str) -> impl Iterator<Item = Element<'a, 'input>> + '_ {
        self.node
            .children()
            .filter(move |n| {
                n.is_element() && n.tag_name().namespace().is_none() && n.tag_name().name() == tag
            })
            .map(move |n| self.at(n, &format!("{tag} {}", n.attribute("name").unwrap_or_default())))
    }

    pub(super) fn named(&self, tag: &'static str, name: &str) -> Result<Self, String> {
        self.all(tag)
            .find(|e| e.name() == name)
            .ok_or_else(|| format!("{}: missing", self.at(self.node, &format!("{tag} {name}")).path))
    }

    /// Follow a `/`-separated path of unnamed SDF children.
    pub(super) fn child(&self, path: &str) -> Result<Self, String> {
        let mut here = self.clone();
        for tag in path.split('/') {
            let next = here.node.children().find(|n| {
                n.is_element() && n.tag_name().namespace().is_none() && n.tag_name().name() == tag
            });
            here = match next {
                Some(node) => here.at(node, tag),
                None => return Err(format!("{}: missing", here.at(here.node, tag).path)),
            };
        }
        Ok(here)
    }

    /// A child in the simulator's own namespace.
    pub(super) fn sim(&self, tag: &str) -> Result<Self, String> {
        let label = format!("sim:{tag}");
        self.node
            .children()
            .find(|n| {
                n.is_element() && n.tag_name().namespace() == Some(SIM) && n.tag_name().name() == tag
            })
            .map(|n| self.at(n, &label))
            .ok_or_else(|| format!("{}: missing", self.at(self.node, &label).path))
    }

    pub(super) fn noise_seed(&self) -> Result<u64, String> {
        let text = self.node.text().unwrap_or_default().trim();
        match text.strip_prefix("0x") {
            Some(hex) => u64::from_str_radix(hex, 16),
            None => text.parse(),
        }
        .map_err(|_| format!("{}: expected a whole number or 0x and hex digits", self.path))
    }

    pub(super) fn number(&self) -> Result<f64, String> {
        self.node
            .text()
            .and_then(|t| t.trim().parse().ok())
            .filter(|n: &f64| n.is_finite())
            .ok_or_else(|| format!("{}: expected a number", self.path))
    }

    pub(super) fn num(&self, path: &str) -> Result<f64, String> {
        self.child(path)?.number()
    }

    /// `true` or `false`.
    pub(super) fn boolean(&self) -> Result<bool, String> {
        match self.node.text().map(str::trim) {
            Some("true") => Ok(true),
            Some("false") => Ok(false),
            _ => Err(format!("{}: expected true or false", self.path)),
        }
    }

    pub(super) fn sim_num(&self, tag: &str) -> Result<f64, String> {
        self.sim(tag)?.number()
    }

    /// A number that may be absent, but must be well formed when present.
    pub(super) fn optional(&self, path: &str) -> Result<Option<f64>, String> {
        match self.child(path) {
            Ok(element) => element.number().map(Some),
            Err(_) => Ok(None),
        }
    }

    /// Exactly `N` numbers separated by white space.
    pub(super) fn numbers<const N: usize>(&self) -> Result<[f64; N], String> {
        let mut values = [0.0; N];
        let mut words = self.node.text().unwrap_or_default().split_ascii_whitespace();
        for value in &mut values {
            *value = words
                .next()
                .and_then(|w| w.parse().ok())
                .filter(|n: &f64| n.is_finite())
                .ok_or_else(|| format!("{}: expected {N} numbers", self.path))?;
        }
        match words.next() {
            Some(_) => Err(format!("{}: expected {N} numbers", self.path)),
            None => Ok(values),
        }
    }

    /// `<pose>x y z roll pitch yaw</pose>`, or the origin when absent. Only
    /// the default frames are read: a link's pose in the model frame, a
    /// joint's in its child link's, anything else's in its link's. A pose
    /// in another frame, or in degrees, is refused.
    pub(super) fn pose(&self) -> Result<[f64; 6], String> {
        let Ok(pose) = self.child("pose") else {
            return Ok([0.0; 6]);
        };
        if let Some(frame) = pose.node.attribute("relative_to").filter(|f| !f.is_empty()) {
            return Err(format!("{}: relative_to {frame:?} is not supported", pose.path));
        }
        if pose.node.attribute("degrees").is_some_and(|d| d.trim() == "true") {
            return Err(format!("{}: degrees are not supported", pose.path));
        }
        let mut values = [0.0; 6];
        let mut words = pose.node.text().unwrap_or_default().split_ascii_whitespace();
        for value in &mut values {
            *value = words
                .next()
                .and_then(|w| w.parse().ok())
                .filter(|n: &f64| n.is_finite())
                .ok_or_else(|| format!("{}: expected six numbers", pose.path))?;
        }
        match words.next() {
            Some(_) => Err(format!("{}: expected six numbers", pose.path)),
            None => Ok(values),
        }
    }
}
