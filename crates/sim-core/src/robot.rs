// SPDX-License-Identifier: Apache-2.0
//! Robot models. One SDF 1.9 file per robot in `robots/` is the source of
//! truth: links with their inertia, joints with their springs and motor
//! limits, sensors, and `sim:` elements for what SDF has no place for. The
//! model frame is the geometric centre of the shell at floor level, +X
//! forward, +Y left, +Z up.
//!
//! [`Model`] keeps the full description for the 3D dynamics. [`Robot`]
//! adds the few figures the rest of the engine reads directly, expressed
//! relative to the drive axle.
//!
//! All four models of `robots/` are built in; the Roborock S50 is the
//! default. `--robot ID|FILE` or `S50_ROBOT` (same syntax, the command line
//! wins) selects the model for the whole process; see [`resolve_value`].

use super::lidar;
use roxmltree::{Document, Node};
use std::ffi::{OsStr, OsString};
use std::path::Path;
use std::sync::OnceLock;

const BUILT_IN: &str = include_str!("../../../robots/roborock-s50.sdf");
const SIM: &str = "urn:iot-liberator:sim";
/// A joint limit at least this large stands for no limit: SDF writes an
/// unlimited axis as ±1e16.
const UNLIMITED: f64 = 1e15;

#[derive(Clone, Debug)]
pub struct Robot {
    #[allow(dead_code)]
    pub name: String,
    /// Rim travel per encoder pulse of the left drive wheel, m: the unit of
    /// the firmware's speed command.
    pub pitch: f64,
    /// Radius of the circular shell with its bumper released, m, and its
    /// centre ahead of the axle midpoint.
    pub radius: f64,
    pub shell_x: f64,
    /// Distance between the two tyre planes, m.
    pub track: f64,
    /// Floor sensor centres relative to the axle, in model order.
    pub cliff: Vec<[f64; 2]>,
    /// Absent on robots without a laser turret.
    pub lidar: Option<lidar::Sensor>,
    /// Opaque supports fixed to the chassis, independent of scanner spin.
    pub(crate) cap: lidar::Cover,
    /// Current sense and fan tachometer, only on boards that specify them.
    pub motor_feedback: Option<MotorFeedback>,
    /// Board contacts for the two suspension joints, scanner cap and bin.
    pub switches: Option<Switches>,
    pub(crate) charging: Option<crate::dock::RobotSide>,
    /// `sim:controller_topology` when the file gives one.
    topology: Option<crate::sil_contract::Topology>,
    /// The full mechanical model.
    pub model: Model,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Switch {
    pub pin: [u32; 2],
    pub active_high: bool,
}

impl Switch {
    pub fn drive(self, mcu: &s50_stm32::Mcu, asserted: bool) {
        let [port, pin] = self.pin;
        mcu.gpio_set_input(port, pin, asserted == self.active_high);
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Switches {
    pub wheel_drop: [Switch; 2],
    pub cap: Switch,
    pub bin_out: Switch,
    /// Optional PC11:PC10 input straps, sampled before board-ready.
    pub revision: Option<u8>,
}

impl Switches {
    pub fn drive_revision(&self, mcu: &s50_stm32::Mcu) {
        if let Some(code) = self.revision {
            mcu.gpio_set_input(2, 10, code & 1 != 0);
            mcu.gpio_set_input(2, 11, code & 2 != 0);
        }
    }

    fn parse(e: Element) -> Result<Self, String> {
        let contact = |name| {
            let item = e.sim(name)?;
            let (port, pin) = item.node.attribute("pin")
                .and_then(s50_stm32::peripherals::gpio::parse_pin_name)
                .ok_or_else(|| format!("{}: invalid GPIO pin", item.path))?;
            let active_high = match item.node.attribute("active") {
                Some("high") => true,
                Some("low") => false,
                _ => return Err(format!("{}: expected active high or low", item.path)),
            };
            Ok(Switch { pin: [port.into(), pin.into()], active_high })
        };
        Ok(Self {
            wheel_drop: [contact("wheel_drop_left")?, contact("wheel_drop_right")?],
            cap: contact("cap")?,
            bin_out: contact("bin_out")?,
            revision: e.sim("revision").ok().map(|item| {
                item.node.text().unwrap_or_default().trim().parse::<u8>().ok()
                    .filter(|&value| value < 4)
                    .ok_or_else(|| format!("{}: expected a two-bit board code (0..3)", item.path))
            }).transpose()?,
        })
    }
}

/// Effective DC motor and reduction gear, with angular velocity and torque
/// at the wheel axle. Both wheels share constants but rotate independently.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelMotor {
    pub resistance_ohm: f64,
    pub back_emf_v_per_rad_s: f64,
    pub torque_nm_per_a: f64,
    pub reference_v: f64,
}

impl WheelMotor {
    fn parse(e: Element) -> Result<Self, String> {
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

    /// Signed winding current at the average bridge voltage, in amperes.
    pub fn current(self, duty: f64, supply_v: f64, speed: f64) -> f64 {
        (duty.clamp(-1., 1.) * supply_v - self.back_emf_v_per_rad_s * speed) / self.resistance_ohm
    }
}

#[derive(Clone, Debug)]
pub struct MotorFeedback {
    /// Duty curves in ADC3 order for the fan, main brush and side brush.
    pub counts: [[f64; 2]; 3],
    /// Legacy board descriptions without a wheel motor model.
    pub wheel_counts: Option<[f64; 2]>,
    pub fan_tach_hz: f64,
    pub current_ma: Option<[f64; 5]>,
    pub cleaning: Option<CleaningDrives>,
}

/// Optional board-specific model. Axle references are the cleaning shafts,
/// so motor inertia and constants include any gearing. All values use SI.
#[derive(Clone, Copy, Debug)]
pub struct CleaningDrives {
    pub reference_v: f64,
    pub inertia: [f64; 3],
    pub stall_a: [f64; 3],
    pub speed: [f64; 3],
    pub pulses_per_turn: f64,
    pub restriction: f64,
    pub drag: [f64; 2],
    pub position: [[f64; 3]; 2],
    pub half_width: f64,
    pub roller_radius: f64,
    pub travel: f64,
    pub sweep: f64,
}

impl CleaningDrives {
    fn parse(e: Element, model: &Element, motors: &MotorFeedback) -> Result<Self, String> {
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
    fn parse(e: Element, wheel_motor: Option<WheelMotor>, model: &Element) -> Result<Self, String> {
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

/// The robot models embedded in the executable: canonical id (the SDF model
/// name) and text. Selected by id, ignoring case and hyphen/underscore.
const BUILT_INS: [(&str, &str); 3] = [
    ("roborock_s50", BUILT_IN),
    ("roborock_s6_pure", include_str!("../../../robots/roborock-s6-pure.sdf")),
    ("xiaomi_mijia_g1_mjstg1", include_str!("../../../robots/xiaomi-mjstg1.sdf")),
];

const fn built_in_ids() -> [&'static str; BUILT_INS.len()] {
    let mut ids = [""; BUILT_INS.len()];
    let mut i = 0;
    while i < BUILT_INS.len() {
        ids[i] = BUILT_INS[i].0;
        i += 1;
    }
    ids
}

const BUILT_IN_IDS: [&str; BUILT_INS.len()] = built_in_ids();

/// The ids `--robot ID` accepts, in a stable order; the first one is the
/// default (the Roborock S50, which is what no `--robot` selects).
pub fn builtin_model_ids() -> &'static [&'static str] {
    &BUILT_IN_IDS
}

/// One-line rule of the option, for the help texts.
pub const RULE: &str = "ID is roborock_s50, roborock_s6_pure or xiaomi_mijia_g1_mjstg1 \
(case and -/_ ignored); a value with / or ending in .sdf is a file first, any other value an id first, then a file";

/// A resolved model: what `--robot` / `S50_ROBOT` named.
#[derive(Debug)]
pub struct Selected {
    pub robot: Robot,
    /// `builtin:<id>` for an embedded model, else the file as it was named.
    pub source: String,
    text: String,
}

impl Selected {
    /// The canonical id: the SDF model name of what was loaded.
    pub fn id(&self) -> &str {
        &self.robot.name
    }

    /// The SDF text this model was read from.
    pub fn text(&self) -> &str {
        &self.text
    }

    /// Same model: same id and the same SDF text (so the file of an
    /// embedded model is that model).
    pub fn same_model(&self, other: &Selected) -> bool {
        self.id() == other.id() && self.text == other.text
    }
}

fn key(id: &str) -> String {
    id.to_ascii_lowercase().replace('-', "_")
}

fn built_in(value: &str) -> Option<Result<Selected, String>> {
    let (id, text) = BUILT_INS.iter().find(|(id, _)| key(id) == key(value))?;
    Some(Robot::parse(text).map(|robot| Selected { robot, source: format!("builtin:{id}"), text: (*text).into() }))
}

fn from_file(value: &str) -> Option<Result<Selected, String>> {
    let path = Path::new(value);
    if !path.is_file() {
        return None;
    }
    Some(
        std::fs::read_to_string(path)
            .map_err(|e| e.to_string())
            .and_then(|text| Robot::parse(&text).map(|robot| Selected { robot, source: value.into(), text }))
            .map_err(|e| format!("robot model {value}: {e}")),
    )
}

/// Resolve one `--robot` value. A value with a path separator or ending in
/// `.sdf` is a file first, then an id; any other value is an id first, then
/// a file. An existing file that fails to parse is an error, not a fallback.
pub fn resolve_value(value: &str) -> Result<Selected, String> {
    let pathlike = value.contains(['/', std::path::MAIN_SEPARATOR]) || value.ends_with(".sdf");
    let found = if pathlike {
        from_file(value).or_else(|| built_in(value))
    } else {
        built_in(value).or_else(|| from_file(value))
    };
    found.unwrap_or_else(|| {
        Err(format!("robot model {value}: not a built-in model ({}) and not an existing file", builtin_model_ids().join(", ")))
    })
}

/// The model a process selects: `--robot VALUE` in `args` (the first one),
/// else `env` (`S50_ROBOT`, empty counts as unset), else the Roborock S50.
pub fn resolve(args: &[OsString], env: Option<&OsStr>) -> Result<Selected, String> {
    let value = match args.iter().position(|a| a == "--robot") {
        Some(i) => Some(args.get(i + 1).ok_or("--robot needs a value (ID or FILE)")?.as_os_str()),
        None => env.filter(|v| !v.is_empty()),
    };
    match value {
        Some(v) => resolve_value(v.to_str().ok_or("robot model: the value is not valid UTF-8")?),
        None => resolve_value("roborock_s50"),
    }
}

static ACTIVE: OnceLock<Selected> = OnceLock::new();

/// The model chosen for this process, from its arguments and `S50_ROBOT`,
/// made once. An error ends the process with status 2.
pub fn selected() -> &'static Selected {
    ACTIVE.get_or_init(|| {
        let args: Vec<OsString> = std::env::args_os().collect();
        resolve(&args, std::env::var_os("S50_ROBOT").as_deref()).unwrap_or_else(|e| {
            eprintln!("error: {e}");
            std::process::exit(2);
        })
    })
}

/// [`selected`] for a host that must report a bad `--robot` or `S50_ROBOT`
/// to its caller instead of ending the process.
pub fn try_selected() -> Result<&'static Selected, String> {
    if let Some(selected) = ACTIVE.get() {
        return Ok(selected);
    }
    let args: Vec<OsString> = std::env::args_os().collect();
    let choice = resolve(&args, std::env::var_os("S50_ROBOT").as_deref())?;
    Ok(ACTIVE.get_or_init(|| choice))
}

/// The robot simulated by this process.
pub fn active() -> &'static Robot {
    &selected().robot
}

/// One board's wiring and mechanical model. Inherited CLI and bench calls
/// resolve lazily as before. An explicit selection never touches ACTIVE.
#[derive(Clone, Default)]
pub(crate) struct BoardRobot(pub Option<std::sync::Arc<Robot>>);

impl std::ops::Deref for BoardRobot {
    type Target = Robot;

    fn deref(&self) -> &Robot {
        match self.0.as_deref() {
            Some(robot) => robot,
            None => active(),
        }
    }
}

/// Choose the process model explicitly (a configuration file). If the
/// process already has a model, it must be the same one.
pub fn activate(choice: Selected) -> Result<&'static Selected, String> {
    let active = match ACTIVE.set(choice) {
        Ok(()) => ACTIVE.get().unwrap(),
        Err(choice) => {
            let active = selected();
            if !active.same_model(&choice) {
                return Err(refusal(&choice, active));
            }
            active
        }
    };
    Ok(active)
}

/// The error for a request that differs from the process model.
pub fn refusal(wanted: &Selected, active: &Selected) -> String {
    format!(
        "this process simulates {} ({}); {} ({}) was requested; one robot model per process",
        active.id(),
        active.source,
        wanted.id(),
        wanted.source
    )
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
        let radius = model
            .named("link", "front_bumper")?
            .named("collision", "shell")?
            .num("geometry/cylinder/radius")?;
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
                if !(0.0..0.01).contains(&sector_time) {
                    return Err("LiDAR sector time must be under 10 ms".into());
                }
                lidar = Some(lidar::Sensor {
                    enabled: true,
                    forward: x - axle,
                    range: sensor.num("lidar/range/max")?,
                    range_min: sensor.num("lidar/range/min")?,
                    hz,
                    bins: bins as u64,
                    lens,
                    sector_time,
                });
            }
        }

        let topology = match model.sim("controller_topology") {
            Ok(e) => Some(match e.node.text().map(str::trim) {
                Some("direct_ap") => crate::sil_contract::Topology::Direct,
                Some("distributed") => crate::sil_contract::Topology::Distributed,
                _ => return Err(format!("{}: expected direct_ap or distributed", e.path)),
            }),
            Err(_) => None,
        };
        let mechanical = Model::parse(text)?;
        Ok(Self {
            name,
            pitch: std::f64::consts::TAU * wheel / ticks,
            radius,
            shell_x: -axle,
            cliff,
            lidar,
            cap,
            motor_feedback: model.sim("motor_feedback").ok()
                .map(|e| MotorFeedback::parse(e, mechanical.wheel_motor, &model)).transpose()?,
            switches: model.sim("sensors").and_then(|s| s.sim("switches")).ok()
                .map(Switches::parse).transpose()?,
            charging: crate::power::Config::parse(model.node)?.map(|power| {
                let pads = model.sim("sensors")?.sim("charging_contacts")?;
                Ok::<_, String>(crate::dock::RobotSide {
                    power,
                    receivers: crate::beacon::Receivers::parse(model.node)?,
                    pads: [pads.sim("left")?.numbers()?, pads.sim("right")?.numbers()?],
                    pad_size: pads.sim("size")?.numbers()?,
                })
            }).transpose()?,
            topology,
            track: 2.0 * left_y,
            model: mechanical,
        })
    }

    /// Who drives the wheels: as the file says, else by the model's name.
    pub fn topology(&self) -> crate::sil_contract::Topology {
        self.topology.unwrap_or_else(|| crate::sil_contract::Topology::for_model(&self.name))
    }

    /// Pose of the shell centre for a given axle pose.
    pub fn shell(&self, [x, y, yaw]: [f64; 3]) -> [f64; 3] {
        let (s, c) = yaw.sin_cos();
        [x + self.shell_x * c, y + self.shell_x * s, yaw]
    }

    /// The scanner fitted to this robot. A robot without one still uses the
    /// scene as its floor plan, but takes no measurements.
    pub fn scanner(&self) -> lidar::Sensor {
        self.lidar.unwrap_or(lidar::Sensor {
            enabled: false,
            ..lidar::Sensor::REFERENCE
        })
    }
}

/// `sim:floor_friction`: named surfaces with static and kinetic friction.
fn floor_friction(model: &Element) -> Result<Vec<(String, [f64; 2])>, String> {
    let mut surfaces = Vec::new();
    for surface in model.sim("floor_friction")?.elements() {
        surfaces.push((
            surface.tag().to_string(),
            [surface.sim_num("mu_static")?, surface.sim_num("mu_kinetic")?],
        ));
    }
    Ok(surfaces)
}

// ── Frames ──────────────────────────────────────────────────────────

/// Rotation matrix of a pose's roll, pitch and yaw about the fixed X, Y and
/// Z axes in that order: Rz(yaw) · Ry(pitch) · Rx(roll).
pub(crate) fn rotation([_, _, _, roll, pitch, yaw]: [f64; 6]) -> [[f64; 3]; 3] {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
}

fn rotate(m: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2])
}

// ── Full model ──────────────────────────────────────────────────────
// Some values are read only by tests until the engine models what they
// describe (switch ranges, proximity cones, sensor noise).

/// The mechanical description of a robot as its SDF file gives it. Poses
/// are `[x, y, z, roll, pitch, yaw]`.
#[cfg_attr(not(test), allow(dead_code))]
#[derive(Clone, Debug)]
pub struct Model {
    pub name: String,
    /// The first link is the root of the kinematic tree, the chassis.
    pub links: Vec<Link>,
    pub joints: Vec<Joint>,
    pub sensors: Vec<Sensor>,
    /// Bumper shell displacement that closes its switches, m.
    pub bumper_trigger: f64,
    /// `sim:angular_coverage_rad`: width of the front arc of the shell that
    /// moves with the bumper, centred on +X, rad.
    pub bumper_coverage: f64,
    /// Bearings in the body frame covered by the left and right bumper
    /// switches, rad, about the shell's axis.
    pub bumper_switches: [[f64; 2]; 2],
    /// Suspension displacement at which the left and right wheel-drop
    /// switches close, m (negative: wheel extended).
    pub wheel_drop_trigger: [f64; 2],
    /// Electrical drive model when supplied. Other robots retain joint effort and damping.
    pub wheel_motor: Option<WheelMotor>,
    /// Encoder pulses per revolution of the left and right wheel.
    pub encoder_ticks: [f64; 2],
    /// Cap displacement that closes the LDS cap switch, m. Absent on robots
    /// without a laser turret cap.
    pub lds_cap_trigger: Option<f64>,
    /// Named floor surfaces with static and kinetic tyre friction.
    pub floor_friction: Vec<(String, [f64; 2])>,
}

#[cfg_attr(not(test), allow(dead_code))]
#[derive(Clone, Debug)]
pub struct Link {
    pub name: String,
    /// Link frame in the model frame.
    pub pose: [f64; 6],
    pub mass: f64,
    /// Centre of mass and principal axes of inertia in the link frame.
    pub inertial: [f64; 6],
    /// Principal moments of inertia about the centre of mass, kg·m².
    pub inertia: [f64; 3],
    pub collisions: Vec<Collision>,
}

#[cfg_attr(not(test), allow(dead_code))]
#[derive(Clone, Debug)]
pub struct Collision {
    pub name: String,
    /// Shape frame in the link frame. A cylinder's axis is the frame's Z.
    pub pose: [f64; 6],
    pub shape: Shape,
    /// Coulomb friction coefficient, 1 when the file gives none.
    pub mu: f64,
}

#[cfg_attr(not(test), allow(dead_code))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    Cylinder { radius: f64, length: f64 },
    Sphere { radius: f64 },
    Box { size: [f64; 3] },
}

#[cfg_attr(not(test), allow(dead_code))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointKind {
    Revolute,
    Prismatic,
    Fixed,
}

#[cfg_attr(not(test), allow(dead_code))]
#[derive(Clone, Debug)]
pub struct Joint {
    pub name: String,
    pub kind: JointKind,
    /// Indices into [`Model::links`].
    pub parent: usize,
    pub child: usize,
    /// Joint origin in the model frame.
    pub origin: [f64; 3],
    /// Unit axis of motion in the model frame; positive motion moves the
    /// child along or about it.
    pub axis: [f64; 3],
    /// Range of motion; absent when a revolute joint turns freely.
    pub limits: Option<[f64; 2]>,
    /// Stall torque or force of a motor, absent on passive joints.
    pub effort: Option<f64>,
    /// No-load speed of a motor.
    pub velocity: Option<f64>,
    /// Viscous coefficient: torque or force per unit of joint speed.
    pub damping: f64,
    /// Dry friction torque or force.
    pub friction: f64,
    /// Spring force `-spring_stiffness × (q - spring_reference)`.
    pub spring_stiffness: f64,
    pub spring_reference: f64,
    /// `sim:rotor_inertia`: inertia of the motor's rotor as seen through
    /// the gearbox, on the joint's own coordinate, kg·m² (zero when
    /// absent). It resists only the joint's relative motion; the child
    /// link's tensor is its own, without it.
    pub rotor_inertia: f64,
}

#[cfg_attr(not(test), allow(dead_code))]
#[derive(Clone, Debug)]
pub struct Sensor {
    pub name: String,
    /// The SDF sensor type, such as `imu` or `lidar`.
    pub kind: String,
    /// Index into [`Model::links`] of the link carrying the sensor.
    pub link: usize,
    /// Sensor frame in the link frame. A ray sensor looks along its X axis.
    pub pose: [f64; 6],
    pub update_rate: Option<f64>,
    pub lidar: Option<LidarScan>,
    pub imu: Option<ImuNoise>,
    /// QMC electronics. The sensor pose describes the mounting.
    pub qmc: Option<Qmc>,
    /// `sim:threshold_trigger`: range below which a floor sensor sees floor, m.
    pub threshold: Option<f64>,
    /// `sim:fov_rad`: cone of a proximity sensor, rad.
    pub fov: Option<f64>,
    /// `sim:adc_response`: how a wall-follow receiver reaches the MCU.
    pub wall: Option<WallResponse>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Qmc {
    pub address: u8,
    pub trim: [i8; 3],
    pub seed: u64,
    pub noise_rms_ut: [f64; 3],
    pub offset_limit_ut: f64,
    pub counts_per_ut: [f64; 4],
    pub self_test_ut: [f64; 3],
    pub trim_step: f64,
    pub self_test_us: u32,
    pub min_mv: u32,
}

impl Qmc {
    fn parse(sensor: &Element, chip: &Element) -> Result<Self, String> {
        let address = chip.node.attribute("address")
            .and_then(|v| v.strip_prefix("0x"))
            .and_then(|v| u8::from_str_radix(v, 16).ok())
            .filter(|&v| (1..=0x7f).contains(&v))
            .ok_or_else(|| format!("{}: expected a 7-bit address in hex", chip.path))?;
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
            address,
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

/// `sim:adc_response` of a wall-follow sensor: the pin its receiver is
/// wired to, the levels of the select lines while the MCU samples it, and
/// the conversion curve from ray length to ADC counts.
#[derive(Clone, Debug, PartialEq)]
pub struct WallResponse {
    /// GPIO port (0 = A) and pin of the analog input.
    pub pin: [u32; 2],
    /// Legacy wall-only descriptions identify their lines in the select tags.
    pub selects: [[u32; 2]; 2],
    /// Levels of PD9 and PD11 during which the MCU samples the input.
    pub select: [bool; 2],
    /// ADC counts at 0, `spacing` mm, 2 `spacing` mm, ... along the ray.
    pub counts: [f64; 12],
    /// Distance between two knots of the curve, mm.
    pub spacing: f64,
    /// Counts for no return within the curve (miss or too far), and for a
    /// return nearer than the first knot after zero.
    pub miss: u16,
    pub near: u16,
    /// `sim:edge_radius`, m: the navigation software's robot radius, from
    /// interoperability analysis. The
    /// reported distance is the ray length minus the beam's path inside this
    /// circle about the robot centre; none means the ray length itself.
    pub edge_radius: Option<f64>,
}

#[cfg_attr(not(test), allow(dead_code))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LidarScan {
    pub samples: u32,
    /// First and last bearing of a scan, rad.
    pub angles: [f64; 2],
    /// Shortest and longest measurable range, m.
    pub range: [f64; 2],
    /// Gaussian range noise, m.
    pub noise: Option<f64>,
}

/// Gaussian noise per sensor axis X, Y, Z.
#[cfg_attr(not(test), allow(dead_code))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuNoise {
    pub gyro_stddev: [f64; 3],
    pub gyro_bias_stddev: [f64; 3],
    pub accel_stddev: [f64; 3],
    pub accel_bias_stddev: [f64; 3],
    /// `sim:noise_enabled`: whether the figures above are applied to the
    /// readings. Absent means off: an ideal sensor.
    pub noise_enabled: bool,
    pub vibration: Vibration,
    /// `sim:noise_seed`: the seed of every random value the IMU draws
    /// (noise, bias, vibration). A parameter of the simulation, not of the
    /// robot. Absent means [`IMU_SEED`].
    pub seed: u64,
}

/// The IMU seed of a model without `sim:noise_seed`.
pub const IMU_SEED: u64 = 0x5EED;

/// `sim:vibration` of an IMU sensor: accelerometer vibration tied to what
/// runs in the robot. Absent means off.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vibration {
    pub enabled: bool,
    /// RMS per accelerometer axis while an actuator runs, m/s².
    pub active_rms: f64,
    /// RMS per axis at rest, m/s².
    pub rest_rms: f64,
}

#[cfg_attr(not(test), allow(dead_code))]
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
        for (i, side) in ["left", "right"].into_iter().enumerate() {
            let (suspension, _) = joint(&format!("suspension_{side}"), JointKind::Prismatic)?;
            wheel_drop_trigger[i] = suspension.sim_num("wheel_drop_switch_trigger")?;
            let (drive, motor) = joint(&format!("drive_{side}"), JointKind::Revolute)?;
            encoder_ticks[i] = drive.sim("encoder")?.sim_num("ticks_per_wheel_revolution")?;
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

        Ok(Self {
            name,
            links,
            joints,
            sensors,
            bumper_trigger,
            bumper_coverage,
            bumper_switches,
            wheel_drop_trigger,
            wheel_motor: model.sim("wheel_motor").ok().map(WheelMotor::parse).transpose()?,
            encoder_ticks,
            lds_cap_trigger,
            floor_friction: floor_friction(&model)?,
        })
    }
}

/// The link that is no joint's child, after checking that the joints join
/// all links into one tree.
#[cfg_attr(not(test), allow(dead_code))]
fn tree_root(links: &[Link], joints: &[Joint]) -> Result<usize, String> {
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

#[cfg_attr(not(test), allow(dead_code))]
impl Link {
    fn parse(link: &Element) -> Result<Self, String> {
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

#[cfg_attr(not(test), allow(dead_code))]
impl Joint {
    fn parse(joint: &Element, parent: usize, child: usize, link: &Link) -> Result<Self, String> {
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

#[cfg_attr(not(test), allow(dead_code))]
impl Sensor {
    fn parse(sensor: &Element, link: usize) -> Result<Self, String> {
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
                    noise: lidar.optional("noise/stddev")?,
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
    fn parse(response: &Element) -> Result<Self, String> {
        let whole = |tag: &str, max: f64| -> Result<u32, String> {
            let e = response.sim(tag)?;
            let n = e.number()?;
            if n < 0.0 || n > max || n.fract() != 0.0 {
                return Err(format!("{}: expected a whole number up to {max}", e.path));
            }
            Ok(n as u32)
        };
        let mut lines = response.elements().filter_map(|e| {
            let tag = e.node.tag_name().name();
            let name = tag.strip_prefix("select_")?;
            Some((name, tag))
        });
        let mut line = || {
            let (name, tag) = lines.next().ok_or("missing wall selector")?;
            let (p, n) = s50_stm32::peripherals::gpio::parse_pin_name(name)
                .ok_or_else(|| format!("invalid wall selector {tag}"))?;
            Ok::<_, String>(([u32::from(p), u32::from(n)], whole(tag, 1.)? == 1))
        };
        let [(a, x), (b, y)] = [line()?, line()?];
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
            pin: [whole("gpio_port", 6.0)?, whole("gpio_pin", 15.0)?],
            selects: [a, b],
            select: [x, y],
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
struct Element<'a, 'input> {
    node: Node<'a, 'input>,
    path: String,
}

impl<'a, 'input> Element<'a, 'input> {
    fn root(node: Node<'a, 'input>) -> Self {
        Self {
            node,
            path: String::new(),
        }
    }

    fn tag(&self) -> &'a str {
        self.node.tag_name().name()
    }

    fn name(&self) -> &'a str {
        self.node.attribute("name").unwrap_or_default()
    }

    fn at(&self, node: Node<'a, 'input>, label: &str) -> Self {
        let path = if self.path.is_empty() {
            label.to_string()
        } else {
            format!("{}/{label}", self.path)
        };
        Self { node, path }
    }

    fn elements(&self) -> impl Iterator<Item = Element<'a, 'input>> + '_ {
        self.node
            .children()
            .filter(|n| n.is_element())
            .map(|n| self.at(n, n.tag_name().name()))
    }

    /// Children in the SDF namespace with this tag.
    fn all(&self, tag: &'static str) -> impl Iterator<Item = Element<'a, 'input>> + '_ {
        self.node
            .children()
            .filter(move |n| {
                n.is_element() && n.tag_name().namespace().is_none() && n.tag_name().name() == tag
            })
            .map(move |n| self.at(n, &format!("{tag} {}", n.attribute("name").unwrap_or_default())))
    }

    fn named(&self, tag: &'static str, name: &str) -> Result<Self, String> {
        self.all(tag)
            .find(|e| e.name() == name)
            .ok_or_else(|| format!("{}: missing", self.at(self.node, &format!("{tag} {name}")).path))
    }

    /// Follow a `/`-separated path of unnamed SDF children.
    fn child(&self, path: &str) -> Result<Self, String> {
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
    fn sim(&self, tag: &str) -> Result<Self, String> {
        let label = format!("sim:{tag}");
        self.node
            .children()
            .find(|n| {
                n.is_element() && n.tag_name().namespace() == Some(SIM) && n.tag_name().name() == tag
            })
            .map(|n| self.at(n, &label))
            .ok_or_else(|| format!("{}: missing", self.at(self.node, &label).path))
    }

    fn noise_seed(&self) -> Result<u64, String> {
        let text = self.node.text().unwrap_or_default().trim();
        match text.strip_prefix("0x") {
            Some(hex) => u64::from_str_radix(hex, 16),
            None => text.parse(),
        }
        .map_err(|_| format!("{}: expected a whole number or 0x and hex digits", self.path))
    }

    fn number(&self) -> Result<f64, String> {
        self.node
            .text()
            .and_then(|t| t.trim().parse().ok())
            .filter(|n: &f64| n.is_finite())
            .ok_or_else(|| format!("{}: expected a number", self.path))
    }

    fn num(&self, path: &str) -> Result<f64, String> {
        self.child(path)?.number()
    }

    /// `true` or `false`.
    fn boolean(&self) -> Result<bool, String> {
        match self.node.text().map(str::trim) {
            Some("true") => Ok(true),
            Some("false") => Ok(false),
            _ => Err(format!("{}: expected true or false", self.path)),
        }
    }

    fn sim_num(&self, tag: &str) -> Result<f64, String> {
        self.sim(tag)?.number()
    }

    /// A number that may be absent, but must be well formed when present.
    #[cfg_attr(not(test), allow(dead_code))]
    fn optional(&self, path: &str) -> Result<Option<f64>, String> {
        match self.child(path) {
            Ok(element) => element.number().map(Some),
            Err(_) => Ok(None),
        }
    }

    /// Exactly `N` numbers separated by white space.
    #[cfg_attr(not(test), allow(dead_code))]
    fn numbers<const N: usize>(&self) -> Result<[f64; N], String> {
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
    fn pose(&self) -> Result<[f64; 6], String> {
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

#[cfg(test)]
mod tests {
    use super::*;

    const MODELS: [&str; 3] = [
        BUILT_IN,
        include_str!("../../../robots/xiaomi-mjstg1.sdf"),
        include_str!("../../../robots/roborock-s6-pure.sdf"),
    ];

    fn args(list: &[&str]) -> Vec<OsString> {
        list.iter().map(OsString::from).collect()
    }

    fn sdf(name: &str) -> String {
        format!("{}/../../robots/{name}", env!("CARGO_MANIFEST_DIR"))
    }

    #[test]
    fn revision_strap_drives_both_levels_and_leaves_an_unwired_profile_alone() {
        let mut mcu = s50_stm32::Mcu::default();
        mcu.init();
        let tag = "<sim:revision>0</sim:revision>";
        let levels = || u8::from(mcu.gpio_read_input(2, 10)) | (u8::from(mcu.gpio_read_input(2, 11)) << 1);
        for code in [3, 0, 1, 2] {
            let model = BUILT_IN.replace(tag, &format!("<sim:revision>{code}</sim:revision>"));
            Robot::parse(&model).unwrap().switches.unwrap().drive_revision(&mcu);
            assert_eq!(levels(), code);
        }
        let legacy = Robot::parse(&BUILT_IN.replace(tag, "")).unwrap();
        legacy.switches.unwrap().drive_revision(&mcu);
        assert_eq!(levels(), 2);
    }

    #[test]
    fn revision_strap_must_fit_the_two_pins() {
        let wrong = BUILT_IN.replace("<sim:revision>0", "<sim:revision>4");
        assert!(Robot::parse(&wrong).is_err());
    }

    #[test]
    fn built_in_ids_are_the_sdf_model_names_in_any_spelling() {
        for (id, text) in BUILT_INS {
            assert_eq!(Robot::parse(text).unwrap().name, id);
            for spelling in [id.to_string(), id.replace('_', "-"), id.to_uppercase(), id.replace('_', "-").to_uppercase(), {
                let mut mixed = id.replace('_', "-");
                mixed[..1].make_ascii_uppercase();
                mixed
            }] {
                let chosen = resolve_value(&spelling).unwrap();
                assert_eq!((chosen.id(), chosen.source.as_str()), (id, format!("builtin:{id}").as_str()), "{spelling}");
            }
        }
    }

    #[test]
    fn all_embedded_models_parse_through_the_resolver() {
        assert_eq!(BUILT_INS.len(), 3);
        for (id, _) in BUILT_INS {
            assert_eq!(resolve(&args(&["s50", "--robot", id]), None).unwrap().id(), id);
        }
    }

    #[test]
    fn a_file_path_loads_that_file() {
        let path = sdf("roborock-s6-pure.sdf");
        let chosen = resolve_value(&path).unwrap();
        assert_eq!((chosen.id(), chosen.source.as_str()), ("roborock_s6_pure", path.as_str()));
        // The file of an embedded model is that model.
        let same = resolve_value(&sdf("roborock-s50.sdf")).unwrap();
        assert!(same.same_model(&resolve_value("roborock-s50").unwrap()));
        assert!(!same.same_model(&chosen));
    }

    #[test]
    fn a_path_that_looks_like_an_id_is_a_file_first() {
        let dir = std::env::temp_dir().join(format!("robot-resolve-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("roborock_s50.sdf");
        std::fs::write(&file, include_str!("../../../robots/xiaomi-mjstg1.sdf")).unwrap();
        let path = file.to_str().unwrap();
        assert_eq!(resolve_value(path).unwrap().id(), "xiaomi_mijia_g1_mjstg1");
        // Without separator or suffix, ids come first even if a file would match.
        assert_eq!(resolve_value("roborock_s50").unwrap().source, "builtin:roborock_s50");
        // A path-like value naming no file is not an id either.
        assert!(resolve_value("roborock_s50.sdf").unwrap_err().contains("not an existing file"));
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn unknown_values_name_both_readings() {
        let e = resolve_value("nonsense").unwrap_err();
        assert_eq!(
            e,
            "robot model nonsense: not a built-in model (roborock_s50, roborock_s6_pure, \
             xiaomi_mijia_g1_mjstg1) and not an existing file"
        );
        assert!(resolve_value("no/such/file.sdf").unwrap_err().contains("not an existing file"));
    }

    #[test]
    fn a_broken_file_reports_its_name_and_the_parser_message() {
        let dir = std::env::temp_dir().join(format!("robot-broken-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("broken.sdf");
        std::fs::write(&file, BUILT_IN.replace("<effort>0.65</effort>", "<effort>strong</effort>")).unwrap();
        let path = file.to_str().unwrap();
        let e = resolve_value(path).unwrap_err();
        assert!(e.starts_with(&format!("robot model {path}: ")) && e.len() > path.len() + 20, "{e}");
        std::fs::write(&file, "not xml").unwrap();
        assert!(resolve_value(path).unwrap_err().starts_with(&format!("robot model {path}: ")));
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn the_command_line_wins_over_the_environment() {
        let env = Some(OsStr::new("xiaomi-mijia-g1-mjstg1"));
        let id = |a: &[&str], env| resolve(&args(a), env).map(|c| c.id().to_string());
        assert_eq!(id(&["s50"], None).unwrap(), "roborock_s50");
        assert_eq!(id(&["s50"], Some(OsStr::new(""))).unwrap(), "roborock_s50");
        assert_eq!(id(&["s50", "--live"], Some(OsStr::new("roborock-s6-pure"))).unwrap(), "roborock_s6_pure");
        assert!(id(&["s50", "--robot", "switchbot-k10-plus"], None).is_err());
        assert!(id(&["s50", "--robot", "nonsense"], env).is_err());
        assert!(id(&["s50", "--robot"], env).unwrap_err().contains("needs a value"));
        assert!(id(&["s50"], Some(OsStr::new("nonsense"))).is_err());
    }

    #[test]
    fn the_help_rule_names_every_built_in() {
        for (id, _) in BUILT_INS {
            assert!(RULE.contains(id));
        }
    }

    #[test]
    fn builtin_model_ids_list_the_built_ins_default_first() {
        assert_eq!(builtin_model_ids(), ["roborock_s50", "roborock_s6_pure", "xiaomi_mijia_g1_mjstg1"]);
        for id in builtin_model_ids() {
            assert_eq!(resolve_value(id).unwrap().id(), *id);
        }
    }

    #[test]
    fn the_help_rule_names_exactly_the_builtin_model_ids() {
        let mut named: Vec<&str> = RULE
            .split(|c: char| !(c.is_ascii_alphanumeric() || c == '_'))
            .filter(|t| t.contains('_') && t.chars().any(|c| c.is_ascii_alphanumeric()))
            .collect();
        let mut ids = builtin_model_ids().to_vec();
        named.sort_unstable();
        ids.sort_unstable();
        assert_eq!(named, ids);
    }

    #[test]
    fn the_s50_model_gives_the_values_the_firmware_expects() {
        let robot = Robot::parse(BUILT_IN).unwrap();
        let near = |a: f64, b: f64| assert!((a - b).abs() < 1e-9, "{a} vs {b}");
        assert_eq!(robot.name, "roborock_s50");
        // 262 pulses over the 0.220 m circumference of a 70 mm wheel.
        assert!((robot.pitch - 0.220 / 262.0).abs() < 1e-6);
        near(robot.radius, 0.1765);
        near(robot.shell_x, 0.0);
        assert_eq!(
            robot.cliff,
            [[0.155, 0.047], [0.155, -0.047], [0.061, 0.150], [0.061, -0.150]]
        );
        let scanner = robot.lidar.unwrap();
        assert_eq!((scanner.forward, scanner.range_min, scanner.range), (0.031, 0.15, 6.0));
        assert_eq!((scanner.hz, scanner.bins), (5.0, 360));
        // Lens offset and sector timing from interoperability analysis.
        assert_eq!((scanner.lens[0], scanner.lens[1].to_degrees()), (0.020, 7.0));
        assert_eq!(scanner.sector_time, 512e-6);
        let model = &robot.model;
        assert_eq!(model.floor_friction[0], ("laminate_wood".into(), [0.70, 0.60]));
        near(model.bumper_trigger, 0.0045);
        assert_eq!(model.encoder_ticks, [262.0; 2]);
    }

    #[test]
    fn wheel_current_and_torque_match_both_drive_joints_at_reference_voltage() {
        let robot = Robot::parse(BUILT_IN).unwrap();
        let m = robot.model.wheel_motor.unwrap();
        assert_eq!(robot.motor_feedback.unwrap().wheel_counts, None);
        let v = m.reference_v;
        let near = |a: f64, b: f64| assert!((a - b).abs() < 1e-10, "{a} vs {b}");
        for name in ["drive_left", "drive_right"] {
            let drive = joint(&robot.model, name);
            near(m.current(1., v, 0.) * m.torque_nm_per_a, drive.effort.unwrap());
            near(-m.current(0., v, 1.) * m.torque_nm_per_a, drive.damping);
            let free = (drive.effort.unwrap() - drive.friction) / drive.damping;
            near(m.current(1., v, free), 0.20);
            near(m.current(1., v, free) * m.torque_nm_per_a, drive.friction);
            near(m.current(-1., v, -free), -0.20);
            near(m.current(1., v, v / m.back_emf_v_per_rad_s), 0.);
        }
        near(m.current(2., v, 0.), 1.30);
        near(m.current(-2., v, 0.), -1.30);
        near(m.current(0.5, 12., 0.), 0.50);
        assert!(m.current(-0.5, v, 3.) < m.current(-0.5, v, 0.));
    }

    #[test]
    fn wheel_motor_parameters_come_from_the_description_and_legacy_curves_still_parse() {
        for text in &MODELS[1..] {
            assert!(Robot::parse(text).unwrap().model.wheel_motor.is_none());
        }
        let custom = BUILT_IN.replace("resistance_ohm>12<", "resistance_ohm>10<");
        let motor = Robot::parse(&custom).unwrap().model.wheel_motor.unwrap();
        assert_eq!(motor.current(1., 12., 0.), 1.2);
        let broken = BUILT_IN.replace("resistance_ohm>12<", "resistance_ohm>0<");
        assert!(Robot::parse(&broken).unwrap_err().contains("resistance_ohm"));
        let broken = BUILT_IN.replace("current_ma>1320", "current_ma>0");
        assert!(Robot::parse(&broken).unwrap_err().contains("current_ma"));
        let legacy = BUILT_IN.replace("sim:wheel_motor", "sim:unused")
            .replace("<sim:motor_feedback>", "<sim:motor_feedback><sim:wheel_counts>500 940</sim:wheel_counts>");
        let robot = Robot::parse(&legacy).unwrap();
        assert!(robot.model.wheel_motor.is_none());
        assert_eq!(robot.motor_feedback.unwrap().wheel_counts, Some([500., 940.]));
    }

    #[test]
    fn cleaning_parameters_are_optional_and_reject_invalid_loads() {
        let parsed = |xml: &str| Robot::parse(xml).unwrap().motor_feedback.unwrap();
        let legacy = BUILT_IN.replace("sim:rotor_dynamics", "sim:unused");
        assert!(parsed(&legacy).cleaning.is_none());
        let spec = parsed(BUILT_IN).cleaning.unwrap();
        assert!((spec.speed[0] * spec.pulses_per_turn / std::f64::consts::TAU - 1800.).abs() < 1e-9);
        let bad = BUILT_IN.replace("restriction>0<", "restriction>1.1<");
        assert!(Robot::parse(&bad).unwrap_err().contains("rotor_dynamics"));
        let bad = BUILT_IN.replace("stall_a>3.0", "stall_a>0.1");
        assert!(Robot::parse(&bad).unwrap_err().contains("rotor_dynamics"));
        for text in &MODELS[1..] {
            assert!(Robot::parse(text).unwrap().motor_feedback.and_then(|m| m.cleaning).is_none());
        }
    }

    #[test]
    fn switch_contacts_follow_the_board_description_and_joint_travel() {
        let robot = Robot::parse(BUILT_IN).unwrap();
        let wired = robot.switches.unwrap();
        let mut mcu = s50_stm32::Mcu::default();
        mcu.init();
        for (switch, port, pin, high) in [
            (wired.wheel_drop[0], 3, 2, true),
            (wired.wheel_drop[1], 3, 1, true),
            (wired.cap, 3, 0, false),
            (wired.bin_out, 2, 13, true),
        ] {
            for pressed in [false, true, false] {
                switch.drive(&mcu, pressed);
                assert_eq!(mcu.gpio_read_input(port, pin), pressed == high);
            }
        }
        let custom = BUILT_IN.replace("PD2", "PB6")
            .replace("PD0\" active=\"low", "PD0\" active=\"high")
            .replace(">-0.012</sim:wheel_drop_switch_trigger>", ">-0.010</sim:wheel_drop_switch_trigger>")
            .replace(">0.0015</sim:trigger_displacement>", ">0.002</sim:trigger_displacement>");
        let robot = Robot::parse(&custom).unwrap();
        let wired = robot.switches.unwrap();
        assert_eq!(wired.wheel_drop[0].pin, [1, 6]);
        assert!(wired.cap.active_high);
        assert_eq!(robot.model.wheel_drop_trigger, [-0.010; 2]);
        assert_eq!(robot.model.lds_cap_trigger, Some(0.002));
        assert!(Robot::parse(&BUILT_IN.replace("PC13", "PC16")).is_err());
        for text in &MODELS[1..] {
            assert!(Robot::parse(text).unwrap().switches.is_none());
        }
    }

    #[test]
    fn only_the_s50_wires_the_wall_follow_sensor_to_the_mcu() {
        let robot = Robot::parse(BUILT_IN).unwrap();
        let sensor = robot.model.sensors.iter().find(|s| s.name == "wall_follow").unwrap();
        let (range, response) = (sensor.lidar.map(|l| l.range[1]), sensor.wall.clone().unwrap());
        assert_eq!(range, Some(0.055));
        assert_eq!((response.pin, response.select), ([0, 0], [false, false]));
        assert_eq!(response.counts[..3], [4096.0, 3415.0, 2886.0]);
        assert_eq!((response.spacing, response.miss, response.near), (5.0, 1023.0 as u16, 3415));
        assert_eq!(response.edge_radius, Some(0.175));
        assert_eq!(sensor.pose[..2], [0.03918, -0.16021]);
        for text in &MODELS[1..] {
            assert!(Robot::parse(text).unwrap().model.sensors.iter().all(|s| s.wall.is_none()));
        }
        // A curve that does not fall is refused.
        let broken = BUILT_IN.replace("4096 3415", "3415 4096");
        assert!(Robot::parse(&broken).unwrap_err().contains("falling counts"));
    }

    #[test]
    fn qmc_characteristics_and_seed_are_per_sensor() {
        let custom = BUILT_IN.replacen("24345</sim:noise_seed>", "0x5F19</sim:noise_seed>", 1)
            .replacen("0.2 0.2 2</sim:noise_rms_ut>", "1 2 3</sim:noise_rms_ut>", 1)
            .replacen("2400</sim:min_mv>", "2600</sim:min_mv>", 1);
        let robot = Robot::parse(&custom).unwrap();
        let mut parts = robot.model.sensors.iter().filter_map(|s| s.qmc);
        let right = parts.next().unwrap();
        let left = parts.next().unwrap();
        assert_eq!((right.seed, left.seed), (24345, 24346));
        assert_eq!(right.noise_rms_ut, [1., 2., 3.]);
        assert_eq!(left.noise_rms_ut, [0.2, 0.2, 2.]);
        assert_eq!((right.min_mv, left.min_mv), (2600, 2400));
        assert_eq!(right.counts_per_ut, [100., 25., 16.66, 10.]);
        assert_eq!((right.offset_limit_ut, right.trim_step), (1., 0.02));
        assert_eq!((left.self_test_ut, left.self_test_us), ([104., 104., -260.], 3000));
        let bad_seed = custom.replace("0x5F19", "0xZZ");
        assert!(Robot::parse(&bad_seed).unwrap_err().contains("0x and hex digits"));
        let no_noise = custom.replace("1 2 3</sim:noise_rms_ut>", "0 0 0</sim:noise_rms_ut>");
        assert!(Robot::parse(&no_noise).unwrap_err().contains("positive noise"));
        for text in &MODELS[1..] {
            assert!(Robot::parse(text).unwrap().model.sensors.iter().all(|s| s.qmc.is_none()));
        }
    }

    #[test]
    fn every_model_loads_and_is_self_consistent() {
        for text in MODELS {
            let robot = Robot::parse(text).unwrap();
            assert!(robot.pitch > 0.0 && robot.pitch < 0.01, "{}", robot.name);
            assert!(robot.shell_x.abs() < 0.05);
            assert!(!robot.cliff.is_empty());
            for [x, y] in &robot.cliff {
                // Model positions refer to the shell centre.
                assert!((x - robot.shell_x).hypot(*y) < robot.radius, "{} cliff {x} {y}", robot.name);
            }
            if let Some(scanner) = robot.lidar {
                assert!((scanner.forward - robot.shell_x).abs() < robot.radius);
                assert!(scanner.range > scanner.range_min && scanner.bins >= 360);
            }
            let grip = robot.model.floor_friction[0].1;
            assert!(grip[1] <= grip[0] && grip[0] < 1.5);
            // Every model names the same floor surfaces, so that a scene's
            // floor regions load whichever robot runs.
            let names = |r: &Robot| r.model.floor_friction.iter().map(|s| s.0.clone()).collect::<Vec<_>>();
            assert_eq!(names(&robot), names(&Robot::parse(MODELS[0]).unwrap()), "{}", robot.name);
            assert!(robot.model.floor_friction.iter().all(|(_, [s, k])| k <= s), "{}", robot.name);
        }
        assert!(Robot::parse(MODELS[1]).unwrap().lidar.is_none());
        assert!(!Robot::parse(MODELS[1]).unwrap().scanner().enabled);
    }

    #[test]
    fn missing_and_malformed_elements_are_named() {
        let broken = BUILT_IN.replace("<effort>0.65</effort>", "<effort>strong</effort>");
        assert_eq!(
            Robot::parse(&broken).unwrap_err(),
            "joint drive_left/axis/limit/effort: expected a number"
        );
        let broken = BUILT_IN.replace("sim:trigger_displacement>0.0045", "sim:trigger>0.0045")
            .replace("0.0045</sim:trigger_displacement>", "0.0045</sim:trigger>");
        assert_eq!(
            Robot::parse(&broken).unwrap_err(),
            "joint front_bumper_slide/sim:trigger_displacement: missing"
        );
        let broken = BUILT_IN.replace(r#"<link name="wheel_right">"#, r#"<link name="wheel_spare">"#);
        assert_eq!(Robot::parse(&broken).unwrap_err(), "link wheel_right: missing");
        assert!(Robot::parse("<sdf><model>").is_err());
    }

    fn joint<'a>(model: &'a Model, name: &str) -> &'a Joint {
        model.joints.iter().find(|j| j.name == name).unwrap()
    }

    #[test]
    fn every_full_model_adds_up_to_the_whole_robot() {
        // Mass, centre of mass and principal moments of the whole robot, as
        // the chassis comment of each file gives them.
        let whole = [
            (3.5, [0.020, 0.0, 0.045], [0.029, 0.029, 0.043]),
            (2.8, [0.015, 0.0, 0.038], [0.023, 0.023, 0.043]),
            (3.2, [0.020, 0.0, 0.044], [0.026514, 0.026514, 0.039314]),
        ];
        for (text, (mass, com, moments)) in MODELS.into_iter().zip(whole) {
            let model = Model::parse(text).unwrap();
            let total: f64 = model.links.iter().map(|l| l.mass).sum();
            let centre = |l: &Link| [0, 1, 2].map(|i| l.pose[i] + l.inertial[i]);
            let c = [0, 1, 2].map(|i| model.links.iter().map(|l| l.mass * centre(l)[i]).sum::<f64>() / total);
            let about = |axis: usize| -> f64 {
                let (a, b) = ((axis + 1) % 3, (axis + 2) % 3);
                model
                    .links
                    .iter()
                    .map(|l| {
                        let d = [0, 1, 2].map(|i| centre(l)[i] - c[i]);
                        l.inertia[axis] + l.mass * (d[a] * d[a] + d[b] * d[b])
                    })
                    .sum()
            };
            assert!((total - mass).abs() < 1e-9, "{} {total}", model.name);
            for i in 0..3 {
                assert!((c[i] - com[i]).abs() < 2e-6, "{} centre {c:?}", model.name);
                assert!((about(i) - moments[i]).abs() < 5e-6, "{} inertia {}", model.name, about(i));
            }

            // The castor swivels freely about a vertical axis and its roller
            // trails that axis by 60 to 80 % of its radius.
            let swivel = joint(&model, "caster_swivel");
            let axle = joint(&model, "caster_axle");
            let free = |j: &Joint| (j.kind, j.axis, j.limits);
            assert_eq!(free(swivel), (JointKind::Revolute, [0.0, 0.0, 1.0], None));
            assert_eq!(free(axle), (JointKind::Revolute, [0.0, 1.0, 0.0], None));
            assert_eq!((swivel.parent, axle.parent), (0, swivel.child));
            let roller = &model.links[axle.child];
            let Shape::Cylinder { radius, .. } = roller.collisions[0].shape else {
                panic!("{} roller", model.name)
            };
            let trail = swivel.origin[0] - roller.pose[0];
            assert!(trail > 0.6 * radius && trail < 0.8 * radius, "{} trail {trail}", model.name);
            assert_eq!(roller.pose[2], radius);

            // At ride height each suspension spring carries its wheel's share
            // of the weight, less the weight of the wheel module below it.
            let left = joint(&model, "suspension_left");
            let unsprung = model.links[left.child].mass + model.links[joint(&model, "drive_left").child].mass;
            let x = [swivel.origin[0], left.origin[0]];
            let share = total * crate::imu::GRAVITY * (x[0] - c[0]) / (x[0] - x[1]) / 2.0;
            let spring = -left.spring_stiffness * left.spring_reference;
            let expected = share - unsprung * crate::imu::GRAVITY;
            assert!((spring - expected).abs() < 0.05, "{} spring {spring} N", model.name);
        }
    }

    #[test]
    fn the_s50_full_model_reads_every_value() {
        let model = Model::parse(BUILT_IN).unwrap();
        assert_eq!(model.name, "roborock_s50");
        let names: Vec<_> = model.links.iter().map(|l| l.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "chassis",
                "hub_left",
                "wheel_left",
                "hub_right",
                "wheel_right",
                "front_bumper",
                "lds_cap",
                "caster_fork",
                "caster_wheel"
            ]
        );
        assert_eq!(model.joints.len(), 8);
        let chassis = &model.links[0];
        assert_eq!((chassis.mass, chassis.inertial), (2.99, [0.015973, 0.0, 0.045686, 0.0, 0.0, 0.0]));
        assert_eq!(chassis.inertia, [0.021683, 0.026307, 0.033386]);
        let body = &chassis.collisions[0];
        assert_eq!((body.name.as_str(), body.mu), ("body", 1.0));
        assert_eq!(body.shape, Shape::Cylinder { radius: 0.172, length: 0.065 });

        let drive = joint(&model, "drive_left");
        assert_eq!((drive.kind, drive.axis, drive.limits), (JointKind::Revolute, [0.0, 1.0, 0.0], None));
        assert_eq!(drive.origin, [0.0, 0.1195, 0.035]);
        assert_eq!((drive.effort, drive.velocity), (Some(0.65), Some(14.2857)));
        assert_eq!((drive.damping, drive.friction), (0.0455, 0.1));
        // The bare wheel, and the rotor seen through the gearbox on the
        // joint: 0.0005 kg·m² together at the axle.
        assert_eq!(model.links[drive.child].inertia[1], 0.000089);
        assert_eq!(drive.rotor_inertia, 0.000411);
        assert_eq!(joint(&model, "caster_axle").rotor_inertia, 0.0);
        let tyre = &model.links[drive.child].collisions[0];
        assert_eq!((tyre.name.as_str(), tyre.mu, tyre.pose[3]), ("tyre", 1.0, 1.570796));
        let suspension = joint(&model, "suspension_right");
        assert_eq!((suspension.kind, suspension.axis), (JointKind::Prismatic, [0.0, 0.0, 1.0]));
        assert_eq!(suspension.limits, Some([-0.014, 0.012]));
        assert_eq!(
            (suspension.spring_stiffness, suspension.spring_reference, suspension.damping),
            (630.0, -0.021143, 22.0)
        );
        let bumper = joint(&model, "front_bumper_slide");
        assert_eq!((bumper.axis, bumper.limits), ([1.0, 0.0, 0.0], Some([-0.009, 0.0])));
        assert_eq!((bumper.spring_stiffness, bumper.spring_reference), (450.0, 0.0011111111));
        assert_eq!(joint(&model, "lds_cap_press").limits, Some([-0.003, 0.0]));
        let swivel = joint(&model, "caster_swivel");
        assert_eq!((swivel.origin, swivel.damping, swivel.effort), ([0.144, 0.0, 0.025], 0.0001, None));
        let roller = &model.links[joint(&model, "caster_axle").child].collisions[0];
        assert_eq!((roller.name.as_str(), roller.mu), ("roller", 0.5));
        assert_eq!(roller.shape, Shape::Cylinder { radius: 0.0125, length: 0.01 });

        assert_eq!(model.bumper_trigger, 0.0045);
        assert_eq!(model.bumper_coverage, 3.141593);
        assert_eq!(model.bumper_switches, [[0.0, 1.570796], [-1.570796, 0.0]]);
        assert_eq!(model.wheel_drop_trigger, [-0.012; 2]);
        assert_eq!(model.encoder_ticks, [262.0; 2]);
        assert_eq!(model.lds_cap_trigger, Some(0.0015));
        assert_eq!(model.floor_friction.len(), 8);
        assert_eq!(model.floor_friction[0], ("laminate_wood".to_string(), [0.7, 0.6]));
        assert_eq!(model.floor_friction[6..], [("metal".to_string(), [0.6, 0.5]), ("concrete".to_string(), [0.75, 0.6])]);

        let sensors: Vec<_> =
            model.sensors.iter().map(|s| (s.name.as_str(), s.kind.as_str(), s.link)).collect();
        assert_eq!(
            sensors,
            [
                ("imu", "imu", 0),
                ("lds", "lidar", 0),
                ("cliff_front_left", "lidar", 0),
                ("cliff_front_right", "lidar", 0),
                ("cliff_side_left", "lidar", 0),
                ("cliff_side_right", "lidar", 0),
                ("wall_follow", "lidar", 0),
                ("compass_right", "magnetometer", 0),
                ("compass_left", "magnetometer", 0),
            ]
        );
        let imu = &model.sensors[0];
        assert_eq!((imu.pose, imu.update_rate), ([0.11, 0.0, 0.077, 0.0, 0.0, 0.0], Some(100.0)));
        let noise = imu.imu.unwrap();
        assert_eq!((noise.gyro_stddev, noise.gyro_bias_stddev), ([0.000849; 3], [0.00005; 3]));
        assert_eq!((noise.accel_stddev, noise.accel_bias_stddev), ([0.012728; 3], [0.0005; 3]));
        let lds = &model.sensors[1];
        assert_eq!(
            (lds.update_rate, lds.lidar),
            (
                Some(5.0),
                Some(LidarScan {
                    samples: 360,
                    angles: [-3.141592, 3.124139],
                    range: [0.15, 6.0],
                    noise: Some(0.015)
                })
            )
        );
        let cliff = &model.sensors[2];
        assert_eq!(cliff.pose, [0.155, 0.047, 0.015, 0.0, 1.570796, 0.0]);
        assert_eq!((cliff.threshold, cliff.fov), (Some(0.035), None));
        assert_eq!(cliff.lidar.map(|l| (l.samples, l.range)), Some((1, [0.005, 0.1])));
        assert_eq!(model.sensors[6].pose[5], -1.117011);

        let xiaomi = Model::parse(MODELS[1]).unwrap();
        assert_eq!(xiaomi.lds_cap_trigger, None);
        assert!(xiaomi.sensors.iter().any(|s| s.fov == Some(0.349066)));
    }

    #[test]
    fn revolute_limits_count_turns_unless_unlimited() {
        let swivel = |text: &str| joint(&Model::parse(text).unwrap(), "caster_swivel").limits;
        assert_eq!(swivel(BUILT_IN), None);
        // Five turns either way is a limit, not a free joint.
        let limited = BUILT_IN.replacen(
            "<lower>-10000000000000000</lower>\n          <upper>10000000000000000</upper>\n        </limit>\n        <dynamics>\n          <damping>0.0001</damping>",
            "<lower>-31.4</lower>\n          <upper>31.4</upper>\n        </limit>\n        <dynamics>\n          <damping>0.0001</damping>",
            1,
        );
        assert_eq!(swivel(&limited), Some([-31.4, 31.4]));
        // A continuous joint ignores its limits.
        let continuous = limited.replace(
            r#"<joint name="caster_swivel" type="revolute">"#,
            r#"<joint name="caster_swivel" type="continuous">"#,
        );
        assert_eq!(swivel(&continuous), None);
    }

    #[test]
    fn the_full_model_names_what_is_wrong() {
        let broken = BUILT_IN.replace("<child>caster_fork</child>", "<child>caster_arm</child>");
        assert_eq!(
            Model::parse(&broken).unwrap_err(),
            r#"joint caster_swivel/child: no link named "caster_arm""#
        );
        let broken = BUILT_IN.replace("<mu>0.5</mu>", "<mu>smooth</mu>");
        assert_eq!(
            Model::parse(&broken).unwrap_err(),
            "link caster_wheel/collision roller/surface/friction/ode/mu: expected a number"
        );
        let broken = BUILT_IN.replace("<child>caster_fork</child>", "<child>caster_wheel</child>");
        assert_eq!(
            Model::parse(&broken).unwrap_err(),
            "model roborock_s50: link caster_wheel has more than one parent"
        );
        let broken = BUILT_IN.replace("<lower>-0.009</lower>", "");
        assert_eq!(
            Model::parse(&broken).unwrap_err(),
            "joint front_bumper_slide/axis/limit: needs a lower and an upper limit around the model pose"
        );
        let broken = BUILT_IN.replace(
            "<sim:angular_coverage_rad>3.141593</sim:angular_coverage_rad>",
            "<sim:angular_coverage_rad>0</sim:angular_coverage_rad>",
        );
        assert_eq!(
            Model::parse(&broken).unwrap_err(),
            "joint front_bumper_slide/sim:angular_coverage_rad: must be within (0, 2π]"
        );
        let broken = BUILT_IN.replace(
            "<pose>0.135 0 0.0125 0 0 0</pose>",
            r#"<pose relative_to="caster_fork">-0.009 0 -0.0125 0 0 0</pose>"#,
        );
        assert_eq!(
            Model::parse(&broken).unwrap_err(),
            r#"link caster_wheel/pose: relative_to "caster_fork" is not supported"#
        );
        let broken = BUILT_IN.replace("<pose>0.144 0 0.025 0 0 0</pose>", r#"<pose degrees="true">0.144 0 0.025 0 0 0</pose>"#);
        assert_eq!(Model::parse(&broken).unwrap_err(), "link caster_fork/pose: degrees are not supported");
        let broken = BUILT_IN.replacen("<sim:rotor_inertia>0.000411</sim:rotor_inertia>", "", 1);
        assert_eq!(Model::parse(&broken).unwrap_err(), "joint drive_left/sim:rotor_inertia: missing");
        let broken = BUILT_IN.replace(r#"<collision name="shell">"#, r#"<collision name="skin">"#);
        assert_eq!(Model::parse(&broken).unwrap_err(), "link front_bumper: needs a cylinder collision named shell");
        let broken = BUILT_IN.replace(r#"<joint name="caster_swivel""#, r#"<joint name="caster_pivot""#);
        assert_eq!(Model::parse(&broken).unwrap_err(), "joint caster_swivel: missing");
        let broken = BUILT_IN.replace(
            r#"<joint name="drive_left" type="revolute">"#,
            r#"<joint name="drive_left" type="prismatic">"#,
        );
        assert_eq!(Model::parse(&broken).unwrap_err(), "joint drive_left: must be revolute");
    }
}
