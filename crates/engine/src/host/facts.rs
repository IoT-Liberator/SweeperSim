// SPDX-License-Identifier: Apache-2.0
//! What a robot's description says, as a test bench and the catalog are told
//! it: its parts, its processors and the names of its firmware interface.
use super::*;
use sweepersim_error::Error;

/// The one-line rule for a `--robot` value, for help texts.
pub const ROBOT_RULE: &str = crate::description::RULE;

/// What a test bench states about a robot model it was given.
#[derive(Clone, Debug, PartialEq)]
pub struct RobotFacts {
    pub id: String,
    /// The number recordings carry.
    pub profile: u32,
    /// The processor slots: the navigating one, then the motion one.
    pub slots: Vec<String>,
    /// The robot's board can be emulated.
    pub board: bool,
    /// One application processor drives the wheels.
    pub direct: bool,
    /// Radius of the shell with its bumper released, m.
    pub radius_m: f64,
    /// Bins per turn, maximum range (m) and turns per second.
    pub lidar: Option<(u64, f64, f64)>,
    /// Their names, in the description's order.
    pub floor_sensors: Vec<String>,
    pub wall_follow: bool,
    pub imu: bool,
    pub battery: bool,
    /// A station charges it, through contacts of its own.
    pub charging: bool,
    pub dock_ir: bool,
    /// The parts a hand can take off it.
    pub removable_parts: Vec<Removable>,
    pub cap_switch: bool,
    pub wheel_currents: bool,
    pub fan_tach: bool,
    /// How high the body reaches, and the scanner's plane, m.
    pub height_m: f64,
    pub scan_height_m: Option<f64>,
    /// The charging contacts, ahead of the axle, m.
    pub contacts_ahead_m: Option<f64>,
    /// The description of the robot's own station.
    pub station: Option<&'static str>,
    /// The commands a run of its flash image takes.
    pub commands: &'static [RobotCommand],
}

impl RobotFacts {
    /// Where the robot starts in a scene that stands a station at `at`: seated
    /// on its own station, if it has one.
    pub fn seated_start(&self, at: Option<[f64; 3]>) -> Result<Option<[f64; 3]>, Error> {
        seated_start(self.station, self.contacts_ahead_m, at)
    }
}

fn seated_start(
    station: Option<&str>,
    ahead: Option<f64>,
    at: Option<[f64; 3]>,
) -> Result<Option<[f64; 3]>, Error> {
    let berth = station
        .zip(ahead)
        .zip(at)
        .map(|((station, ahead), at)| Berth::new(station, at, ahead));
    Ok(berth.transpose()?.map(|berth| berth.seated))
}

/// A robot with a station of its own starts a session seated on the scene's,
/// unless the caller places it.
pub(crate) fn seat(
    spec: &mut crate::scene::command::SceneSpec,
    robot: &Robot,
    start: &StartPose,
) -> SessionResult<()> {
    let at = spec
        .ground
        .dock
        .as_ref()
        .filter(|_| matches!(start, StartPose::Dock))
        .map(|dock| dock.at);
    let seated = seated_start(robot.station, robot.contacts_ahead_m, at).map_err(|e| {
        SessionError::InvalidArgument {
            detail: e.to_string(),
        }
    })?;
    spec.start = seated.unwrap_or(spec.start);
    Ok(())
}

/// What the description `value` names says, for a test bench.
pub fn robot_facts(value: &str) -> Result<RobotFacts, Error> {
    let choice = crate::description::resolve_value(value)?;
    let robot = &choice.robot;
    Ok(RobotFacts {
        id: choice.id().to_string(),
        profile: robot.model.profile,
        slots: crate::description::lanes(&robot.processors),
        board: crate::description::emulated(robot),
        direct: robot.topology() == Topology::Direct,
        radius_m: robot.radius,
        lidar: robot.lidar.map(|l| (l.bins, l.range, l.hz)),
        floor_sensors: robot.floor_names(),
        wall_follow: crate::library_runner::names::has_wall_sensor(robot),
        imu: crate::library_runner::names::has_imu(robot),
        battery: robot.charging.is_some(),
        charging: crate::library_runner::names::has_contacts(robot),
        dock_ir: crate::library_runner::names::has_receivers(robot),
        removable_parts: robot.removable_parts().collect(),
        cap_switch: robot.model.lds_cap_trigger.is_some(),
        wheel_currents: robot.model.wheel_motor.is_some(),
        fan_tach: robot.motor_feedback.is_some(),
        height_m: robot.height(),
        scan_height_m: robot.scan_height(),
        contacts_ahead_m: robot.contacts_ahead_m,
        station: robot.station,
        commands: commands(robot),
    })
}

/// The names of the firmware interface that the robot `value` names has: its
/// figures, then each processor's inputs and outputs.
pub fn firmware_names(value: Option<&str>) -> Result<String, Error> {
    use crate::library_runner::names;
    let selected = chosen(value)?;
    let robot = &selected.robot;
    let mut text = format!("robot {}\n", selected.id());
    if !selected.changes.is_empty() {
        text += "changed by the description file\n";
        for change in &selected.changes {
            let from = change.from.as_deref().unwrap_or("not given");
            text += &format!("  {}: {from} -> {}\n", change.path, change.to);
        }
    }
    text += "figures\n";
    for (name, unit, value) in names::figures(robot, &[]) {
        text += &format!("  {name} {value} {unit}\n");
    }
    let processors = crate::description::lanes(&robot.processors)
        .into_iter()
        .filter_map(|lane| robot.processors.iter().find(|p| p.name == lane))
        .map(|p| (p.name.as_str(), p.role))
        .chain([(crate::description::ALL, crate::description::Role::Both)]);
    for (processor, role) in processors {
        text += &format!("processor {processor}\n");
        for input in names::inputs(robot, role) {
            text += &format!("  input  {} {}\n", input.name, input.unit);
        }
        for output in names::outputs(robot, role) {
            let [low, high] = output.range;
            text += &format!("  output {} {low} to {high} {}\n", output.name, output.unit);
        }
    }
    Ok(text)
}

/// The robot `value` names, else the first of the registry.
pub(super) fn chosen(value: Option<&str>) -> Result<crate::description::Selected, Error> {
    Ok(crate::description::resolve_value(
        value.unwrap_or(crate::description::default_id()),
    )?)
}

/// The model a session configuration carries for a `--robot` value: its id
/// and the source, kept even when the file is byte-identical to a built-in.
pub fn robot_model(value: Option<&str>) -> Result<RobotModel, Error> {
    chosen(value).map(|selected| model_of(&selected))
}

pub(super) fn model_of(selected: &crate::description::Selected) -> RobotModel {
    RobotModel {
        id: selected.id().to_string(),
        sdf: PathBuf::from(&selected.source),
    }
}

fn processor_info(robot: &Robot) -> Vec<ProcessorInfo> {
    let wired = crate::description::board_wired(robot);
    crate::description::lanes(&robot.processors)
        .into_iter()
        .filter_map(|name| robot.processors.iter().find(|p| p.name == name))
        .map(|p| ProcessorInfo {
            slot: SlotId(p.name.clone()),
            role: match p.role {
                Role::Motion => "motion",
                Role::Both => "both",
                Role::Navigation | Role::Neither => "navigation",
            },
            chip: (p.chip != "unknown").then(|| p.chip.clone()),
            core: crate::description::core(&p.chip),
            linux: crate::description::runs_linux(p),
            images: if wired {
                crate::description::image_forms(&p.chip)
            } else {
                &[]
            },
            cpu: crate::description::is_arm64(&p.chip).then(|| CpuChoices {
                virtualize_refused: crate::processor::rk3308::engine(
                    sweepersim_cpu::Choice::Virtualize,
                )
                .err()
                .map(|why| why.to_string()),
            }),
        })
        .collect()
}

/// The commands a run of the robot's flash image takes.
pub(super) fn commands(robot: &Robot) -> &'static [RobotCommand] {
    (class_of(robot.board.as_deref()).link)(robot).map_or(&[], |link| link.commands)
}

pub(super) fn describe(model: RobotModel, robot: &Robot) -> RobotDescriptor {
    let mut native = native_for(robot);
    let pair = emulated_pair(robot).filter(|_| {
        crate::description::board_wired(robot) && robot.topology() == Topology::Distributed
    });
    if let Some(pair) = pair {
        let emulated = (pair.capabilities)(robot, None);
        native.channels.extend(emulated.channels);
        native.signals.extend(emulated.signals);
    }
    RobotDescriptor {
        model,
        slots: robot
            .processors
            .iter()
            .filter(|p| p.role != Role::Neither)
            .map(|p| {
                let role = if p.role == Role::Motion {
                    SlotRole::Microcontroller
                } else {
                    SlotRole::ApplicationProcessor
                };
                (SlotId(p.name.clone()), role)
            })
            .collect(),
        focus_mcu: native.focus_mcu,
        channels: native.channels,
        scenes: Vec::new(),
        signals: native.signals,
        geometry: robot.geometry(),
        profile: robot.model.profile,
        processors: processor_info(robot),
        library_robot_map: crate::description::LIBRARIES_TELL_THE_MAP,
        chip_id: class_of(robot.board.as_deref()).chip_id,
        choices: crate::description::choices(robot)
            .into_iter()
            .map(|set| {
                set.into_iter()
                    .map(|(slot, kind)| (SlotId(slot.into()), kind))
                    .collect()
            })
            .collect(),
        libraries_only: crate::description::libraries_only(robot),
        board_names: crate::description::board_names(robot),
        buttons: robot.buttons(),
        keys_on_robot: robot.keys_on_robot(),
        commands: commands(robot),
        removable: robot
            .removable_parts()
            .map(|part| (part, robot.fitted_at_start(part)))
            .collect(),
    }
}
