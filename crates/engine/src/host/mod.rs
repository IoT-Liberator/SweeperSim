// SPDX-License-Identifier: Apache-2.0
//! Runs sessions: the registry of those that are open and the loop that drives
//! the robot of each, behind the contract that [`crate::session`] defines. The
//! apps, `sweepersim run` and the MCP server all come through here.
//!
//! Each session owns its robot on one thread (`sweepersim-robot`) behind a
//! mailbox; client calls are validated against the published state and
//! capabilities. Several sessions can exist in one process, each with its own
//! robot, with a process-wide limit on the map dump directory.

mod app_session;
mod cloud;
pub(crate) mod derived_state;
mod event_file;
mod feed;
mod handle;
mod history;
pub(crate) mod lag;
mod latest;
mod pulse;
mod rows;
pub(crate) mod trail;
pub mod json;
mod options;
mod posted;
mod session_loop;
mod store;

pub use app_session::{AppSession, Recording, RunState};
pub use event_file::{verdict, Closing, EventFile, WRITTEN_EVENT_BYTES};
pub use history::Taken;
pub use rows::*;
pub(crate) use posted::{MapGrid, MapRead, Posted};
pub(crate) use crate::robot_classes::MapRequest;
pub(crate) use session_loop::Manner;
/// Guest code per AP slice, for emulated sessions (`BoardOptions::ap_speed`).
pub use crate::processor::allwinner_r16::ApSpeed;
pub use crate::scene::grid_boxes::MagneticField;
pub use crate::description::ImageKind;

use crate::derived::Berth;
use crate::session::*;
use crate::description::{ProcessorSpec, Role, Robot, Topology};
use crate::robot_classes::{class_of, roborock_s50, ClassOptions, RAW_MCU_IMAGE_ONLY};
use handle::{Handle, HandleParts};
use std::{
    collections::{BTreeMap, BTreeSet},
    num::NonZeroU64,
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
};

const MS: u64 = 1_000_000;

/// Resources of this host that sessions do not choose: where the emulated
/// backend finds its ARM emulator. Absent settings make that backend
/// unavailable, which `create` reports.
#[derive(Clone, Debug, Default)]
pub struct HostSettings {
    pub unicorn_library: Option<PathBuf>,
    pub shim_dir: Option<PathBuf>,
    /// The `sweepersim-unicorn-worker` executable that runs the emulated AP. When
    /// absent, `SWEEPERSIM_UNICORN_WORKER`, then the file beside the running
    /// executable. Looked for only when an emulated session is created.
    pub unicorn_worker: Option<PathBuf>,
}

pub use crate::library_runner::link::{LinkConfig, LinkFaultKind, LinkFaultRule};
pub use crate::library_runner::stuck_library::{
    declare_stuck_library, leave_if_library_stuck, set_library_load_limit, stuck_library, LIBRARY_LOAD_LIMIT,
};
pub use options::request_board_features;
pub use crate::session::RecordInputs;
pub use crate::library_runner::engine::replay::{recorded_processors, replay, Difference as ReplayDifference, Report as ReplayReport};

/// The fault and disturbance kinds, each with its targets and numeric
/// parameters, for `Input::Fault` with a `FaultTarget::ModelPart`.
pub fn fault_kinds() -> &'static [(&'static str, &'static [&'static str], &'static [&'static str])] {
    crate::physics::disturbances::KINDS
}

/// The targets of a fault of `kind`, whose list in [`fault_kinds`] is
/// `listed`, on `robot`: those of the parts it has.
pub fn fault_targets<'a>(kind: &str, listed: &[&'a str], robot: &'a RobotFacts) -> Vec<&'a str> {
    let has = |target: &&str| match *target {
        "wall_follow" => robot.wall_follow,
        "lidar" => robot.lidar.is_some(),
        "imu" => robot.imu,
        "cap" => robot.cap_switch,
        // One processor has no link to disturb.
        _ if target.starts_with("dock_ir.") => robot.dock_ir,
        _ if target.starts_with("link_") => !robot.direct,
        _ => Removable::ALL.iter().find(|part| part.id() == *target).is_none_or(|part| robot.removable_parts.contains(part)),
    };
    let mut targets = crate::physics::disturbances::targets(kind, listed, &robot.slots, &robot.floor_sensors);
    targets.retain(has);
    targets
}

fn all_faults() -> BTreeSet<String> {
    fault_kinds().iter().map(|k| k.0.to_string()).collect()
}

#[derive(Default)]
struct Registry {
    next: u64,
    sessions: BTreeMap<u64, Arc<Handle>>,
    application: Option<u64>,
}

pub struct EngineHost {
    settings: HostSettings,
    registry: Mutex<Registry>,
}

fn invalid<T>(detail: impl Into<String>) -> SessionResult<T> {
    Err(SessionError::InvalidArgument { detail: detail.into() })
}

fn unsupported<T>(operation: &'static str, detail: impl Into<String>) -> SessionResult<T> {
    Err(SessionError::Unsupported { operation, detail: detail.into() })
}

fn channel(id: &str, slot: Option<&str>, kind: ChannelKind, can_inject: bool) -> ChannelDescriptor {
    ChannelDescriptor {
        id: ChannelId(id.into()),
        aliases: Vec::new(),
        domain: slot.map_or(Domain::World, |s| Domain::Slot(SlotId(s.into()))),
        kind,
        can_inject,
    }
}

fn signal(id: &str, layer: SignalLayer, unit: &str) -> SignalDescriptor {
    SignalDescriptor { id: SignalId(id.into()), layer, unit: unit.into() }
}

fn buttons(keys: &[&str]) -> BTreeSet<String> {
    keys.iter().map(|&key| key.into()).collect()
}

/// The emulated board's channels and signals are named after its Linux
/// processor (`ap.`) and its MCU (`mcu.`): the same ids after the slot names
/// the description gives them, navigating one first.
pub(crate) fn on_slots(id: &str, slots: &[String; 2]) -> String {
    [("ap.", &slots[0]), ("mcu.", &slots[1])]
        .into_iter()
        .find_map(|(wire, slot)| Some(format!("{slot}.{}", id.strip_prefix(wire)?)))
        .unwrap_or_else(|| id.into())
}

/// The emulated board's two slots; its own names for a robot without them.
pub(crate) fn board_slots(robot: &Robot) -> [String; 2] {
    <[String; 2]>::try_from(crate::description::lanes(&robot.processors)).unwrap_or_else(|_| ["ap".into(), "mcu".into()])
}

fn slots(execution: Execution, names: &[String; 2]) -> BTreeMap<SlotId, SlotCapabilities> {
    names
        .iter()
        .map(|slot| {
            let caps = SlotCapabilities {
                execution,
                operations: BTreeSet::new(),
            };
            (SlotId(slot.clone()), caps)
        })
        .collect()
}

/// What the native adapter implements for the robot `value` names.
pub fn native_capabilities(value: Option<&str>) -> Result<Capabilities, String> {
    Ok(native_for(&chosen(value)?.robot))
}

fn native_for(robot: &Robot) -> Capabilities {
    use SessionOperation::*;
    let library = SlotCapabilities {
        execution: Execution::Native,
        operations: BTreeSet::new(),
    };
    Capabilities {
        operations: [Start, RunUntil, Resume, Pause, Stop, Reset, SetPace, Step, Observation, Metrics, Events, ConfigureTrace, Inject]
            .into_iter()
            .collect(),
        deadlines: DeadlineSupport::Any { resolution: VirtualDuration(MS) },
        input_landing: LandingSupport::Any { resolution: VirtualDuration(MS) },
        pace_while_running: true,
        pace_factors: true,
        event_timing: StampTiming::Exact,
        slots: robot.processors.iter().filter(|p| p.role != Role::Neither)
            .map(|p| (SlotId(p.name.clone()), library.clone())).collect(),
        channels: ["start", "dock", "spot"]
            .iter()
            .map(|key| channel(&format!("panel.key.{key}"), None, ChannelKind::DigitalLine, false))
            // What a firmware library prints.
            .chain(crate::description::lanes(&robot.processors).iter().map(String::as_str).chain([crate::description::ALL]).map(
                |slot| channel(&format!("{slot}.console"), None, ChannelKind::ByteStream(Direction::Tx), false),
            ))
            .collect(),
        signals: vec![
            signal("wheel.left.duty", SignalLayer::Actuator, "1"),
            signal("wheel.right.duty", SignalLayer::Actuator, "1"),
        ],
        focus_mcu: robot.slot(Role::Motion).map(|name| SlotId(name.into())),
        // A control tick contains four physics integrations.
        sync_step: true,
        native_tick: true,
        // The turret cap's switch is an input of firmware sessions only.
        buttons: buttons(&robot.buttons()).into_iter().chain(["cap".into()]).collect(),
        fault_kinds: all_faults(),
        drive: false,
        milestones: BTreeSet::new(),
        commands: &[],
        mcu_console: None,
    }
}

/// What the emulated adapter implements for the robot `value` names, when its
/// Start/Clean press may be asked for at `start_press_at`.
pub fn emulated_capabilities(value: Option<&str>, start_press_at: Option<VirtualTime>) -> Result<Capabilities, String> {
    Ok(emulated_for(&board_slots(&chosen(value)?.robot), start_press_at))
}

fn emulated_for(names: &[String; 2], start_press_at: Option<VirtualTime>) -> Capabilities {
    use SessionOperation::*;
    let tx = ChannelKind::ByteStream(Direction::Tx);
    let rx = ChannelKind::ByteStream(Direction::Rx);
    Capabilities {
        operations: [Start, RunUntil, Resume, Pause, Stop, SetPace, Observation, Metrics, Events, ConfigureTrace, Inject]
            .into_iter()
            .collect(),
        deadlines: DeadlineSupport::ConfiguredEnd,
        input_landing: LandingSupport::NextBoundary { preloaded: start_press_at.into_iter().collect() },
        pace_while_running: false,
        pace_factors: false,
        event_timing: StampTiming::Exact,
        slots: slots(Execution::Emulated, names),
        channels: vec![
            channel(&on_slots("ap.uart0.tx", names), Some(&names[0]), tx, false),
            channel(&on_slots("ap.uart0.rx", names), Some(&names[0]), rx, true),
            channel(&on_slots("mcu.usart1.tx", names), Some(&names[1]), tx, false),
            channel(&on_slots("mcu.usart2.tx", names), Some(&names[1]), tx, false),
            channel(&on_slots("mcu.usart2.rx", names), Some(&names[1]), rx, false),
            channel(&on_slots("mcu.spi2", names), Some(&names[1]), ChannelKind::SpiExchange, false),
            channel(&on_slots("mcu.imu.drdy", names), Some(&names[1]), ChannelKind::DigitalLine, false),
            channel(&on_slots("mcu.encoder.left", names), Some(&names[1]), ChannelKind::Encoder, false),
            channel(&on_slots("mcu.encoder.right", names), Some(&names[1]), ChannelKind::Encoder, false),
        ],
        signals: vec![
            signal("lidar.rays", SignalLayer::Sensor, "rays"),
            signal("lidar.data", SignalLayer::Sensor, "on"),
            signal("lidar.sent", SignalLayer::Sensor, "frames"),
            signal("lidar.skipped", SignalLayer::Sensor, "frames"),
            signal("lidar.motor", SignalLayer::Actuator, "on"),
            signal("lidar.drive", SignalLayer::Actuator, "1"),
            signal("lidar.rpm", SignalLayer::GroundTruth, "rpm"),
            signal(&on_slots("mcu.led.pwm_pct", names), SignalLayer::Actuator, "%"),
        ],
        focus_mcu: Some(SlotId(names[1].clone())),
        sync_step: false,
        native_tick: false,
        buttons: buttons(&["start", "dock", "spot"]),
        // The processor link and halts belong to firmware sessions.
        fault_kinds: all_faults().into_iter().filter(|k| !k.starts_with("link_") && k != "processor_halt").collect(),
        drive: false,
        milestones: BTreeSet::new(),
        commands: &[],
        mcu_console: Some(ChannelId(on_slots("mcu.usart1.tx", names))),
    }
}

/// What a session of the emulated board's MCU alone implements, with the slot
/// names `names` and the chip `image`; only its stand-in drives it.
fn alone_for(names: &[String; 2], image: &SlotImage, stand_in: bool) -> Capabilities {
    use SessionOperation::*;
    let mcu = names[1].as_str();
    let link = on_slots("mcu.usart2.rx", names);
    let console = on_slots("mcu.usart1.rx", names);
    let whole = emulated_for(names, None);
    let mut slot = slots(Execution::Emulated, names);
    slot.retain(|id, _| id.0 == mcu);
    // Only an image its owner calls their own can be read back.
    if matches!(image, SlotImage::Custom { .. }) {
        let operations = &mut slot.get_mut(&SlotId(mcu.into())).expect("the MCU's slot").operations;
        operations.extend([SlotOperation::Registers, SlotOperation::ReadPhysicalMemory]);
    }
    Capabilities {
        operations: [Start, RunUntil, Resume, Pause, Stop, SetPace, Step, Observation, Metrics, Events, ConfigureTrace, Inject]
            .into_iter()
            .collect(),
        deadlines: DeadlineSupport::Any { resolution: VirtualDuration(MS) },
        input_landing: LandingSupport::Any { resolution: VirtualDuration(MS) },
        pace_while_running: true,
        pace_factors: true,
        sync_step: true,
        slots: slot,
        channels: whole
            .channels
            .into_iter()
            .filter(|c| c.domain == Domain::Slot(SlotId(mcu.into())))
            // The stand-in's link and the service console take bytes too.
            .map(|c| ChannelDescriptor { can_inject: c.id.0 == link, ..c })
            .chain([channel(&console, Some(mcu), ChannelKind::ByteStream(Direction::Rx), true)])
            .collect(),
        signals: vec![signal(&on_slots("mcu.led.pwm_pct", names), SignalLayer::Actuator, "%")],
        // Placed by hand in a scene with room, and its own switches.
        fault_kinds: ["place", "bin_removed", "cap_pressed"].map(String::from).into(),
        drive: stand_in,
        milestones: [Milestone::McuReply, Milestone::ImuRead].into(),
        ..whole
    }
}

/// What a session of one virtualised processor implements. Its own image's
/// registers and memory can be read.
fn images_for(config: &SessionConfig, robot: &Robot) -> Capabilities {
    use SessionOperation::*;
    let flash = |image: &SlotImage| matches!(image.artifacts(), Some(ImageArtifacts::FlashImage(_)));
    // The programs of the flash image are what talks over the command link.
    let link = config.slots.values().any(flash).then(|| (class_of(robot.board.as_deref()).link)(robot)).flatten();
    let slot = |image: &SlotImage| SlotCapabilities {
        execution: Execution::Emulated,
        operations: match image {
            SlotImage::Custom { .. } => [SlotOperation::Registers, SlotOperation::ReadPhysicalMemory].into(),
            _ => BTreeSet::new(),
        },
    };
    let tx = ChannelKind::ByteStream(Direction::Tx);
    Capabilities {
        operations: [Start, RunUntil, Resume, Pause, Stop, SetPace, Step, Observation, Metrics, Events, ConfigureTrace, Inject]
            .into_iter()
            .collect(),
        deadlines: DeadlineSupport::Any { resolution: VirtualDuration(MS) },
        input_landing: LandingSupport::Any { resolution: VirtualDuration(MS) },
        pace_while_running: true,
        pace_factors: true,
        event_timing: StampTiming::Exact,
        slots: config.slots.iter().map(|(id, image)| (id.clone(), slot(image))).collect(),
        channels: config
            .slots
            .keys()
            .map(|id| channel(&format!("{}.console", id.0), Some(&id.0), tx, false))
            .chain(link.iter().map(|link| channel(&link.console, Some(&link.slot), tx, false)))
            .collect(),
        signals: vec![
            signal("wheel.left.duty", SignalLayer::Actuator, "1"),
            signal("wheel.right.duty", SignalLayer::Actuator, "1"),
        ],
        focus_mcu: None,
        sync_step: true,
        native_tick: false,
        buttons: buttons(&robot.buttons()),
        // One processor: no link, nothing to halt, and no switch under the
        // scanner's cap.
        fault_kinds: all_faults()
            .into_iter()
            .filter(|k| !k.starts_with("link_") && k != "processor_halt" && k != "cap_pressed")
            .collect(),
        drive: false,
        milestones: BTreeSet::new(),
        commands: link.as_ref().map_or(&[], |link| link.commands),
        mcu_console: link.map(|link| ChannelId(link.console)),
    }
}

/// Check a scene's generated geometry as a session would load it: the mesh
/// against its grid, each region of the surface file against the mesh's floor,
/// and the soft bodies. Which surfaces a robot knows is checked when a session
/// with that robot opens the scene.
pub fn check_scene_geometry(
    (width, height, cell, grid): (usize, usize, f64, &str),
    start: [f64; 3],
    mesh: Option<&str>,
    surface: Option<&str>,
    soft: Option<&str>,
) -> Result<(), String> {
    let mesh = mesh.map(|text| crate::scene::mesh::MeshScene::parse(text, width, height, cell, grid)).transpose()?;
    if let Some(text) = surface {
        let surface = crate::scene::floor_relief::Surface::parse(text, width, height, cell, grid, start)?;
        for (i, region) in surface.regions.iter().enumerate() {
            let mesh = mesh.as_ref().ok_or("floor regions need a mesh")?;
            crate::scene::geometry_files::Ground::region_triangles(mesh, i, region)?;
        }
    }
    if let Some(text) = soft {
        for (i, body) in crate::physics::soft::parse(text)?.iter().enumerate() {
            if let Some(mesh) = &mesh {
                body.check_mesh(mesh).map_err(|e| format!("soft body {} {e}", i + 1))?;
            }
        }
    }
    Ok(())
}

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
    pub fn seated_start(&self, at: Option<[f64; 3]>) -> Result<Option<[f64; 3]>, String> {
        seated_start(self.station, self.contacts_ahead_m, at)
    }
}

fn seated_start(station: Option<&str>, ahead: Option<f64>, at: Option<[f64; 3]>) -> Result<Option<[f64; 3]>, String> {
    let berth = station.zip(ahead).zip(at).map(|((station, ahead), at)| Berth::new(station, at, ahead));
    Ok(berth.transpose()?.map(|berth| berth.seated))
}

/// A robot with a station of its own starts a session seated on the scene's,
/// unless the caller places it.
pub(crate) fn seat(spec: &mut crate::library_runner::engine::SceneSpec, robot: &Robot, start: &StartPose) -> SessionResult<()> {
    let at = spec.ground.dock.as_ref().filter(|_| matches!(start, StartPose::Dock)).map(|dock| dock.at);
    let seated = seated_start(robot.station, robot.contacts_ahead_m, at)
        .map_err(|detail| SessionError::InvalidArgument { detail })?;
    spec.start = seated.unwrap_or(spec.start);
    Ok(())
}

/// What the description `value` names says, for a test bench.
pub fn robot_facts(value: &str) -> Result<RobotFacts, String> {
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
        wall_follow: crate::library_runner::names::wall_sensor(robot),
        imu: crate::library_runner::names::imu(robot),
        battery: robot.charging.is_some(),
        charging: crate::library_runner::names::contacts(robot),
        dock_ir: crate::library_runner::names::receivers(robot),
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
pub fn firmware_names(value: Option<&str>) -> Result<String, String> {
    use crate::library_runner::names;
    let selected = chosen(value)?;
    let robot = &selected.robot;
    let mut text = format!("robot {}\nfigures\n", selected.id());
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

/// A firmware library and what it says it is for.
pub struct ExampleFirmware {
    file: PathBuf,
    boards: Option<String>,
    processors: String,
}

/// Ask each of `libraries` what it is for, which loads it; what is no firmware
/// library is left out.
pub fn read_firmware(libraries: &[PathBuf]) -> Vec<ExampleFirmware> {
    let read = |file: &PathBuf| {
        let (boards, processors) = crate::library_runner::loaded::made_for(file)?;
        Some(ExampleFirmware { file: file.clone(), boards, processors })
    };
    libraries.iter().filter_map(read).collect()
}

/// Which of `libraries` a robot is offered first, by slot: one made for its
/// board that is each of its processors, else one for any board that is the
/// whole robot. Nothing is offered for a robot that does not load.
pub fn offered_firmware(value: &str, libraries: &[ExampleFirmware]) -> BTreeMap<String, PathBuf> {
    let value = value.strip_prefix("builtin:").unwrap_or(value);
    let Ok(choice) = crate::description::resolve_value(value) else { return BTreeMap::new() };
    let robot = &choice.robot;
    let lanes = crate::description::lanes(&robot.processors);
    let is = |processors: &str, name: &str| processors.split_whitespace().any(|p| p == name);
    let for_this_board = libraries.iter().find(|library| {
        let board = robot.board.as_deref().unwrap_or_default();
        library.boards.as_deref().is_some_and(|b| is(b, board)) && lanes.iter().all(|lane| is(&library.processors, lane))
    });
    if let Some(library) = for_this_board {
        return lanes.iter().map(|lane| (lane.clone(), library.file.clone())).collect();
    }
    // With one processor, "all" is that one.
    let slot = match &lanes[..] {
        [only] => only.as_str(),
        _ => crate::description::ALL,
    };
    let whole = libraries.iter().find(|l| l.boards.is_none() && is(&l.processors, crate::description::ALL));
    whole.map(|library| (slot.to_string(), library.file.clone())).into_iter().collect()
}

/// The robot `value` names, else the first of the registry.
fn chosen(value: Option<&str>) -> Result<crate::description::Selected, String> {
    crate::description::resolve_value(value.unwrap_or(crate::description::default_id()))
}

/// The model a session configuration carries for a `--robot` value: its id
/// and the source, kept even when the file is byte-identical to a built-in.
pub fn robot_model(value: Option<&str>) -> Result<RobotModel, String> {
    chosen(value).map(|selected| model_of(&selected))
}

fn model_of(selected: &crate::description::Selected) -> RobotModel {
    RobotModel { id: selected.id().to_string(), sdf: PathBuf::from(&selected.source), model_config: None }
}

/// The `lidar ...` command for a scene file: the JSON scene format, or a
/// file that already holds the command; the geometry it names comes with it
/// (see `ground`).
fn scene_command(asset: &Path, start: &StartPose) -> SessionResult<String> {
    let command =
        crate::scene::json::scene_file(asset).map_err(|detail| SessionError::InvalidArgument { detail })?;
    let StartPose::World(pose) = start else { return Ok(command) };
    if pose.position_m[2] != 0.0 || pose.rpy_rad[0] != 0.0 || pose.rpy_rad[1] != 0.0 {
        return unsupported("create", "the planar drive model starts on the floor, level");
    }
    let mut words: Vec<String> = command.split_ascii_whitespace().map(String::from).collect();
    if words.len() < 8 {
        return invalid("short scene command");
    }
    words[4] = pose.position_m[0].to_string();
    words[5] = pose.position_m[1].to_string();
    words[6] = pose.rpy_rad[2].to_string();
    Ok(words.join(" "))
}

/// The station a scene file stands up: its description and `[x, y, yaw]`.
pub fn scene_station(asset: &Path) -> SessionResult<Option<(String, [f64; 3])>> {
    let invalid_scene = |detail: String| SessionError::InvalidArgument { detail };
    let command = scene_command(asset, &StartPose::Dock)?;
    let spec = crate::library_runner::engine::SceneSpec::parse(&command).map_err(invalid_scene)?;
    let read = |placed: crate::dock::Placement| {
        let text = std::fs::read_to_string(&placed.file);
        text.map(|text| (text, placed.at)).map_err(|e| invalid_scene(format!("dock {}: {e}", placed.file.display())))
    };
    spec.ground.dock.map(read).transpose()
}

/// Where the robot `robot` names stands seated in the scene's station, or in
/// its own where the scene stands one, if the scene has a station and the robot
/// has charging contacts.
pub fn scene_berth(asset: &Path, robot: &str) -> Result<Option<Berth>, String> {
    let facts = robot_facts(robot)?;
    let station = scene_station(asset).map_err(|e| e.to_string())?;
    let berth = station.zip(facts.contacts_ahead_m).map(|((description, at), ahead)| {
        Berth::new(facts.station.unwrap_or(&description), at, ahead)
    });
    berth.transpose()
}

fn existing(path: &Path, what: &str) -> SessionResult<()> {
    if path.exists() {
        Ok(())
    } else {
        invalid(format!("{what} {} does not exist", path.display()))
    }
}

/// The clock of a robot whose chips have not started.
fn at_time_zero() -> Clock {
    Clock {
        committed: VirtualTime(0),
        frontier: Frontier::Coherent,
        slots: BTreeMap::new(),
        physics: DomainClock { at: VirtualTime(0), ticks: 0, ticks_per_second: NonZeroU64::new(400).unwrap() },
    }
}

/// What a caller puts on a session beside its configuration.
#[derive(Default)]
pub(crate) struct Attach {
    /// Records the run's telemetry.
    pub telemetry: Option<crate::observe::telemetry::Recorder>,
    /// Asks an emulated Linux to tell the robot's own map.
    pub robot_map: MapRequest,
}

struct Built {
    mode: RunMode,
    processors: Vec<ProcessorSpec>,
    floors: Vec<String>,
    plan: session_loop::RobotPlan,
    capabilities: Capabilities,
    start: Pose,
}

impl EngineHost {
    pub fn new(settings: HostSettings) -> Self {
        Self { settings, registry: Mutex::new(Registry { next: 1, ..Registry::default() }) }
    }

    fn registry(&self) -> std::sync::MutexGuard<'_, Registry> {
        self.registry.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn build(&self, config: &SessionConfig, attach: &Attach) -> SessionResult<Built> {
        if config.battery_soc.is_some_and(|soc| !(0.0..=1.0).contains(&soc)) {
            return invalid("the battery's state of charge lies in 0..1");
        }
        // A session's model belongs to it: read it once.
        let source = config.robot.sdf.to_string_lossy();
        let choice = crate::description::resolve_value(source.strip_prefix("builtin:").unwrap_or(&source))
            .map_err(|detail| SessionError::InvalidArgument { detail })?;
        if choice.id() != config.robot.id {
            return unsupported("create", format!("robot id {} does not match its SDF {}", config.robot.id, source));
        }
        let filled = config.slots.iter().map(|(slot, image)| (slot.0.as_str(), kind_of(image))).collect();
        check_set(&choice.robot, &filled)?;
        let Some(mode) = config.mode() else { return invalid("no processor slot is filled") };
        if mode != RunMode::Native && config.libraries != LibraryOptions::default()
        {
            return unsupported("create", "link, storage and recordings belong to sessions of firmware libraries");
        }
        let robot = &choice.robot;
        let topology = robot.topology();
        let processors = robot.processors.clone();
        let floors = robot.floor_names();
        if let Some(end) = config.end {
            if end.0 == 0 || end.0 > 86_400 * 1000 * MS {
                return invalid("the end of the timeline must lie in (0, 86400 s]");
            }
        }
        existing(&config.scene.asset, "scene")?;
        let command = scene_command(&config.scene.asset, &config.scene.start)?;
        let mut spec = crate::library_runner::engine::SceneSpec::parse(&command)
            .map_err(|detail| SessionError::InvalidArgument { detail })?;
        seat(&mut spec, robot, &config.scene.start)?;
        let start = Pose { position_m: [spec.start[0], spec.start[1], 0.0], rpy_rad: [0.0, 0.0, spec.start[2]] };
        let scene_state = Arc::new(SceneState { revision: 0, config: config.scene.clone(), objects: Vec::new() });
        let slot = |name: &str| &config.slots[&SlotId(name.into())];
        match mode {
            RunMode::Native => {
                let library = |name: &str| -> SessionResult<PathBuf> {
                    let SlotImage::FirmwareLibrary { path } = slot(name) else { unreachable!() };
                    existing(path, &format!("{name} library"))?;
                    Ok(path.clone())
                };
                let sample_ms = match config.recording.signal_interval {
                    None => 200,
                    Some(interval) if interval.0 >= MS && interval.0 % MS == 0 => interval.0 / MS,
                    Some(_) => return invalid("native samples are whole milliseconds"),
                };
                options::check(&choice.robot, config)?;
                let hash = |bytes: &[u8]| format!("fnv1a64:{:016x}", crate::fnv1a64(bytes));
                let scene_bytes = std::fs::read(&config.scene.asset)
                    .map_err(|e| SessionError::InvalidArgument { detail: format!("scene: {e}") })?;
                let identity = vec![
                    ("robot_sdf", hash(choice.text().as_bytes())),
                    ("scene", hash(&scene_bytes)),
                    ("start", format!("{:?},{:?},{:?}", spec.start[0], spec.start[1], spec.start[2])),
                    ("seed", config.seed.to_string()),
                ];
                let selected = Arc::new(choice.robot);
                let capabilities = native_for(&selected);
                let libraries = config.slots.keys().map(|slot| Ok((slot.0.clone(), library(&slot.0)?))).collect::<SessionResult<Vec<_>>>()?;
                let mut graph = crate::library_runner::engine::Graph::of(selected, &libraries)
                    .map_err(|detail| SessionError::InvalidArgument { detail })?;
                if let Some(link) = &config.libraries.link {
                    link.check().map_err(|detail| SessionError::InvalidArgument { detail })?;
                    if let Err(detail) = graph.join(link.clone()) {
                        return unsupported("create", detail);
                    }
                }
                graph.storage = config.libraries.storage.clone();
                graph.seed = config.seed;
                graph.record = config.libraries.record.clone();
                graph.identity = identity;
                let battery_soc = config.battery_soc;
                let initial = crate::robot_classes::library_clock(0, &processors);
                let class = class_of(graph.robot.board.as_deref());
                let setup = move |readouts| crate::robot_classes::Setup {
                    processors: crate::robot_classes::Processors::Libraries(graph.clone()),
                    scene: spec.clone(),
                    end: None,
                    sample_ms,
                    scene_state: scene_state.clone(),
                    readouts,
                    battery_soc,
                    trace: false,
                    telemetry: None,
                    map_request: Default::default(),
                    pace: Pace::Maximum,
                    scheduled: Vec::new(),
                    options: Default::default(),
                };
                let plan = session_loop::RobotPlan {
                    setup: Box::new(setup),
                    class,
                    manner: Manner { backend: "robot", self_paced: false, live_inputs: false },
                    end: config.end,
                    initial,
                    scheduled: None,
                };
                Ok(Built { mode, processors, floors, plan, capabilities, start })
            }
            // Chips a session steps and paces: one processor that does both, or
            // the board's MCU without its Linux processor. A pair of them runs
            // on the board.
            _ if topology == Topology::Direct
                || (topology == Topology::Distributed
                    && !config.slots.contains_key(&SlotId(board_slots(&choice.robot)[0].clone()))) =>
            {
                let robot = Arc::new(choice.robot);
                self.build_images(config, robot, mode, spec, scene_state, start, attach.robot_map.clone())
            }
            RunMode::VendorEmulated | RunMode::CustomEmulated | RunMode::ProcessorGraph => {
                let map = attach.robot_map.clone();
                self.build_emulated(config, Arc::new(choice.robot), mode, spec, command, start, scene_state, processors, map)
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn build_images(
        &self,
        config: &SessionConfig,
        robot: Arc<Robot>,
        mode: RunMode,
        spec: crate::library_runner::engine::SceneSpec,
        scene_state: Arc<SceneState>,
        start: Pose,
        robot_map: MapRequest,
    ) -> SessionResult<Built> {
        let names = board_slots(&robot);
        // The board's MCU without its Linux processor.
        let alone = robot.topology() == Topology::Distributed;
        options::check(&robot, config)?;
        for (slot, image) in &config.slots {
            match (alone, image.artifacts()) {
                (true, Some(ImageArtifacts::Raw(firmware))) => existing(firmware, "MCU image")?,
                (true, _) => return unsupported("create", RAW_MCU_IMAGE_ONLY),
                (false, Some(ImageArtifacts::FlashImage(flash))) => existing(flash, "flash image")?,
                (false, Some(ImageArtifacts::Kernel { image, tree, initrd })) => {
                    existing(image, "kernel image")?;
                    existing(tree, "device tree")?;
                    if let Some(initrd) = initrd {
                        existing(initrd, "initial RAM disk")?;
                    }
                }
                (false, _) => {
                    let detail = format!("slot {} boots from a flash image, or from a kernel and its device tree", slot.0);
                    return unsupported("create", detail);
                }
            }
        }
        let images: BTreeMap<String, SlotImage> =
            config.slots.iter().map(|(slot, image)| (slot.0.clone(), image.clone())).collect();
        let sample_ms = config.recording.signal_interval.map_or(200, |interval| (interval.0 / MS).max(1));
        let (board_view, without_stand_in) = (config.board.board_access, config.board.without_stand_in);
        let (capabilities, backend) = if alone {
            (alone_for(&names, &config.slots[&SlotId(names[1].clone())], !without_stand_in), "emulated")
        } else {
            (images_for(config, &robot), "robot")
        };
        let processors = robot.processors.clone();
        let floors = robot.floor_names();
        let (seed, battery_soc) = (config.seed, config.battery_soc);
        let class = class_of(robot.board.as_deref());
        let setup = move |readouts| crate::robot_classes::Setup {
            processors: crate::robot_classes::Processors::Images {
                robot: robot.clone(),
                images: images.clone(),
                seed,
            },
            scene: spec.clone(),
            end: None,
            sample_ms,
            scene_state: scene_state.clone(),
            readouts,
            battery_soc,
            trace: false,
            telemetry: None,
            map_request: robot_map.clone(),
            pace: Pace::Maximum,
            scheduled: Vec::new(),
            options: if alone {
                ClassOptions::RoborockS50(roborock_s50::Options {
                    board_view,
                    without_stand_in,
                    ..Default::default()
                })
            } else {
                ClassOptions::None
            },
        };
        let plan = session_loop::RobotPlan {
            setup: Box::new(setup),
            class,
            manner: Manner { backend, self_paced: false, live_inputs: alone },
            end: config.end,
            initial: at_time_zero(),
            scheduled: None,
        };
        Ok(Built { mode, processors, floors, plan, capabilities, start })
    }

    fn build_emulated(
        &self,
        config: &SessionConfig,
        robot: Arc<Robot>,
        mode: RunMode,
        spec: crate::library_runner::engine::SceneSpec,
        scene: String,
        start: Pose,
        scene_state: Arc<SceneState>,
        processors: Vec<ProcessorSpec>,
        robot_map: MapRequest,
    ) -> SessionResult<Built> {
        let names = board_slots(&robot);
        let floors = robot.floor_names();
        let [ap_slot, mcu_slot] = [names[0].as_str(), names[1].as_str()];
        options::check(&robot, config)?;
        let mut capabilities = emulated_for(&names, config.board.start_press_at);
        if config.board.board_access {
            capabilities.deadlines = DeadlineSupport::Any { resolution: VirtualDuration(500_000) };
        }
        // Only an image its owner calls their own can be read back.
        if matches!(config.slots.get(&SlotId(mcu_slot.into())), Some(SlotImage::Custom { .. })) {
            let operations = &mut capabilities.slots.get_mut(&SlotId(mcu_slot.into())).unwrap().operations;
            operations.extend([SlotOperation::Registers, SlotOperation::ReadPhysicalMemory]);
        }
        let mut library = |name: &str| -> SessionResult<Option<PathBuf>> {
            let id = SlotId(name.into());
            let SlotImage::RegisterLibrary { path } = &config.slots[&id] else {
                return Ok(None);
            };
            existing(path, &format!("{name} register library"))?;
            capabilities.slots.get_mut(&id).unwrap().execution = Execution::Native;
            Ok(Some(path.clone()))
        };
        let ap_is_library = library(ap_slot)?.is_some();
        let mcu_is_library = library(mcu_slot)?.is_some();
        let artifacts = |name: &str| match config.slots[&SlotId(name.into())].artifacts() {
            Some(artifacts) => artifacts,
            None => unreachable!("a processor slot has no boot image"),
        };
        if !mcu_is_library {
            let ImageArtifacts::Raw(firmware) = artifacts(mcu_slot) else {
                return unsupported("create", RAW_MCU_IMAGE_ONLY);
            };
            existing(firmware, "MCU image")?;
        }
        // Never locate a worker, Linux directory or shared emulator for a
        // local AP.
        let (unicorn, shim, worker) = if ap_is_library {
            (PathBuf::new(), PathBuf::new(), None)
        } else {
            match artifacts(ap_slot) {
                ImageArtifacts::BootDirectory { root, kernel } => {
                    existing(root, "AP boot directory")?;
                    if let Some(kernel) = kernel { existing(kernel, "kernel image")?; }
                }
                ImageArtifacts::FlashImage(image) => existing(image, "flash image")?,
                _ => return unsupported("create", "the emulated AP boots from a boot directory or a flash image"),
            }
            let (Some(unicorn), Some(shim)) = (&self.settings.unicorn_library, &self.settings.shim_dir) else {
                return invalid("emulated sessions need this host's Unicorn library and shim directory");
            };
            let worker = match crate::processor::allwinner_r16::locate(self.settings.unicorn_worker.as_deref()) {
                Ok(worker) => worker,
                Err(error) => return invalid(error),
            };
            (unicorn.clone(), shim.clone(), Some(worker))
        };
        if let Pace::Factor(_) = config.pace {
            return unsupported("create", "the board paces at 1x or not at all");
        }
        // A board that boots Linux takes its one timed press before the start.
        let scheduled = config.board.start_press_at.map(|at| session_loop::Scheduled {
            at,
            button: "start",
            refusal: format!("the board schedules only one Start/Clean press, at {} s", at.0 as f64 / 1e9),
        });
        let class = class_of(robot.board.as_deref());
        let images: BTreeMap<String, SlotImage> =
            config.slots.iter().map(|(slot, image)| (slot.0.clone(), image.clone())).collect();
        let (seed, battery_soc) = (config.seed, config.battery_soc);
        let chosen = (config.coupling == Coupling::Parallel, config.board.clone());
        let scene_name = config.scene.asset.file_name().map_or_else(String::new, |n| n.to_string_lossy().into_owned());
        let record_slam = config.board.record_slam.clone().map(|path| (path, scene_name));
        let setup = move |readouts| {
            let (parallel, board) = chosen.clone();
            crate::robot_classes::Setup {
                processors: crate::robot_classes::Processors::Images { robot: robot.clone(), images: images.clone(), seed },
                scene: spec.clone(),
                end: None,
                sample_ms: 200,
                scene_state: scene_state.clone(),
                readouts,
                battery_soc,
                trace: false,
                telemetry: None,
                map_request: robot_map.clone(),
                pace: Pace::Maximum,
                scheduled: Vec::new(),
                options: ClassOptions::RoborockS50(roborock_s50::Options {
                    scene: scene.clone(),
                    unicorn: unicorn.clone(),
                    shim: shim.clone(),
                    worker: worker.clone(),
                    parallel,
                    speed: board.ap_speed,
                    map_saving: board.map_saving,
                    record_slam: record_slam.clone(),
                    magnetic_field_ut: board.magnetic_field_ut,
                    board_view: board.board_access,
                    ..Default::default()
                }),
            }
        };
        let plan = session_loop::RobotPlan {
            setup: Box::new(setup),
            class,
            manner: Manner { backend: "emulated", self_paced: true, live_inputs: true },
            end: config.end,
            initial: at_time_zero(),
            scheduled,
        };
        Ok(Built { mode, processors, floors, plan, capabilities, start })
    }

    /// `create` with everything a caller can put on a session.
    pub(crate) fn create_attached(
        &self,
        role: SessionRole,
        config: SessionConfig,
        attach: Attach,
    ) -> SessionResult<Arc<Handle>> {
        crate::library_runner::stuck_library::check()
            .map_err(|detail| SessionError::BackendFailure { backend: "robot".into(), detail })?;
        let built = self.build(&config, &attach)?;
        let mut registry = self.registry();
        if role == SessionRole::Application && registry.application.is_some() {
            return Err(SessionError::InvalidState {
                state: None,
                detail: "the application session exists; replace it through its owner".into(),
            });
        }
        let serial = registry.next;
        let id = SessionId::from_serial(serial).ok_or(SessionError::InvalidState {
            state: None,
            detail: "session identifiers exhausted".into(),
        })?;
        registry.next = serial.checked_add(1).ok_or(SessionError::InvalidState {
            state: None,
            detail: "session identifiers exhausted".into(),
        })?;
        let initial = match built.mode {
            RunMode::Native => crate::robot_classes::library_clock(0, &built.processors),
            _ => at_time_zero(),
        };
        let handle = Arc::new(Handle::new(HandleParts {
            id,
            role,
            mode: built.mode,
            config,
            capabilities: built.capabilities,
            plan: built.plan,
            initial,
            start: built.start,
            telemetry: attach.telemetry,
            readouts: Default::default(),
            processors: built.processors,
            floors: built.floors,
        }));
        registry.sessions.insert(serial, handle.clone());
        if role == SessionRole::Application {
            registry.application = Some(serial);
        }
        Ok(handle)
    }
}

fn kind_of(image: &SlotImage) -> ImageKind {
    match image {
        SlotImage::Vendor { .. } | SlotImage::Custom { .. } => ImageKind::Image,
        SlotImage::RegisterLibrary { .. } => ImageKind::RegisterLibrary,
        SlotImage::FirmwareLibrary { .. } => ImageKind::FirmwareLibrary,
    }
}

fn check_set(robot: &Robot, filled: &BTreeMap<&str, ImageKind>) -> SessionResult<()> {
    crate::description::check(robot, filled).map_err(|r| SessionError::Refused { code: r.code, detail: r.detail })
}

/// Whether the robot `value` names may run with `filled`, a kind for each
/// filled slot.
pub fn check(value: &str, filled: &BTreeMap<&str, ImageKind>) -> SessionResult<()> {
    let robot = chosen(Some(value)).map_err(|detail| SessionError::InvalidArgument { detail })?.robot;
    check_set(&robot, filled)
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
            images: if wired { crate::description::image_forms(&p.chip) } else { &[] },
        })
        .collect()
}

/// The commands a run of the robot's flash image takes.
fn commands(robot: &Robot) -> &'static [RobotCommand] {
    (class_of(robot.board.as_deref()).link)(robot).map_or(&[], |link| link.commands)
}

fn describe(model: RobotModel, robot: &Robot) -> RobotDescriptor {
    let mut native = native_for(robot);
    if crate::description::board_wired(robot) && robot.topology() == Topology::Distributed {
        let emulated = emulated_for(&board_slots(robot), None);
        native.channels.extend(emulated.channels);
        native.signals.extend(emulated.signals);
    }
    RobotDescriptor {
        model,
        slots: robot.processors.iter().filter(|p| p.role != Role::Neither).map(|p| {
            let role = if p.role == Role::Motion { SlotRole::Microcontroller } else { SlotRole::ApplicationProcessor };
            (SlotId(p.name.clone()), role)
        }).collect(),
        focus_mcu: native.focus_mcu,
        channels: native.channels,
        scenes: Vec::new(),
        signals: native.signals,
        geometry: robot.geometry(),
        profile: robot.model.profile,
        processors: processor_info(robot),
        library_robot_map: crate::description::LIBRARIES_TELL_THE_MAP,
        choices: crate::description::choices(robot)
            .into_iter()
            .map(|set| set.into_iter().map(|(slot, kind)| (SlotId(slot.into()), kind)).collect())
            .collect(),
        libraries_only: crate::description::libraries_only(robot),
        board_names: crate::description::board_names(robot),
        buttons: robot.buttons(),
        keys_on_robot: robot.keys_on_robot(),
        commands: commands(robot),
        removable: robot.removable_parts().map(|part| (part, robot.fitted_at_start(part))).collect(),
    }
}

impl SessionHost for EngineHost {
    fn catalog(&self, extra: &[PathBuf]) -> SessionResult<Vec<RobotDescriptor>> {
        let extra = extra.iter().map(|path| path.to_string_lossy());
        crate::description::builtin_model_ids().iter().map(|id| (*id).into()).chain(extra).map(|value| {
            match crate::description::resolve_value(&value) {
                Ok(found) => Ok(describe(model_of(&found), &found.robot)),
                Err(message) => invalid(message),
            }
        }).collect()
    }

    fn create(&self, role: SessionRole, config: SessionConfig) -> SessionResult<Arc<dyn Session>> {
        Ok(self.create_attached(role, config, Attach::default())?)
    }

    fn list(&self) -> SessionResult<Vec<SessionInfo>> {
        let sessions: Vec<Arc<Handle>> = self.registry().sessions.values().cloned().collect();
        sessions.iter().map(|s| s.info()).collect()
    }

    fn session(&self, id: SessionId) -> SessionResult<Arc<dyn Session>> {
        match self.registry().sessions.get(&id.serial()) {
            Some(handle) => Ok(handle.clone()),
            None => invalid("no such session"),
        }
    }

    fn application_session(&self) -> SessionResult<Option<Arc<dyn Session>>> {
        let registry = self.registry();
        Ok(registry
            .application
            .and_then(|serial| registry.sessions.get(&serial))
            .map(|handle| handle.clone() as Arc<dyn Session>))
    }

    fn destroy(&self, key: SessionKey) -> SessionResult<()> {
        let handle = {
            let mut registry = self.registry();
            let Some(handle) = registry.sessions.get(&key.id.serial()) else {
                return invalid("no such session");
            };
            let current = handle.info()?.key;
            if current != key {
                return Err(SessionError::InvalidState { state: None, detail: "stale session key".into() });
            }
            if registry.application == Some(key.id.serial()) {
                registry.application = None;
            }
            registry.sessions.remove(&key.id.serial()).unwrap()
        };
        debug_assert_eq!(handle.id(), key.id);
        handle.destroy();
        Ok(())
    }
}

#[cfg(test)]
mod tests;

#[test]
fn compass_field_preserves_dock_approach_and_explicit_start_override() {
    let path = std::env::temp_dir().join(format!("sweepersim-field-start-{}.json", std::process::id()));
    std::fs::write(&path, r#"{"width":1,"height":1,"cell":4,"grid":".",
        "start":[3,3,3],"dockApproach":[1,2,0.5],"dockFile":"dock.sdf",
        "dock":[0,1.5,0],"magneticFieldUt":[12.5,0,-42]}"#).unwrap();
    let approach = scene_command(&path, &StartPose::Dock).unwrap();
    let at = Pose { position_m: [2., 1., 0.], rpy_rad: [0., 0., -0.5] };
    let world = scene_command(&path, &StartPose::World(at)).unwrap();
    std::fs::remove_file(path).unwrap();
    assert!(approach.starts_with("lidar 1 1 4 1 2 0.5 . "));
    assert!(approach.contains("dock=0,1.5,0,"));
    assert!(approach.contains("magneticFieldUt=12.5,0,-42"));
    assert_eq!(world, approach.replacen(" 1 2 0.5 ", " 2 1 -0.5 ", 1));
}
