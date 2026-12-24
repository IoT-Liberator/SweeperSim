// SPDX-License-Identifier: Apache-2.0
//! Engine host: the session registry and the loop that drives a session's robot
//! behind the `session` contract, shared by the headless runner and, later, the
//! app and the MCP server.
//!
//! Each session owns its robot on one thread (`sweepersim-robot`) behind a
//! mailbox; client calls are validated against the published state and
//! capabilities. Several sessions can exist in one process, each with its own
//! robot, with a process-wide limit on the map dump directory.

mod handle;
pub mod json;
mod session_loop;
mod store;

pub(crate) use handle::Command;
pub(crate) use session_loop::{drive, Commands, Done, Manner};
/// Guest code per AP slice, for emulated sessions (`CreateOptions::ap_speed`).
pub use crate::s50_board::ApSpeed;
pub use crate::scene::grid_boxes::MagneticField;
pub use crate::robot::ImageKind;

use crate::session::*;
use crate::robot::{ProcessorSpec, Role, Robot, Topology};
use handle::{Handle, HandleParts};
use std::{
    collections::{BTreeMap, BTreeSet},
    io::Write,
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

/// Adapter-only options outside the contract.
#[derive(Default)]
pub struct CreateOptions {
    /// Receives the observer text projection of the run: the lines the v1
    /// entry points print, minus the replies to the adapter's own pause and
    /// trace commands. A migration aid for parity checks.
    pub observer_text: Option<Box<dyn Write + Send>>,
    /// Emulated sessions only: how much guest code a 0.5 ms slice of AP time
    /// buys, as a multiple of the original model's (see `ApSpeed`; the default
    /// is 4, a native session refuses any other value).
    pub ap_speed: ApSpeed,
    /// Emulated sessions only: the phone app's "Map saving" on the robot's
    /// fresh data partition. Off by default.
    pub map_saving: bool,
    /// Optional headless override of the scene's field in microtesla.
    pub magnetic_field_ut: Option<MagneticField>,
    /// The pack's state of charge at time zero, 0..1; none is the model's.
    pub battery_soc: Option<f64>,
    /// Native sessions of a two-processor robot: the processor link instead
    /// of same-step delivery.
    pub link: Option<LinkConfig>,
    /// Native sessions: record what each library is given and returns.
    pub record: Option<RecordInputs>,
    /// Native sessions: the directory where the slots' persistent storage is
    /// read from and written back to.
    pub storage: Option<PathBuf>,
    /// Emulated sessions only, for a test bench: publish the board's sensor
    /// view as signals under the names of `docs/firmware-names.md`, and allow any virtual time as a `run_until`
    /// deadline (the board pauses at the first AP slice at or after it).
    pub board_access: bool,
}

pub use crate::library_runner::link::{LinkConfig, LinkFaultKind, LinkFaultRule};
pub use crate::library_runner::engine::replay::{recorded_processors, replay, Difference as ReplayDifference, Report as ReplayReport};

/// A recording of what the libraries are given and answer.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RecordInputs {
    pub path: PathBuf,
    /// First step (1 ms) recorded. A replay starts its libraries fresh, so
    /// only a recording from 0 reproduces a stateful firmware.
    pub from_ms: u64,
    /// First step not recorded.
    pub to_ms: Option<u64>,
    /// Recording ends at the first step boundary past this size.
    pub max_bytes: u64,
    /// Only the steps of one slot, 0 AP or 1 MCU.
    pub slot: Option<u8>,
}

/// The fault and disturbance kinds, each with its targets and numeric
/// parameters, for `Input::Fault` with a `FaultTarget::ModelPart`.
pub fn fault_kinds() -> &'static [(&'static str, &'static [&'static str], &'static [&'static str])] {
    crate::physics::disturbances::KINDS
}

/// The targets of a fault of `kind`, whose list in [`fault_kinds`] is
/// `listed`, on a robot with these processor slots and floor sensors.
pub fn fault_targets<'a>(kind: &str, listed: &[&'a str], slots: &'a [String], floors: &'a [String]) -> Vec<&'a str> {
    crate::physics::disturbances::targets(kind, listed, slots, floors)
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

fn buttons() -> BTreeSet<String> {
    ["start", "dock", "spot"].into_iter().map(String::from).collect()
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
    <[String; 2]>::try_from(crate::robot::lanes(&robot.processors)).unwrap_or_else(|_| ["ap".into(), "mcu".into()])
}

fn slots(execution: Execution, names: &[String; 2]) -> BTreeMap<SlotId, SlotCapabilities> {
    names
        .iter()
        .map(|slot| {
            let caps = SlotCapabilities {
                execution,
                instruction_step: StepSupport::Unsupported,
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
        instruction_step: StepSupport::Unsupported,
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
            .chain(crate::robot::lanes(&robot.processors).iter().map(String::as_str).chain([crate::robot::ALL]).map(
                |slot| channel(&format!("{slot}.console"), None, ChannelKind::ByteStream(Direction::Tx), false),
            ))
            .collect(),
        signals: vec![
            signal("wheel.left.duty", SignalLayer::Actuator, "1"),
            signal("wheel.right.duty", SignalLayer::Actuator, "1"),
        ],
        focus_mcu: robot.slot(Role::Motion).map(|name| SlotId(name.into())),
        peripheral_step: false,
        // A control tick contains four physics integrations.
        world_step: false,
        sync_step: true,
        native_tick: true,
        replay: false,
        snapshots: BTreeSet::new(),
        pins_drivable: BTreeSet::new(),
        // The turret cap's switch is an input of firmware sessions only.
        buttons: buttons().into_iter().chain(["cap".into()]).collect(),
        world_edit: false,
        fault_kinds: all_faults(),
        conditions: BTreeSet::new(),
        matchers: BTreeSet::new(),
    }
}

/// What the emulated adapter implements for the robot `value` names.
pub fn emulated_capabilities(value: Option<&str>) -> Result<Capabilities, String> {
    Ok(emulated_for(&board_slots(&chosen(value)?.robot)))
}

fn emulated_for(names: &[String; 2]) -> Capabilities {
    use SessionOperation::*;
    let tx = ChannelKind::ByteStream(Direction::Tx);
    let rx = ChannelKind::ByteStream(Direction::Rx);
    Capabilities {
        operations: [Start, RunUntil, Resume, Pause, Stop, SetPace, Observation, Metrics, Events, ConfigureTrace, Inject]
            .into_iter()
            .collect(),
        deadlines: DeadlineSupport::ConfiguredEnd,
        input_landing: LandingSupport::NextBoundary { preloaded: vec![crate::s50_board::PRESS_AT] },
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
        peripheral_step: false,
        world_step: false,
        sync_step: false,
        native_tick: false,
        replay: false,
        snapshots: BTreeSet::new(),
        pins_drivable: BTreeSet::new(),
        buttons: buttons(),
        world_edit: false,
        // The processor link and halts belong to firmware sessions.
        fault_kinds: all_faults().into_iter().filter(|k| !k.starts_with("link_") && k != "processor_halt").collect(),
        conditions: BTreeSet::new(),
        matchers: BTreeSet::new(),
    }
}

/// What a session of the emulated board's MCU alone implements, with the slot
/// names `names` and the chip `image`.
fn alone_for(names: &[String; 2], image: &SlotImage) -> Capabilities {
    use SessionOperation::*;
    let mcu = names[1].as_str();
    let whole = emulated_for(names);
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
        channels: whole.channels.into_iter().filter(|c| c.domain == Domain::Slot(SlotId(mcu.into()))).collect(),
        signals: vec![signal(&on_slots("mcu.led.pwm_pct", names), SignalLayer::Actuator, "%")],
        fault_kinds: BTreeSet::new(),
        ..whole
    }
}

/// What a session of one virtualised processor implements. Its own image's
/// registers and memory can be read.
fn images_for(config: &SessionConfig) -> Capabilities {
    use SessionOperation::*;
    let slot = |image: &SlotImage| SlotCapabilities {
        execution: Execution::Emulated,
        instruction_step: StepSupport::Unsupported,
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
        channels: config.slots.keys().map(|id| channel(&format!("{}.console", id.0), Some(&id.0), tx, false)).collect(),
        signals: vec![
            signal("wheel.left.duty", SignalLayer::Actuator, "1"),
            signal("wheel.right.duty", SignalLayer::Actuator, "1"),
        ],
        focus_mcu: None,
        peripheral_step: false,
        world_step: false,
        sync_step: true,
        native_tick: false,
        replay: false,
        snapshots: BTreeSet::new(),
        pins_drivable: BTreeSet::new(),
        buttons: ["start", "dock"].into_iter().map(String::from).collect(),
        world_edit: false,
        fault_kinds: all_faults().into_iter().filter(|k| !k.starts_with("link_") && k != "processor_halt").collect(),
        conditions: BTreeSet::new(),
        matchers: BTreeSet::new(),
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
        let mesh = mesh.as_ref().ok_or("floor regions need a mesh")?;
        for (i, region) in surface.regions.iter().enumerate() {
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
pub const ROBOT_RULE: &str = crate::robot::RULE;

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
    pub charging: bool,
    pub bin_switch: bool,
    pub cap_switch: bool,
    pub wheel_currents: bool,
    pub fan_tach: bool,
}

/// What the description `value` names says, for a test bench.
pub fn robot_facts(value: &str) -> Result<RobotFacts, String> {
    let choice = crate::robot::resolve_value(value)?;
    let robot = &choice.robot;
    Ok(RobotFacts {
        id: choice.id().to_string(),
        profile: robot.model.profile,
        slots: crate::robot::lanes(&robot.processors),
        board: crate::robot::emulated(robot),
        direct: robot.topology() == Topology::Direct,
        radius_m: robot.radius,
        lidar: robot.lidar.map(|l| (l.bins, l.range, l.hz)),
        floor_sensors: robot.floor_names(),
        charging: robot.charging.is_some(),
        bin_switch: robot.switches.is_some(),
        cap_switch: robot.model.lds_cap_trigger.is_some(),
        wheel_currents: robot.model.wheel_motor.is_some(),
        fan_tach: robot.motor_feedback.is_some(),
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
    let processors = crate::robot::lanes(&robot.processors)
        .into_iter()
        .filter_map(|lane| robot.processors.iter().find(|p| p.name == lane))
        .map(|p| (p.name.as_str(), p.role))
        .chain([(crate::robot::ALL, crate::robot::Role::Both)]);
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

/// Which of `libraries` a robot is offered first, by slot: one made for its
/// board that is each of its processors, else one for any board that is the
/// whole robot. Each library says itself what it is for; nothing is offered
/// for a robot that does not load.
pub fn offered_firmware(value: &str, libraries: &[PathBuf]) -> BTreeMap<String, PathBuf> {
    let value = value.strip_prefix("builtin:").unwrap_or(value);
    let Ok(choice) = crate::robot::resolve_value(value) else { return BTreeMap::new() };
    let robot = &choice.robot;
    let lanes = crate::robot::lanes(&robot.processors);
    let made: Vec<_> = libraries.iter().filter_map(|file| Some((file, crate::library_runner::firmware::made_for(file)?))).collect();
    let is = |processors: &str, name: &str| processors.split_whitespace().any(|p| p == name);
    let for_this_board = made.iter().find(|(_, (boards, processors))| {
        let board = robot.board.as_deref().unwrap_or_default();
        boards.as_deref().is_some_and(|b| is(b, board)) && lanes.iter().all(|lane| is(processors, lane))
    });
    if let Some((file, _)) = for_this_board {
        return lanes.iter().map(|lane| (lane.clone(), file.to_path_buf())).collect();
    }
    // With one processor, "all" is that one.
    let slot = match &lanes[..] {
        [only] => only.as_str(),
        _ => crate::robot::ALL,
    };
    let whole = made.iter().find(|(_, (boards, processors))| boards.is_none() && is(processors, crate::robot::ALL));
    whole.map(|(file, _)| (slot.to_string(), file.to_path_buf())).into_iter().collect()
}

/// The robot `value` names, else the first of the registry.
fn chosen(value: Option<&str>) -> Result<crate::robot::Selected, String> {
    crate::robot::resolve_value(value.unwrap_or(crate::robot::default_id()))
}

/// The model a session configuration carries for a `--robot` value: its id
/// and the source, kept even when the file is byte-identical to a built-in.
pub fn robot_model(value: Option<&str>) -> Result<RobotModel, String> {
    chosen(value).map(|selected| model_of(&selected))
}

fn model_of(selected: &crate::robot::Selected) -> RobotModel {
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

    fn build(&self, config: &SessionConfig, options: &CreateOptions) -> SessionResult<Built> {
        if options.battery_soc.is_some_and(|soc| !(0.0..=1.0).contains(&soc)) {
            return invalid("the battery's state of charge lies in 0..1");
        }
        // A session's model belongs to it: read it once.
        let source = config.robot.sdf.to_string_lossy();
        let choice = crate::robot::resolve_value(source.strip_prefix("builtin:").unwrap_or(&source))
            .map_err(|detail| SessionError::InvalidArgument { detail })?;
        if choice.id() != config.robot.id {
            return unsupported("create", format!("robot id {} does not match its SDF {}", config.robot.id, source));
        }
        let filled = config.slots.iter().map(|(slot, image)| (slot.0.as_str(), kind_of(image))).collect();
        check_set(&choice.robot, &filled)?;
        let Some(mode) = config.mode() else { return invalid("no processor slot is filled") };
        if mode != RunMode::Native
            && (options.link.is_some() || options.record.is_some() || options.storage.is_some())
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
        let spec = crate::library_runner::engine::SceneSpec::parse(&command)
            .map_err(|detail| SessionError::InvalidArgument { detail })?;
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
                if options.magnetic_field_ut.is_some() {
                    return invalid("the magnetic field override requires an emulated AP");
                }
                if !options.ap_speed.is_default() {
                    return invalid("the AP speed applies to an emulated AP; a native session has none");
                }
                if options.map_saving {
                    return invalid("Map saving applies to an emulated AP; a native session has none");
                }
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
                if let Some(link) = &options.link {
                    link.check().map_err(|detail| SessionError::InvalidArgument { detail })?;
                    if let Err(detail) = graph.join(link.clone()) {
                        return unsupported("create", detail);
                    }
                }
                graph.storage = options.storage.clone();
                graph.seed = config.seed;
                graph.record = options.record.clone();
                graph.identity = identity;
                let battery_soc = options.battery_soc;
                let initial = crate::robot_classes::library_clock(0, &processors);
                let class = crate::robot_classes::class_of(graph.robot.board.as_deref());
                let setup = move || crate::robot_classes::Setup {
                    processors: crate::robot_classes::Processors::Libraries(graph.clone()),
                    scene: spec.clone(),
                    end: None,
                    sample_ms,
                    scene_state: scene_state.clone(),
                    battery_soc,
                    trace: false,
                    observer: None,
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
            // The board's MCU without its Linux processor.
            _ if topology == Topology::Distributed
                && !config.slots.contains_key(&SlotId(board_slots(&choice.robot)[0].clone())) =>
            {
                self.build_alone(config, Arc::new(choice.robot), mode, spec, scene_state, options, start)
            }
            // One processor that does both runs behind its class; a pair of them on
            // the board.
            _ if topology == Topology::Direct => {
                let robot = Arc::new(choice.robot);
                self.build_images(config, robot, mode, spec, scene_state, options, start)
            }
            RunMode::VendorEmulated | RunMode::CustomEmulated | RunMode::ProcessorGraph => {
                self.build_emulated(config, Arc::new(choice.robot), mode, command, start, scene_state, options, processors)
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn build_alone(
        &self,
        config: &SessionConfig,
        robot: Arc<Robot>,
        mode: RunMode,
        spec: crate::library_runner::engine::SceneSpec,
        scene_state: Arc<SceneState>,
        options: &CreateOptions,
        start: Pose,
    ) -> SessionResult<Built> {
        if options.magnetic_field_ut.is_some() || options.map_saving || !options.ap_speed.is_default() {
            return unsupported("create", "the MCU alone takes no option of the Linux processor");
        }
        let names = board_slots(&robot);
        let id = SlotId(names[1].clone());
        let image = config.slots[&id].clone();
        let Some(ImageArtifacts::Raw(firmware)) = image.artifacts() else {
            return unsupported("create", "the emulated MCU loads a raw flash image today; ELF and HEX are not wired yet");
        };
        existing(firmware, "MCU image")?;
        let sample_ms = config.recording.signal_interval.map_or(200, |interval| (interval.0 / MS).max(1));
        let capabilities = alone_for(&names, &image);
        let processors = robot.processors.clone();
        let floors = robot.floor_names();
        let (seed, battery_soc) = (config.seed, options.battery_soc);
        let class = crate::robot_classes::class_of(robot.board.as_deref());
        let images: BTreeMap<String, SlotImage> = [(id.0, image)].into();
        let setup = move || crate::robot_classes::Setup {
            processors: crate::robot_classes::Processors::Images { robot: robot.clone(), images: images.clone(), seed },
            scene: spec.clone(),
            end: None,
            sample_ms,
            scene_state: scene_state.clone(),
            battery_soc,
            trace: false,
            observer: None,
            pace: Pace::Maximum,
            scheduled: Vec::new(),
            options: Default::default(),
        };
        let plan = session_loop::RobotPlan {
            setup: Box::new(setup),
            class,
            manner: Manner { backend: "emulated", self_paced: false, live_inputs: false },
            end: config.end,
            initial: at_time_zero(),
            scheduled: None,
        };
        Ok(Built { mode, processors, floors, plan, capabilities, start })
    }

    #[allow(clippy::too_many_arguments)]
    fn build_images(
        &self,
        config: &SessionConfig,
        robot: Arc<Robot>,
        mode: RunMode,
        spec: crate::library_runner::engine::SceneSpec,
        scene_state: Arc<SceneState>,
        options: &CreateOptions,
        start: Pose,
    ) -> SessionResult<Built> {
        // Board access asks for any deadline, which this session has anyway.
        if options.magnetic_field_ut.is_some() || options.map_saving || !options.ap_speed.is_default() {
            return unsupported("create", "this robot takes no option of the S50's board");
        }
        let mut images = BTreeMap::new();
        for (slot, image) in &config.slots {
            let (SlotImage::Vendor { artifacts } | SlotImage::Custom { artifacts }) = image else {
                unreachable!("the set was checked")
            };
            match artifacts {
                ImageArtifacts::FlashImage(flash) => existing(flash, "flash image")?,
                ImageArtifacts::Kernel { image, tree, initrd } => {
                    existing(image, "kernel image")?;
                    existing(tree, "device tree")?;
                    if let Some(initrd) = initrd {
                        existing(initrd, "initial RAM disk")?;
                    }
                }
                _ => {
                    let detail = format!("slot {} boots from a flash image, or from a kernel and its device tree", slot.0);
                    return unsupported("create", detail);
                }
            }
            images.insert(slot.0.clone(), image.clone());
        }
        let sample_ms = config.recording.signal_interval.map_or(200, |interval| (interval.0 / MS).max(1));
        let capabilities = images_for(config);
        let processors = robot.processors.clone();
        let floors = robot.floor_names();
        let (seed, battery_soc) = (config.seed, options.battery_soc);
        let class = crate::robot_classes::class_of(robot.board.as_deref());
        let setup = move || crate::robot_classes::Setup {
            processors: crate::robot_classes::Processors::Images {
                robot: robot.clone(),
                images: images.clone(),
                seed,
            },
            scene: spec.clone(),
            end: None,
            sample_ms,
            scene_state: scene_state.clone(),
            battery_soc,
            trace: false,
            observer: None,
            pace: Pace::Maximum,
            scheduled: Vec::new(),
            options: Default::default(),
        };
        let plan = session_loop::RobotPlan {
            setup: Box::new(setup),
            class,
            manner: Manner { backend: "robot", self_paced: false, live_inputs: false },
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
        scene: String,
        start: Pose,
        scene_state: Arc<SceneState>,
        options: &CreateOptions,
        processors: Vec<ProcessorSpec>,
    ) -> SessionResult<Built> {
        let names = board_slots(&robot);
        let floors = robot.floor_names();
        let [ap_slot, mcu_slot] = [names[0].as_str(), names[1].as_str()];
        let mut capabilities = emulated_for(&names);
        if options.board_access {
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
                return unsupported("create", "the emulated MCU loads a raw flash image today; ELF and HEX are not wired yet");
            };
            existing(firmware, "MCU image")?;
        }
        // Never locate a worker, Linux directory or shared emulator for a
        // local AP. Empty observer config fields are completely unused there.
        let (unicorn, shim, worker) = if ap_is_library {
            capabilities.input_landing = LandingSupport::NextBoundary { preloaded: vec![] };
            if options.ap_speed != ApSpeed::default() {
                return unsupported("create", "AP speed budgets apply only to emulation");
            }
            if options.map_saving {
                return unsupported("create", "Map saving applies only to an emulated Linux");
            }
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
        let spec = crate::library_runner::engine::SceneSpec::parse(&scene)
            .map_err(|detail| SessionError::InvalidArgument { detail })?;
        // A board that boots Linux presses Start/Clean itself; a library in
        // its place takes presses as they come.
        let scheduled = (!ap_is_library).then_some(session_loop::Scheduled {
            at: crate::s50_board::PRESS_AT,
            button: "start",
            refusal: "the board schedules only one Start/Clean press, at 120 s",
        });
        let class = crate::robot_classes::class_of(robot.board.as_deref());
        let images: BTreeMap<String, SlotImage> =
            config.slots.iter().map(|(slot, image)| (slot.0.clone(), image.clone())).collect();
        let (seed, battery_soc) = (config.seed, options.battery_soc);
        let chosen = (config.coupling == Coupling::Parallel, options.ap_speed, options.map_saving,
            options.magnetic_field_ut, options.board_access);
        let setup = move || {
            let (parallel, speed, map_saving, magnetic_field_ut, board_view) = chosen;
            crate::robot_classes::Setup {
                processors: crate::robot_classes::Processors::Images { robot: robot.clone(), images: images.clone(), seed },
                scene: spec.clone(),
                end: None,
                sample_ms: 200,
                scene_state: scene_state.clone(),
                battery_soc,
                trace: false,
                observer: None,
                pace: Pace::Maximum,
                scheduled: Vec::new(),
                options: crate::robot_classes::ClassOptions::RoborockS50(crate::robot_classes::roborock_s50::Options {
                    scene: scene.clone(),
                    unicorn: unicorn.clone(),
                    shim: shim.clone(),
                    worker: worker.clone(),
                    parallel,
                    speed,
                    map_saving,
                    magnetic_field_ut,
                    board_view,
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

    /// `create` with adapter-only options.
    pub fn create_with(
        &self,
        role: SessionRole,
        request: CreateSession,
        options: CreateOptions,
    ) -> SessionResult<Arc<dyn Session>> {
        let CreateSession::Config(config) = request else {
            return unsupported("create", "replay needs the run record (migration step 6)");
        };
        let built = self.build(&config, &options)?;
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
            observer: options.observer_text,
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
    crate::robot::check(robot, filled).map_err(|r| SessionError::Refused { code: r.code, detail: r.detail })
}

/// Whether the robot `value` names may run with `filled`, a kind for each
/// filled slot.
pub fn check(value: &str, filled: &BTreeMap<&str, ImageKind>) -> SessionResult<()> {
    let robot = chosen(Some(value)).map_err(|detail| SessionError::InvalidArgument { detail })?.robot;
    check_set(&robot, filled)
}

fn processor_info(robot: &Robot) -> Vec<ProcessorInfo> {
    let wired = crate::robot::board_wired(robot);
    crate::robot::lanes(&robot.processors)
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
            core: crate::robot::core(&p.chip),
            linux: crate::robot::runs_linux(p),
            images: if wired { crate::robot::image_forms(&p.chip) } else { &[] },
        })
        .collect()
}

fn describe(model: RobotModel, robot: &Robot) -> RobotDescriptor {
    let mut native = native_for(robot);
    if crate::robot::board_wired(robot) && robot.topology() == Topology::Distributed {
        let emulated = emulated_for(&board_slots(robot));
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
        choices: crate::robot::choices(robot)
            .into_iter()
            .map(|set| set.into_iter().map(|(slot, kind)| (SlotId(slot.into()), kind)).collect())
            .collect(),
        libraries_only: (!crate::robot::emulated(robot)).then(crate::robot::board_refusal),
    }
}

impl SessionHost for EngineHost {
    fn catalog(&self, extra: &[PathBuf]) -> SessionResult<Vec<RobotDescriptor>> {
        let extra = extra.iter().map(|path| path.to_string_lossy());
        crate::robot::builtin_model_ids().iter().map(|id| (*id).into()).chain(extra).map(|value| {
            match crate::robot::resolve_value(&value) {
                Ok(found) => Ok(describe(model_of(&found), &found.robot)),
                Err(message) => invalid(message),
            }
        }).collect()
    }

    fn create(&self, role: SessionRole, request: CreateSession) -> SessionResult<Arc<dyn Session>> {
        self.create_with(role, request, CreateOptions::default())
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
