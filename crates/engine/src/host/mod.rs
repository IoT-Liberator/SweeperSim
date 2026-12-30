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
mod capabilities;
mod cloud;
pub(crate) mod derived_state;
mod event_file;
mod facts;
mod feed;
mod handle;
mod history;
pub(crate) mod lag;
mod latest;
mod offers;
mod pulse;
mod rows;
pub(crate) mod trail;
pub mod json;
mod options;
mod posted;
mod scene_files;
mod session_loop;
mod store;
mod unread;

pub use app_session::{AppSession, Recording, RunState};
pub use capabilities::{emulated_capabilities, fault_kinds, fault_targets, native_capabilities};
pub use facts::{firmware_names, robot_facts, robot_model, RobotFacts, ROBOT_RULE};
pub(crate) use facts::seat;
pub use offers::{offered_firmware, read_firmware, ExampleFirmware};
pub use scene_files::{check_scene_geometry, scene_berth, scene_station};
pub use event_file::{verdict, Closing, EventFile, WRITTEN_EVENT_BYTES};
pub use history::Taken;
pub use unread::{check_scene_version, unread_members};
pub use rows::*;
pub(crate) use rows::processor_number;
pub(crate) use posted::{MapGrid, MapRead, Posted};
pub(crate) use crate::robot_classes::MapRequest;
pub(crate) use session_loop::Manner;
/// Guest code per AP slice, for emulated sessions (`BoardOptions::ap_speed`).
pub use crate::processor::allwinner_r16::ApSpeed;
pub use crate::scene::geometry_files::MagneticField;
pub use crate::description::ImageKind;

use crate::derived::Berth;
use crate::messages::Message;
use crate::session::*;
use crate::description::{ProcessorSpec, Role, Robot, Topology};
use crate::robot_classes::{class_of, emulated_pair, BoardRun, ClassOptions, RAW_MCU_IMAGE_ONLY};
use capabilities::{images_for, native_for};
pub(crate) use capabilities::{all_faults, buttons, channel, signal, slots};
use facts::{chosen, describe, model_of};
use handle::{Handle, HandleParts};
use scene_files::scene_command;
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

/// How often a run is sampled, ms: every 200 unless the session asks otherwise.
fn sample_ms(config: &SessionConfig) -> SessionResult<u64> {
    match config.recording.signal_interval {
        None => Ok(200),
        Some(interval) if interval.0 >= MS && interval.0 % MS == 0 => Ok(interval.0 / MS),
        Some(_) => invalid("samples are whole milliseconds"),
    }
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
        let choice = crate::description::resolve_value(&source)
            .map_err(|e| SessionError::InvalidArgument { detail: e.to_string() })?;
        if choice.id() != config.robot.id {
            return unsupported("create", format!("robot id {} does not match its SDF {}", config.robot.id, source));
        }
        let filled = config.slots.iter().map(|(slot, image)| (slot.0.as_str(), kind_of(image))).collect();
        check_set(&choice.robot, &filled)?;
        let Some(mode) = config.mode() else { return invalid("no processor slot is filled") };
        if mode != RunMode::FirmwareLibraries && config.libraries != LibraryOptions::default()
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
        let mut spec = crate::scene::command::SceneSpec::parse(&command)
            .map_err(|e| SessionError::InvalidArgument { detail: e.to_string() })?;
        seat(&mut spec, robot, &config.scene.start)?;
        let start = Pose { position_m: [spec.start[0], spec.start[1], 0.0], rpy_rad: [0.0, 0.0, spec.start[2]] };
        let scene_state = Arc::new(SceneState { revision: 0, config: config.scene.clone() });
        let slot = |name: &str| &config.slots[&SlotId(name.into())];
        match mode {
            RunMode::FirmwareLibraries => {
                let library = |name: &str| -> SessionResult<PathBuf> {
                    let SlotImage::FirmwareLibrary { path } = slot(name) else { unreachable!() };
                    existing(path, &format!("{name} library"))?;
                    Ok(path.clone())
                };
                let sample_ms = sample_ms(config)?;
                options::check(&choice.robot, config)?;
                let hash = |bytes: &[u8]| format!("fnv1a64:{:016x}", crate::encoding::fnv1a64(bytes));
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
                let mut library_set = crate::library_runner::engine::LibrarySet::of(selected, &libraries)
                    .map_err(|e| SessionError::InvalidArgument { detail: e.to_string() })?;
                if let Some(link) = &config.libraries.link {
                    link.check().map_err(|e| SessionError::InvalidArgument { detail: e.to_string() })?;
                    if let Err(detail) = library_set.join(link.clone()) {
                        return unsupported("create", detail);
                    }
                }
                library_set.storage = config.libraries.storage.clone();
                library_set.seed = config.seed;
                library_set.record = config.libraries.record.clone();
                library_set.identity = identity;
                let battery_soc = config.battery_soc;
                let initial = crate::robot_classes::library_clock(0, &processors);
                let class = class_of(library_set.robot.board.as_deref());
                let setup = move |readouts| crate::robot_classes::Setup {
                    processors: crate::robot_classes::Processors::Libraries(library_set.clone()),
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
                    && !config.slots.contains_key(&SlotId(crate::description::lanes(&choice.robot.processors)[0].clone()))) =>
            {
                let robot = Arc::new(choice.robot);
                self.build_images(config, robot, mode, spec, scene_state, start, attach.robot_map.clone())
            }
            RunMode::VendorImages | RunMode::OwnImages | RunMode::RegisterLibraries => {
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
        spec: crate::scene::command::SceneSpec,
        scene_state: Arc<SceneState>,
        start: Pose,
        robot_map: MapRequest,
    ) -> SessionResult<Built> {
        let names = crate::description::lanes(&robot.processors);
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
        let sample_ms = sample_ms(config)?;
        let (board_view, without_stand_in) = (config.board.board_access, config.board.without_stand_in);
        let (capabilities, backend) = if alone {
            let image = &config.slots[&SlotId(names[1].clone())];
            let Some(pair) = emulated_pair(&robot) else {
                return unsupported("create", crate::description::board_refusal());
            };
            ((pair.motion_alone)(&robot, image, !without_stand_in), "emulated")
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
                ClassOptions::EmulatedPair(BoardRun {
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
        spec: crate::scene::command::SceneSpec,
        scene: String,
        start: Pose,
        scene_state: Arc<SceneState>,
        processors: Vec<ProcessorSpec>,
        robot_map: MapRequest,
    ) -> SessionResult<Built> {
        let names = crate::description::lanes(&robot.processors);
        let floors = robot.floor_names();
        let [ap_slot, mcu_slot] = [names[0].as_str(), names[1].as_str()];
        options::check(&robot, config)?;
        let Some(pair) = emulated_pair(&robot) else {
            return unsupported("create", crate::description::board_refusal());
        };
        let mut capabilities = (pair.capabilities)(&robot, config.board.start_press_at);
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
                return invalid(Message::WorkerNoEmulator.text());
            };
            let worker = match crate::processor::allwinner_r16::locate(self.settings.unicorn_worker.as_deref()) {
                Ok(worker) => worker,
                Err(error) => return invalid(error.to_string()),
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
                options: ClassOptions::EmulatedPair(BoardRun {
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
            .map_err(|e| SessionError::BackendFailure { backend: "robot".into(), detail: e.to_string() })?;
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
            RunMode::FirmwareLibraries => crate::robot_classes::library_clock(0, &built.processors),
            _ => at_time_zero(),
        };
        // Said once, as the session's first engine lines.
        let unread = unread_members(Some(&config.scene.asset), Some(&config.robot.sdf.to_string_lossy()));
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
        for sentence in unread {
            handle.say(sentence);
        }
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
    let robot = chosen(Some(value)).map_err(|e| SessionError::InvalidArgument { detail: e.to_string() })?.robot;
    check_set(&robot, filled)
}

impl SessionHost for EngineHost {
    fn catalog(&self, extra: &[PathBuf]) -> SessionResult<Vec<RobotDescriptor>> {
        let extra = extra.iter().map(|path| path.to_string_lossy());
        crate::description::builtin_model_ids().iter().map(|id| (*id).into()).chain(extra).map(|value| {
            match crate::description::resolve_value(&value) {
                Ok(found) => Ok(describe(model_of(&found), &found.robot)),
                Err(message) => invalid(message.to_string()),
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
#[cfg(test)]
mod two_of_a_kind;

