// SPDX-License-Identifier: Apache-2.0
//! Runs sessions: the registry of those that are open and the loop that drives
//! the robot of each, behind the contract that [`crate::session`] defines. The
//! apps, `sweepersim run` and the MCP server all come through here.
//!
//! Each session owns its robot on one thread (`sweepersim-robot`) behind a
//! mailbox; client calls are validated against the published state and
//! capabilities. Several sessions can exist in one process, each with its own
//! robot.

mod app_session;
mod build;
mod capabilities;
mod cloud;
pub(crate) mod derived_state;
mod event_file;
mod facts;
mod feed;
mod handle;
mod history;
pub mod json;
pub(crate) mod lag;
mod latest;
mod offers;
mod options;
mod posted;
mod pulse;
mod rows;
mod scene_files;
mod session_loop;
mod shared;
mod store;
pub(crate) mod trail;
mod unread;

pub use crate::description::ImageKind;
/// Guest code per AP slice, for emulated sessions (`BoardOptions::ap_speed`).
pub use crate::processor::allwinner_r16::ApSpeed;
pub(crate) use crate::robot_classes::MapRequest;
pub use crate::scene::geometry_files::MagneticField;
pub use app_session::{AppSession, Recording, RunState};
pub use capabilities::{emulated_capabilities, fault_kinds, fault_targets, native_capabilities};
pub use event_file::{verdict, Closing, EventFile, WRITTEN_EVENT_BYTES};
pub(crate) use facts::seat;
pub use facts::{firmware_names, robot_facts, robot_model, RobotFacts, ROBOT_RULE};
pub use history::Taken;
pub use offers::{offered_firmware, read_firmware, ExampleFirmware};
pub(crate) use posted::{MapGrid, MapRead, Posted};
pub(crate) use rows::processor_number;
pub use rows::*;
pub use scene_files::{check_scene_geometry, scene_berth, scene_station};
pub(crate) use session_loop::Manner;
pub use sweepersim_cpu::Choice as CpuChoice;
pub use unread::{check_scene_version, unread_members};

use crate::derived::Berth;
use crate::description::{ProcessorSpec, Robot, Role, Topology};
use crate::messages::Message;
use crate::robot_classes::{class_of, emulated_pair, BoardRun, ClassOptions, RAW_MCU_IMAGE_ONLY};
use crate::session::*;
#[cfg(test)]
use build::sample_ms;
pub(crate) use capabilities::{all_faults, buttons, channel, signal, slots};
use capabilities::{images_for, native_for};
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

/// What a run of `robot` says of how its processor is run, when asked for
/// `choice`; none for a robot without one that can be emulated or virtualised,
/// or where `choice` is impossible here.
pub fn cpu_notice(robot: &RobotModel, choice: CpuChoice) -> Option<String> {
    let source = robot.sdf.to_string_lossy();
    let robot = crate::description::resolve_value(&source).ok()?.robot;
    let arm64 = |p: &ProcessorSpec| crate::description::is_arm64(&p.chip);
    let engine = robot.processors.iter().any(arm64).then_some(choice)?;
    let engine = crate::processor::rk3308::engine(engine).ok()?;
    Some(crate::processor::rk3308::notice(engine))
}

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

pub use crate::library_runner::engine::replay::{
    recorded_processors, replay, Difference as ReplayDifference, Report as ReplayReport,
};
pub use crate::library_runner::link::{LinkConfig, LinkFaultKind, LinkFaultRule};
pub use crate::library_runner::stuck_library::{
    declare_stuck_library, leave_if_library_stuck, set_library_load_limit, stuck_library,
    LIBRARY_LOAD_LIMIT,
};
pub use crate::session::RecordInputs;
pub use options::request_board_features;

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
    Err(SessionError::InvalidArgument {
        detail: detail.into(),
    })
}

fn unsupported<T>(operation: &'static str, detail: impl Into<String>) -> SessionResult<T> {
    Err(SessionError::Unsupported {
        operation,
        detail: detail.into(),
    })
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
        physics: DomainClock {
            at: VirtualTime(0),
            ticks: 0,
            ticks_per_second: NonZeroU64::new(crate::physics::SPANS_PER_SECOND).unwrap(),
        },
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

impl EngineHost {
    pub fn new(settings: HostSettings) -> Self {
        Self {
            settings,
            registry: Mutex::new(Registry {
                next: 1,
                ..Registry::default()
            }),
        }
    }

    fn registry(&self) -> std::sync::MutexGuard<'_, Registry> {
        self.registry.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// `create` with everything a caller can put on a session.
    pub(crate) fn create_attached(
        &self,
        role: SessionRole,
        config: SessionConfig,
        attach: Attach,
    ) -> SessionResult<Arc<Handle>> {
        crate::library_runner::stuck_library::check().map_err(|e| {
            SessionError::BackendFailure {
                backend: "robot".into(),
                detail: e.to_string(),
            }
        })?;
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
        let unread = unread_members(
            Some(&config.scene.asset),
            Some(&config.robot.sdf.to_string_lossy()),
        );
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
    crate::description::check(robot, filled).map_err(|r| SessionError::Refused {
        code: r.code,
        detail: r.detail,
    })
}

/// Whether the robot `value` names may run with `filled`, a kind for each
/// filled slot.
pub fn check(value: &str, filled: &BTreeMap<&str, ImageKind>) -> SessionResult<()> {
    let robot = chosen(Some(value))
        .map_err(|e| SessionError::InvalidArgument {
            detail: e.to_string(),
        })?
        .robot;
    check_set(&robot, filled)
}

impl SessionHost for EngineHost {
    fn catalog(&self, extra: &[PathBuf]) -> SessionResult<Vec<RobotDescriptor>> {
        let extra = extra.iter().map(|path| path.to_string_lossy());
        crate::description::builtin_model_ids()
            .iter()
            .map(|id| (*id).into())
            .chain(extra)
            .map(|value| match crate::description::resolve_value(&value) {
                Ok(found) => Ok(describe(model_of(&found), &found.robot)),
                Err(message) => invalid(message.to_string()),
            })
            .collect()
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
                return Err(SessionError::InvalidState {
                    state: None,
                    detail: "stale session key".into(),
                });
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
