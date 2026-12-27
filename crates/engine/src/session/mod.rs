// SPDX-License-Identifier: Apache-2.0
//! The contract of a session, types and traits only: what a caller says to the
//! engine and reads from it. [`crate::host`] runs the sessions.
//!
//! The traits define a public Rust surface without exposing backend objects,
//! the worker transport, or the Swift ABI. Implementations serialize requests
//! on an engine owner.

mod capabilities;
mod config;
mod control;
mod identity;
mod observe;
mod removable;
mod stream;
mod time;

pub use capabilities::*;
pub use config::*;
pub use control::*;
pub use identity::*;
pub use observe::*;
pub use removable::*;
pub use stream::*;
pub use time::*;

use std::{num::NonZeroU32, sync::Arc};

/// Current identity and last published state. Re-query by ID after reset or
/// restore; older timeline keys must not mutate the replacement generation.
#[derive(Clone, Debug, PartialEq)]
pub struct SessionInfo {
    pub key: SessionKey,
    pub role: SessionRole,
    pub state: SessionState,
    pub mode: RunMode,
    pub config: Arc<SessionConfig>,
    pub clock: Clock,
    pub capabilities: Arc<Capabilities>,
    pub last_stop: Option<StopReport>,
}

/// Registry and ownership boundary within one simulator host. Application
/// creation is reserved for its owner; attach is lookup only.
pub trait SessionHost: Send + Sync {
    /// Every built-in robot, then those of the caller's own description files.
    fn catalog(&self, extra: &[std::path::PathBuf]) -> SessionResult<Vec<RobotDescriptor>>;
    /// Reserve an empty application designation atomically with creation.
    fn create(&self, role: SessionRole, config: SessionConfig) -> SessionResult<Arc<dyn Session>>;
    fn list(&self) -> SessionResult<Vec<SessionInfo>>;
    fn session(&self, id: SessionId) -> SessionResult<Arc<dyn Session>>;
    /// Return the designated session, or None without starting a robot.
    fn application_session(&self) -> SessionResult<Option<Arc<dyn Session>>>;
    /// Invalidate all references even if caller-held handles outlive teardown.
    fn destroy(&self, key: SessionKey) -> SessionResult<()>;
}

/// Shared handle, callable from any client thread. No method is called from a
/// backend callback. Reads return owned or immutable published data.
pub trait Session: Send + Sync {
    fn info(&self) -> SessionResult<SessionInfo>;
    /// Load resources and yield paused at the initial barrier.
    fn start(&self, key: SessionKey) -> SessionResult<SessionInfo>;
    /// Admit continuous execution to the first requested stop.
    fn run_until(&self, key: SessionKey, request: RunUntil) -> SessionResult<RunTicket>;
    fn poll_run(&self, ticket: RunTicket) -> SessionResult<RunProgress>;
    fn pause(&self, key: SessionKey, cause: PauseCause) -> SessionResult<StopReport>;
    /// Start open-ended execution from the paused frontier.
    fn resume(&self, key: SessionKey) -> SessionResult<RunTicket>;
    fn stop(&self, key: SessionKey) -> SessionResult<StopReport>;
    fn reset(&self, key: SessionKey) -> SessionResult<SessionInfo>;
    fn set_pace(&self, key: SessionKey, pace: Pace) -> SessionResult<()>;
    fn step(&self, key: SessionKey, unit: StepUnit, count: NonZeroU32)
        -> SessionResult<StopReport>;

    fn observation(&self, key: SessionKey) -> SessionResult<Arc<Observation>>;
    fn metrics(&self, key: SessionKey, query: MetricsQuery) -> SessionResult<MetricsInterval>;
    fn events(&self, key: SessionKey, query: EventQuery) -> SessionResult<EventPage>;
    fn readouts(&self, key: SessionKey) -> SessionResult<Arc<crate::Readouts>>;
    /// Switch the optional producers of events on or off, all together.
    fn configure_trace(&self, key: SessionKey, on: bool) -> SessionResult<()>;

    fn inject(&self, key: SessionKey, request: Injection) -> SessionResult<InjectionTicket>;
    fn poll_injection(&self, ticket: InjectionTicket) -> SessionResult<InjectionStatus>;
    fn cpu_state(&self, key: SessionKey, slot: &SlotId) -> SessionResult<CpuState>;
    /// Read bytes without guest-visible effects or fail the request.
    fn read_memory(
        &self,
        key: SessionKey,
        slot: &SlotId,
        range: MemoryRange,
    ) -> SessionResult<Vec<u8>>;
}
