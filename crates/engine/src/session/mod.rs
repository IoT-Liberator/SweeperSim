// SPDX-License-Identifier: Apache-2.0
//! Shared engine contract for UI, headless and MCP adapters.
//!
//! The traits define a public Rust surface without exposing backend objects,
//! the worker transport, or the Swift ABI. Implementations serialize requests
//! on an engine owner.

mod capabilities;
mod config;
mod control;
mod identity;
mod observe;
mod record;
mod stream;
mod time;

pub use capabilities::*;
pub use config::*;
pub use control::*;
pub use identity::*;
pub use observe::*;
pub use record::*;
pub use stream::*;
pub use time::*;

use std::{io::Write, num::NonZeroU32, sync::Arc};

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

/// Explicit creation selection. Replay builds a fresh independent timeline.
#[derive(Clone, Debug, PartialEq)]
pub enum CreateSession {
    Config(SessionConfig),
    Replay(ReplayRequest),
}

/// Registry and ownership boundary within one simulator host. Application
/// creation is reserved for its owner; attach is lookup only.
pub trait SessionHost: Send + Sync {
    /// Every built-in robot, then those of the caller's own description files.
    fn catalog(&self, extra: &[std::path::PathBuf]) -> SessionResult<Vec<RobotDescriptor>>;
    /// Reserve an empty application designation atomically with creation.
    fn create(&self, role: SessionRole, request: CreateSession) -> SessionResult<Arc<dyn Session>>;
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
    fn reset(
        &self,
        key: SessionKey,
        replacement: Option<SessionConfig>,
    ) -> SessionResult<SessionInfo>;
    fn set_pace(&self, key: SessionKey, pace: Pace) -> SessionResult<()>;
    fn step(&self, key: SessionKey, unit: StepUnit, count: NonZeroU32)
        -> SessionResult<StopReport>;

    fn observation(
        &self,
        key: SessionKey,
        request: ObservationRequest,
    ) -> SessionResult<Arc<Observation>>;
    fn metrics(&self, key: SessionKey, query: MetricsQuery) -> SessionResult<MetricsInterval>;
    fn events(&self, key: SessionKey, query: EventQuery) -> SessionResult<EventPage>;
    fn readouts(&self, key: SessionKey) -> SessionResult<Arc<crate::Readouts>>;
    fn configure_trace(&self, key: SessionKey, config: TraceConfig) -> SessionResult<()>;

    fn inject(&self, key: SessionKey, request: Injection) -> SessionResult<InjectionTicket>;
    fn poll_injection(&self, ticket: InjectionTicket) -> SessionResult<InjectionStatus>;
    fn faults(&self, key: SessionKey) -> SessionResult<Vec<FaultInstance>>;
    fn pins(&self, key: SessionKey, ids: &[ChannelId]) -> SessionResult<Vec<PinState>>;

    fn stop_points(&self, key: SessionKey) -> SessionResult<Vec<StopPoint>>;
    fn edit_stop_points(
        &self,
        key: SessionKey,
        edits: &[StopPointEdit],
    ) -> SessionResult<Vec<StopPoint>>;
    fn cpu_state(&self, key: SessionKey, slot: &SlotId) -> SessionResult<CpuState>;
    /// Read bytes without guest-visible effects or fail the request.
    fn read_memory(
        &self,
        key: SessionKey,
        slot: &SlotId,
        range: MemoryRange,
    ) -> SessionResult<Vec<u8>>;
    fn peripherals(
        &self,
        key: SessionKey,
        slot: &SlotId,
    ) -> SessionResult<Vec<PeripheralDescriptor>>;
    fn read_peripheral(
        &self,
        key: SessionKey,
        slot: &SlotId,
        id: &str,
    ) -> SessionResult<PeripheralState>;
    fn disassemble(
        &self,
        key: SessionKey,
        slot: &SlotId,
        at: Option<Address>,
        before: u32,
        count: NonZeroU32,
    ) -> SessionResult<Vec<Instruction>>;
    fn symbols(
        &self,
        key: SessionKey,
        slot: &SlotId,
        query: SymbolQuery,
        limit: NonZeroU32,
    ) -> SessionResult<Vec<Symbol>>;

    fn snapshots(&self, key: SessionKey) -> SessionResult<Vec<SnapshotInfo>>;
    fn save_snapshot(
        &self,
        key: SessionKey,
        request: SnapshotRequest,
    ) -> SessionResult<SnapshotInfo>;
    fn restore_snapshot(&self, key: SessionKey, id: SnapshotId) -> SessionResult<SessionInfo>;
    fn delete_snapshot(&self, key: SessionKey, id: SnapshotId) -> SessionResult<()>;
    fn record_header(&self, key: SessionKey) -> SessionResult<RecordHeader>;
    /// Called off the UI thread, streaming a stable export cut to a caller's
    /// writer. Writer I/O must occur outside the engine owner's command loop.
    fn export(
        &self,
        key: SessionKey,
        kind: ExportKind,
        writer: &mut dyn Write,
    ) -> SessionResult<ExportReport>;
}
