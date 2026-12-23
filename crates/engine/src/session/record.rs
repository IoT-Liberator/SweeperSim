// SPDX-License-Identifier: Apache-2.0
use super::{
    ChannelId, EventFilter, Generation, Injection, InjectionId, InjectionStatus, Pace, PauseCause,
    RunUntil, SessionConfig, SessionKey, SnapshotMethod, Stamp, StepUnit, StopPointEdit,
    StopReport, VirtualTime,
};
use std::{
    num::{NonZeroU32, NonZeroU64},
    path::PathBuf,
};

/// SHA-256 digest of the bytes actually consumed by the engine.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Digest(pub [u8; 32]);

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RecordedInput {
    pub role: String,
    pub path: PathBuf,
    pub sha256: Digest,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ComponentVersion {
    pub component: String,
    pub build_id: String,
}

/// A record can describe a run even when the backend cannot replay it exactly.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ReplaySupport {
    ExactWithinBuild,
    Unverified { detail: String },
    Unavailable { detail: String },
}

#[derive(Clone, Debug, PartialEq)]
pub struct RecordHeader {
    pub schema_version: u32,
    pub config: SessionConfig,
    pub inputs: Vec<RecordedInput>,
    pub components: Vec<ComponentVersion>,
    pub host_arch: String,
    pub host_os: String,
    /// Fingerprint of effective scheduling, physics and sensor settings.
    pub effective_settings: Digest,
    pub replay: ReplaySupport,
}

/// Journal includes applied mutations and execution decisions that can change
/// timing. Record entries stream to disk in acceptance order; input outcomes
/// retain their separate landing order and time.
#[derive(Clone, Debug, PartialEq)]
pub struct JournalEntry {
    pub generation: Generation,
    pub serial: u64,
    pub at: Stamp,
    pub action: RecordedAction,
}

#[derive(Clone, Debug, PartialEq)]
pub enum RecordedAction {
    Start,
    Run(RunUntil),
    Resume,
    Pause(PauseCause),
    Stop,
    SetPace(Pace),
    Step {
        unit: StepUnit,
        count: NonZeroU32,
    },
    StopPoints(Vec<StopPointEdit>),
    InjectionAccepted {
        id: InjectionId,
        request: Injection,
    },
    InjectionOutcome {
        id: InjectionId,
        outcome: InjectionStatus,
    },
    Reset {
        replacement: Option<Box<SessionConfig>>,
    },
    SaveSnapshot(SnapshotInfo),
    Restore(SnapshotInfo),
    StopOutcome(StopReport),
    Checkpoint(Digest),
}

/// Exact replay validates every artifact, implementation and available
/// checkpoint. A divergent run reports the first mismatching checkpoint.
#[derive(Clone, Debug, PartialEq)]
pub struct ReplayRequest {
    pub record: PathBuf,
    pub until: Option<ReplayPosition>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ReplayPosition {
    pub generation: Generation,
    pub at: VirtualTime,
    /// A cut at a specific journal position when several states share a time.
    pub after_entry: Option<u64>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SnapshotId(pub NonZeroU64);

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SnapshotRequest {
    pub name: String,
    pub at: Option<VirtualTime>,
    pub method: SnapshotMethod,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SnapshotInfo {
    pub id: SnapshotId,
    pub name: String,
    pub source: SessionKey,
    pub position: ReplayPosition,
    pub method: SnapshotMethod,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TraceConfig {
    pub filter: EventFilter,
    pub enabled: bool,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TraceFormat {
    Vcd,
    Csv,
    JsonLines,
}

#[derive(Clone, Debug, PartialEq)]
pub enum ExportKind {
    Events {
        filter: EventFilter,
        from: Option<VirtualTime>,
        before: Option<VirtualTime>,
        format: TraceFormat,
    },
    Console {
        channel: ChannelId,
        from: Option<VirtualTime>,
        before: Option<VirtualTime>,
    },
    MapRaw,
    RunRecord,
}

/// Inputs are recorded even when optional instrumentation is disabled.
/// Trace export reports completeness for the selected time window.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ExportReport {
    pub bytes: u64,
    pub sha256: Digest,
    pub losses: super::LossCounts,
    pub complete: bool,
}
