// SPDX-License-Identifier: Apache-2.0
use super::{
    Address, ChannelId, ContactSelector, Cursor, Domain, Point2, SessionKey, SignalId, SlotId,
    Stamp,
};
use std::{
    collections::BTreeMap,
    num::{NonZeroU32, NonZeroU64},
};

/// Nanoseconds since the beginning of a generation, rounded down when
/// projecting a domain tick. Internal scheduling retains native tick precision.
#[derive(Clone, Copy, Debug, Default, Eq, Ord, PartialEq, PartialOrd)]
pub struct VirtualTime(pub u64);

#[derive(Clone, Copy, Debug, Default, Eq, Ord, PartialEq, PartialOrd)]
pub struct VirtualDuration(pub u64);

impl VirtualTime {
    /// Build deadlines without wrapping the clock.
    pub fn checked_add(self, duration: VirtualDuration) -> Option<Self> {
        self.0.checked_add(duration.0).map(Self)
    }
}

/// Positions of halted/published domains. Local counters aid diagnosis and
/// may use distinct units. Offsets refer to the current session clock epoch.
#[derive(Clone, Debug, PartialEq)]
pub struct Clock {
    pub committed: VirtualTime,
    pub frontier: Frontier,
    pub slots: BTreeMap<SlotId, DomainClock>,
    pub physics: DomainClock,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct DomainClock {
    pub at: VirtualTime,
    pub ticks: u64,
    pub ticks_per_second: NonZeroU64,
}

/// A debug stop can leave a partly executed quantum. Published world/frame
/// data remains at the last coherent barrier until the quantum is settled.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum Frontier {
    Coherent,
    SlotLocal(SlotId),
    PeripheralEvent(Domain),
    /// The backend holds at a safe point of its own that it does not
    /// time-stamp; `committed` is the newest time it did publish, a lower
    /// bound of where it stands.
    Unpublished,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Edge {
    Rising,
    Falling,
    Either,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Access {
    Read,
    Write,
    ReadWrite,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Region {
    Circle { center: Point2, radius_m: f64 },
    Polygon(Vec<Point2>),
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Crossing {
    Enter,
    Exit,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Comparison {
    Less,
    Greater,
    Equal,
    NotEqual,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FaultKind {
    Cpu,
    KernelPanic,
    WatchdogReset,
    ProcessorReset,
}

/// Built-in deterministic predicates. Adapters resolve symbols, aliases, and
/// relative time. Decoded predicates and line regexes name versioned matchers.
#[derive(Clone, Debug, PartialEq)]
pub enum Condition {
    Time(VirtualTime),
    Breakpoint {
        slot: SlotId,
        address: Address,
    },
    Watchpoint {
        slot: SlotId,
        address: Address,
        bytes: NonZeroU32,
        access: Access,
        value: Option<Vec<u8>>,
    },
    BusBytes {
        channel: ChannelId,
        pattern: Vec<Option<u8>>,
    },
    GpioEdge {
        channel: ChannelId,
        edge: Edge,
    },
    DigitalLevel {
        channel: ChannelId,
        high: bool,
    },
    ConsoleLine {
        channel: ChannelId,
        bytes: Vec<u8>,
    },
    PoseRegion {
        region: Region,
        crossing: Crossing,
    },
    Contact {
        selector: ContactSelector,
        active: bool,
    },
    Signal {
        signal: SignalId,
        comparison: Comparison,
        value: f64,
        held_for: VirtualDuration,
    },
    Fault(Option<FaultKind>),
    Matcher {
        id: String,
        channel: ChannelId,
        arguments: Vec<u8>,
    },
}

/// Stop on the Nth occurrence of a predicate during this run or installation.
#[derive(Clone, Debug, PartialEq)]
pub struct Trigger {
    pub condition: Condition,
    pub occurrence: NonZeroU64,
}

/// First eligible stop wins. An empty request is an open-ended run.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RunUntil {
    pub deadline: Option<VirtualTime>,
    pub conditions: Vec<Trigger>,
    pub stop_on_faults: Vec<FaultKind>,
}

/// A generation-scoped token. Wait deadlines and cancellation belong to the
/// caller; dropping a ticket leaves the accepted run active.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct RunTicket {
    pub session: SessionKey,
    pub serial: NonZeroU64,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PauseCause {
    Requested,
    Cancelled,
    WallLimit,
    ControlRevoked,
}

/// One explicit advancement unit, with optional batching at the call site.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum StepUnit {
    Instruction(SlotId),
    PeripheralEvent,
    World,
    SyncBoundary,
    NativeTick,
}

/// Identifies a persistent stop point in the generation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct StopPointId(pub NonZeroU64);

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum StopReason {
    Deadline,
    /// Execution reached the configured end of the timeline.
    End,
    Condition(usize),
    StopPoint(StopPointId),
    Fault(FaultKind),
    Paused(PauseCause),
    Stopped,
    StepCompleted,
    Quiescent,
    Failed(super::SessionError),
}

#[derive(Clone, Debug, PartialEq)]
pub struct StopReport {
    pub reason: StopReason,
    pub clock: Clock,
    /// Producer timestamp, which can differ from the landed frontier.
    pub matched: Option<Stamp>,
    /// Evidence cursor if the originating event is recorded.
    pub evidence: Option<Cursor>,
    /// Completed units for a step; zero for a continuous run.
    pub completed_steps: u32,
    /// True if the execution schedule has changed relative to free running.
    pub perturbed: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub enum RunProgress {
    Running(Clock),
    Complete(StopReport),
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn virtual_deadlines_reject_overflow() {
        assert_eq!(
            VirtualTime(40).checked_add(VirtualDuration(2)),
            Some(VirtualTime(42))
        );
        assert_eq!(VirtualTime(u64::MAX).checked_add(VirtualDuration(1)), None);
    }
}
