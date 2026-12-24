// SPDX-License-Identifier: Apache-2.0
use super::{Cursor, SessionKey, SlotId, Stamp};
use std::{collections::BTreeMap, num::NonZeroU64};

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

/// How far the published world and frame data reach.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Frontier {
    Coherent,
    /// The backend holds at a safe point of its own that it does not
    /// time-stamp; `committed` is the newest time it did publish, a lower
    /// bound of where it stands.
    Unpublished,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FaultKind {
    Cpu,
    KernelPanic,
    WatchdogReset,
    ProcessorReset,
}

/// Something a robot does that a run can wait for.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum Milestone {
    /// Its motion processor's next answer to a version request. A run that
    /// waits for one asks, once the processor has answered before.
    McuReply,
    /// The next time its motion processor reads the IMU.
    ImuRead,
}

/// Where a run stops; with nothing set it is open-ended.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct RunUntil {
    pub deadline: Option<VirtualTime>,
    /// Stop at the next of these, if it comes before the deadline.
    pub reaching: Option<Milestone>,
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
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum StepUnit {
    SyncBoundary,
    NativeTick,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum StopReason {
    Deadline,
    /// Execution reached the configured end of the timeline.
    End,
    /// The awaited [`Milestone`] came.
    Reached,
    /// The robot's chip stopped on a fault and stays to be read.
    Halted,
    Paused(PauseCause),
    Stopped,
    StepCompleted,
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
