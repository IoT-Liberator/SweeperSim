// SPDX-License-Identifier: Apache-2.0
use super::{
    Milestone,
    ChannelDescriptor, ChannelId, ChannelKind, Direction, RobotCommand, SignalDescriptor, SlotId, StampTiming,
    StepUnit, VirtualDuration, VirtualTime,
};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Execution {
    Emulated,
    Native,
}

#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum SlotOperation {
    Registers,
    ReadPhysicalMemory,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SlotCapabilities {
    pub execution: Execution,
    pub operations: BTreeSet<SlotOperation>,
}

/// Identifies the kind of input support a caller wants to test.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum InjectionTarget {
    Button,
    Bus(ChannelId),
    Fault(String),
    Drive,
    Command,
}

/// Session operations an adapter implements for a backend. Operations
/// outside the set return `SessionError::Unsupported`; finer support (step
/// units, slots, inputs) is described by the other fields.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum SessionOperation {
    Start,
    RunUntil,
    Resume,
    Pause,
    Stop,
    Reset,
    SetPace,
    Step,
    Observation,
    Metrics,
    Events,
    ConfigureTrace,
    Inject,
}

/// Which `run_until` deadlines a backend can land on.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub enum DeadlineSupport {
    #[default]
    None,
    /// Only the configured end of the timeline, fixed when it loads.
    ConfiguredEnd,
    /// Any time at this resolution; others land on the next multiple.
    Any { resolution: VirtualDuration },
}

/// When timed inputs can land.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub enum LandingSupport {
    #[default]
    None,
    /// At the next boundary the backend reaches, without a published time,
    /// and at the listed instants if requested before `start`.
    NextBoundary { preloaded: Vec<VirtualTime> },
    /// At any time at this resolution.
    Any { resolution: VirtualDuration },
}

/// What a run's own controls can do, as the apps offer them.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Controls {
    /// Any speed of the list, chosen while it runs.
    pub pace: bool,
    pub step: bool,
}

/// Negotiated features of one loaded generation. Channel names are scoped
/// to the robot model; matcher names include a version.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Capabilities {
    pub operations: BTreeSet<SessionOperation>,
    pub deadlines: DeadlineSupport,
    pub input_landing: LandingSupport,
    /// Pace can change while running, not only before `start`.
    pub pace_while_running: bool,
    /// Any pace factor, not only real time and maximum.
    pub pace_factors: bool,
    /// Best timing of published event stamps.
    pub event_timing: StampTiming,
    pub slots: BTreeMap<SlotId, SlotCapabilities>,
    pub channels: Vec<ChannelDescriptor>,
    pub signals: Vec<SignalDescriptor>,
    pub focus_mcu: Option<SlotId>,
    /// One normal handoff of the active scheduler (`StepUnit::SyncBoundary`).
    pub sync_step: bool,
    pub native_tick: bool,
    pub buttons: BTreeSet<String>,
    pub fault_kinds: BTreeSet<String>,
    /// The robot can be driven by hand.
    pub drive: bool,
    /// What a run can wait for.
    pub milestones: BTreeSet<Milestone>,
    /// The commands the run takes.
    pub commands: &'static [RobotCommand],
    /// The channel of the console that stands beside the Linux one, in a run
    /// that has it: the MCU's, or that of a link to a processor stood in for.
    pub mcu_console: Option<ChannelId>,
}

impl Capabilities {
    pub fn supports_slot(&self, slot: &SlotId, operation: SlotOperation) -> bool {
        self.slots
            .get(slot)
            .is_some_and(|caps| caps.operations.contains(&operation))
    }

    pub fn controls(&self) -> Controls {
        let has = |operation| self.operations.contains(&operation);
        Controls {
            pace: has(SessionOperation::SetPace) && self.pace_factors && self.pace_while_running,
            step: has(SessionOperation::Step) && (self.sync_step || self.native_tick),
        }
    }

    pub fn steps(&self, unit: StepUnit) -> bool {
        match unit {
            StepUnit::SyncBoundary => self.sync_step,
            StepUnit::NativeTick => self.native_tick,
        }
    }

    pub fn supports_input(&self, target: &InjectionTarget) -> bool {
        match target {
            InjectionTarget::Button => !self.buttons.is_empty(),
            InjectionTarget::Bus(id) => self.channels.iter().any(|channel| {
                &channel.id == id
                    && channel.can_inject
                    && channel.kind == ChannelKind::ByteStream(Direction::Rx)
            }),
            InjectionTarget::Fault(kind) => self.fault_kinds.contains(kind),
            InjectionTarget::Drive => self.drive,
            InjectionTarget::Command => !self.commands.is_empty(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::session::Domain;

    #[test]
    fn input_support_is_explicit_for_each_channel() {
        let id = ChannelId("ap.uart0.rx".into());
        let mut caps = Capabilities::default();
        caps.channels.push(ChannelDescriptor {
            id: id.clone(),
            aliases: vec![],
            domain: Domain::Slot(SlotId("ap".into())),
            kind: ChannelKind::ByteStream(Direction::Rx),
            can_inject: true,
        });
        assert!(caps.supports_input(&InjectionTarget::Bus(id)));
        assert!(!caps.supports_input(&InjectionTarget::Bus(ChannelId("ap.uart0.tx".into()))));
    }
}
