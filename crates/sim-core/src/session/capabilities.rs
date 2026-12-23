// SPDX-License-Identifier: Apache-2.0
use super::{
    ChannelDescriptor, ChannelId, ChannelKind, Direction, SignalDescriptor, SlotId, StampTiming,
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
    ReadVirtualMemory,
    Peripherals,
    Breakpoint,
    Watchpoint,
    Disassemble,
    Symbols,
    WriteRegisters,
    WriteMemory,
    Reset,
}

/// Exact means transparent to free running at equivalent horizons.
/// Perturbing support must be advertised explicitly and journaled when used.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum StepSupport {
    Unsupported,
    Exact,
    Perturbing,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SlotCapabilities {
    pub execution: Execution,
    pub instruction_step: StepSupport,
    pub operations: BTreeSet<SlotOperation>,
}

#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum SnapshotMethod {
    Replay,
    State,
}

/// Identifies the kind of input support a caller wants to test.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum InjectionTarget {
    Button,
    Bus(ChannelId),
    SpiReply(ChannelId),
    Pin(ChannelId),
    World,
    Fault(String),
    ClearFault,
    ResetSlot(SlotId),
    WriteRegisters(SlotId),
    WriteMemory(SlotId),
}

/// Coverage of optional trigger families. Channel/slot checks also apply.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum ConditionKind {
    Bus,
    Digital,
    Console,
    Pose,
    Contact,
    Signal,
    Fault,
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
    StopPoints,
    Inspect,
    Snapshots,
    RecordHeader,
    Export,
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
    pub peripheral_step: bool,
    pub world_step: bool,
    /// One normal handoff of the active scheduler (`StepUnit::SyncBoundary`).
    pub sync_step: bool,
    pub native_tick: bool,
    pub replay: bool,
    pub snapshots: BTreeSet<SnapshotMethod>,
    pub pins_drivable: BTreeSet<ChannelId>,
    pub buttons: BTreeSet<String>,
    pub world_edit: bool,
    pub fault_kinds: BTreeSet<String>,
    pub conditions: BTreeSet<ConditionKind>,
    pub matchers: BTreeSet<String>,
}

impl Capabilities {
    pub fn supports_slot(&self, slot: &SlotId, operation: SlotOperation) -> bool {
        self.slots
            .get(slot)
            .is_some_and(|caps| caps.operations.contains(&operation))
    }

    pub fn step_support(&self, unit: &StepUnit) -> StepSupport {
        let supported = match unit {
            StepUnit::Instruction(slot) => {
                return self
                    .slots
                    .get(slot)
                    .filter(|caps| caps.execution == Execution::Emulated)
                    .map_or(StepSupport::Unsupported, |caps| caps.instruction_step)
            }
            StepUnit::PeripheralEvent => self.peripheral_step,
            StepUnit::World => self.world_step,
            StepUnit::SyncBoundary => self.sync_step,
            StepUnit::NativeTick => self.native_tick,
        };
        if supported {
            StepSupport::Exact
        } else {
            StepSupport::Unsupported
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
            InjectionTarget::SpiReply(id) => self.channels.iter().any(|channel| {
                &channel.id == id && channel.can_inject && channel.kind == ChannelKind::SpiExchange
            }),
            InjectionTarget::Pin(id) => self.pins_drivable.contains(id),
            InjectionTarget::World => self.world_edit,
            InjectionTarget::Fault(kind) => self.fault_kinds.contains(kind),
            InjectionTarget::ClearFault => !self.fault_kinds.is_empty(),
            InjectionTarget::ResetSlot(slot) => self.supports_slot(slot, SlotOperation::Reset),
            InjectionTarget::WriteRegisters(slot) => {
                self.supports_slot(slot, SlotOperation::WriteRegisters)
            }
            InjectionTarget::WriteMemory(slot) => {
                self.supports_slot(slot, SlotOperation::WriteMemory)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::session::Domain;

    #[test]
    fn instruction_steps_are_slot_specific_and_native_never_steps() {
        let mcu = SlotId("mcu".into());
        let ap = SlotId("ap".into());
        let mut caps = Capabilities::default();
        for (slot, execution) in [(&mcu, Execution::Emulated), (&ap, Execution::Native)] {
            caps.slots.insert(
                slot.clone(),
                SlotCapabilities {
                    execution,
                    instruction_step: StepSupport::Exact,
                    operations: BTreeSet::from([SlotOperation::Registers]),
                },
            );
        }
        assert_eq!(
            caps.step_support(&StepUnit::Instruction(mcu.clone())),
            StepSupport::Exact
        );
        assert!(caps.supports_slot(&mcu, SlotOperation::Registers));
        assert!(!caps.supports_slot(&mcu, SlotOperation::Breakpoint));
        assert_eq!(
            caps.step_support(&StepUnit::Instruction(ap)),
            StepSupport::Unsupported
        );
        assert_eq!(
            caps.step_support(&StepUnit::Instruction(SlotId("absent".into()))),
            StepSupport::Unsupported
        );
    }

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
        assert!(caps.supports_input(&InjectionTarget::Bus(id.clone())));
        assert!(!caps.supports_input(&InjectionTarget::SpiReply(id.clone())));
        assert!(!caps.supports_input(&InjectionTarget::Pin(id)));
        assert!(!caps.supports_input(&InjectionTarget::Bus(ChannelId("ap.uart0.tx".into()))));
    }
}
