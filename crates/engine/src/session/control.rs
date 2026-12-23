// SPDX-License-Identifier: Apache-2.0
use super::{
    ChannelId, InjectionTarget, Pose, Region, SceneConfig, SensorId, SessionKey, SlotId, Stamp,
    StopPointId, Trigger, VirtualDuration, VirtualTime,
};
use std::num::{NonZeroU32, NonZeroU64};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AddressSpace {
    Physical,
    Virtual,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Address {
    pub space: AddressSpace,
    pub value: u64,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct MemoryRange {
    pub address: Address,
    pub bytes: NonZeroU32,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Register {
    pub name: String,
    pub bits: u16,
    pub value: u64,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CpuState {
    pub at: VirtualTime,
    pub registers: Vec<Register>,
    pub halted: bool,
    pub instructions: Option<u64>,
    pub fault: Option<String>,
    pub exceptions: Vec<String>,
    pub clocks_hz: Vec<(String, u64)>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PeripheralDescriptor {
    pub id: String,
    pub channels: Vec<ChannelId>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PeripheralState {
    pub at: VirtualTime,
    pub registers: Vec<Register>,
    pub fields: Vec<(String, u64)>,
    pub derived: Vec<(String, String)>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Instruction {
    pub address: Address,
    pub bytes: Vec<u8>,
    pub text: String,
    pub symbol: Option<Symbol>,
    pub current: bool,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Symbol {
    pub name: String,
    pub address: Address,
    pub bytes: Option<u64>,
    pub kind: Option<String>,
    pub source: Option<(String, u32)>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SymbolQuery {
    Address(Address),
    Name(String),
    Pattern(String),
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PinMode {
    Input,
    Output,
    Alternate,
    Analog,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Pull {
    None,
    Up,
    Down,
}

#[derive(Clone, Debug, PartialEq)]
pub struct PinState {
    pub channel: ChannelId,
    pub mode: PinMode,
    pub alternate_function: Option<String>,
    pub pull: Option<Pull>,
    pub high: Option<bool>,
    pub volts: Option<f64>,
    pub driver: Option<String>,
    pub last_edge: Option<Stamp>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum StopAction {
    Stop,
    Log,
    Count,
}

#[derive(Clone, Debug, PartialEq)]
pub struct StopPointSpec {
    pub trigger: Trigger,
    pub action: StopAction,
    pub enabled: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct StopPoint {
    pub id: StopPointId,
    pub spec: StopPointSpec,
    pub hits: u64,
    pub last_hit: Option<Stamp>,
}

/// Patches are admitted atomically; unsupported or invalid members reject
/// the entire request before any guest state is changed.
#[derive(Clone, Debug, PartialEq)]
pub enum StopPointEdit {
    Add(StopPointSpec),
    Remove(StopPointId),
    Clear,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Landing {
    NextBoundary,
    /// Lower bound; backend publishes the actual legal landing time.
    At(VirtualTime),
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct InjectionId(pub NonZeroU64);

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PinDrive {
    Digital(bool),
    Millivolts(u32),
    Release,
}

#[derive(Clone, Debug, PartialEq)]
pub enum WorldEdit {
    Teleport(Pose),
    AddBox(super::SceneObject),
    Remove(String),
    SetFloor { region: Region, material: String },
    LoadScene(SceneConfig),
}

/// Model-declared fault families and parameter schema. The selected model
/// validates target type, units, parameters and effect before admission.
#[derive(Clone, Debug, PartialEq)]
pub struct FaultSpec {
    pub kind: String,
    pub target: FaultTarget,
    pub parameters: Vec<(String, FaultValue)>,
    pub duration: Option<VirtualDuration>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum FaultTarget {
    Sensor(SensorId),
    Channel(ChannelId),
    Slot(SlotId),
    ModelPart(String),
}

#[derive(Clone, Debug, PartialEq)]
pub enum FaultValue {
    Boolean(bool),
    Number(f64),
    Text(String),
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct MemoryWrite {
    pub address: Address,
    pub bytes: Vec<u8>,
}

/// Inputs applied to simulated hardware or the simulated world. Debug edits
/// are injected at a halted frontier and participate in the same journal.
#[derive(Clone, Debug, PartialEq)]
pub enum Input {
    Button {
        id: String,
        hold: VirtualDuration,
    },
    Bus {
        channel: ChannelId,
        bytes: Vec<u8>,
        spacing: Option<VirtualDuration>,
    },
    /// Supply response words for upcoming modeled SPI exchanges. The
    /// scheduler consumes a word only when a matching exchange occurs.
    SpiReply {
        channel: ChannelId,
        word_bits: NonZeroU32,
        words: Vec<u32>,
    },
    DrivePin {
        channel: ChannelId,
        drive: PinDrive,
        hold: Option<VirtualDuration>,
    },
    World(Vec<WorldEdit>),
    Fault(FaultSpec),
    ClearFault(Option<InjectionId>),
    DebugWrite {
        slot: SlotId,
        registers: Vec<Register>,
        memory: Vec<MemoryWrite>,
        allow_flash: bool,
    },
    ResetSlot {
        slot: SlotId,
    },
}

/// All capability targets implicated by a request; mixed debug edits require
/// both permissions. The host also validates concrete IDs and parameters.
impl Input {
    pub fn targets(&self) -> impl Iterator<Item = InjectionTarget> {
        let mut targets = [None, None];
        targets[0] = match self {
            Self::Button { .. } => Some(InjectionTarget::Button),
            Self::Bus { channel, .. } => Some(InjectionTarget::Bus(channel.clone())),
            Self::SpiReply { channel, .. } => Some(InjectionTarget::SpiReply(channel.clone())),
            Self::DrivePin { channel, .. } => Some(InjectionTarget::Pin(channel.clone())),
            Self::World(_) => Some(InjectionTarget::World),
            Self::Fault(fault) => Some(InjectionTarget::Fault(fault.kind.clone())),
            Self::ClearFault(_) => Some(InjectionTarget::ClearFault),
            Self::ResetSlot { slot } => Some(InjectionTarget::ResetSlot(slot.clone())),
            Self::DebugWrite {
                slot,
                registers,
                memory,
                ..
            } => {
                if !memory.is_empty() {
                    targets[1] = Some(InjectionTarget::WriteMemory(slot.clone()));
                }
                (!registers.is_empty()).then(|| InjectionTarget::WriteRegisters(slot.clone()))
            }
        };
        targets.into_iter().flatten()
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Injection {
    pub when: Landing,
    pub input: Input,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct InjectionTicket {
    pub session: SessionKey,
    pub id: InjectionId,
}

/// An admitted request must eventually have an explicit outcome, including
/// cancellation on stop/reset and rejection at the requested landing.
#[derive(Clone, Debug, PartialEq)]
pub enum InjectionStatus {
    Pending,
    Applied { at: Stamp, effects: Vec<Stamp> },
    Cancelled { at: VirtualTime },
    Rejected(super::SessionError),
}

#[derive(Clone, Debug, PartialEq)]
pub struct FaultInstance {
    pub id: InjectionId,
    pub spec: FaultSpec,
    pub starts: VirtualTime,
    pub ends: Option<VirtualTime>,
}
