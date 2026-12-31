// SPDX-License-Identifier: Apache-2.0
use super::{
    ChannelId, InjectionTarget, Removable, SensorId, SessionKey, SlotId, Stamp, VirtualDuration,
    VirtualTime,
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

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Landing {
    NextBoundary,
    /// Lower bound; backend publishes the actual legal landing time.
    At(VirtualTime),
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct InjectionId(pub NonZeroU64);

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

/// A command that the phone app gives a robot through its radio processor. It
/// is not a panel button.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RobotCommand {
    pub id: &'static str,
    /// Its name for a user; the message's code is its key in the string table.
    pub title: crate::messages::Message<'static>,
}

/// Inputs applied to simulated hardware or the simulated world.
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
    Fault(FaultSpec),
    /// Drive a robot by hand, as its navigating processor would ask: held to
    /// the description's speeds, and nothing but zeros brakes.
    Drive {
        forward_m_s: f64,
        yaw_rad_s: f64,
    },
    /// One of the robot's [`RobotCommand`]s.
    Command {
        id: String,
    },
}

impl Input {
    /// Stand the robot at `(x, y)` metres of its scene, heading `yaw` radians.
    pub fn place(x: f64, y: f64, yaw: f64) -> Self {
        let parameters = [("x", x), ("y", y), ("yaw", yaw)];
        Input::Fault(FaultSpec {
            kind: "place".into(),
            target: FaultTarget::ModelPart("robot".into()),
            parameters: parameters
                .map(|(name, value)| (name.into(), FaultValue::Number(value)))
                .into(),
            duration: None,
        })
    }

    /// Put `part` on the robot, or take it off.
    pub fn fit(part: Removable, fitted: bool) -> Self {
        let (kind, fits) = part.fault();
        Input::Fault(FaultSpec {
            kind: kind.into(),
            target: FaultTarget::ModelPart(part.id().into()),
            parameters: vec![("active".into(), FaultValue::Boolean(fitted == fits))],
            duration: None,
        })
    }

    /// The capability a request needs. The host also validates concrete IDs and
    /// parameters.
    pub fn target(&self) -> InjectionTarget {
        match self {
            Self::Button { .. } => InjectionTarget::Button,
            Self::Bus { channel, .. } => InjectionTarget::Bus(channel.clone()),
            Self::Fault(fault) => InjectionTarget::Fault(fault.kind.clone()),
            Self::Drive { .. } => InjectionTarget::Drive,
            Self::Command { .. } => InjectionTarget::Command,
        }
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
