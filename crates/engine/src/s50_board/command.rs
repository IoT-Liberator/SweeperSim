// SPDX-License-Identifier: Apache-2.0
//! What a line of the apps asks of a run, as a value.

use crate::{processor::Inspect, session::FaultSpec};

pub(crate) enum Command {
    Quit,
    /// Report the peripheral events of both processors.
    Trace(bool),
    Pause,
    Resume,
    /// Pause at the first slice at or after this virtual time.
    PauseAt { ns: u64 },
    /// Press panel key `A`, `B` or `C`.
    Key(char),
    /// Report the robot's map every so many virtual seconds, or stop.
    RobotMap(Option<f64>),
    /// Change the world or a part at a virtual time, now when none is given.
    Fault { id: u64, at_ns: Option<u64>, spec: FaultSpec },
    Inspect(Inspect),
    /// Type on the guest's console.
    Uart0 { bytes: Vec<u8> },
}
