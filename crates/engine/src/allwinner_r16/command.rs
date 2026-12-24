// SPDX-License-Identifier: Apache-2.0
//! What a run is asked to do while it goes, as values.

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
    /// Type on the guest's console; the answer carries the ticket back.
    Uart0 { ticket: u64, bytes: Vec<u8> },
}

/// Where a run's commands come from: `None` while there is none, an error for
/// words that are no command, which the board refuses with that reason.
pub(crate) type Control<'a> = dyn FnMut() -> Option<Result<Command, String>> + 'a;
