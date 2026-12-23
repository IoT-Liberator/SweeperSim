// SPDX-License-Identifier: MIT OR Apache-2.0
//! What is wired to a pad and changes by itself or with a bus access: a
//! part's interrupt line, an encoder.

/// Times are nanoseconds.
pub trait Signal: Send {
    fn advance(&mut self, now: u64);
    /// When the level changes by itself next.
    fn due(&self) -> Option<u64>;
    /// `None`: the signal lets go of the pad.
    fn level(&self) -> Option<bool>;
}

/// A signal on its pad, and the level last put there.
pub struct Connection {
    pub pin: crate::Pin,
    pub signal: Box<dyn Signal>,
    pub level: Option<bool>,
}

/// A voltage at a converter input which follows what the pads do, such as an
/// analog switch's output.
pub trait Analog: Send {
    /// `high` gives the level of a pad.
    fn millivolts(&self, high: &dyn Fn(crate::Pin) -> bool) -> u32;
}
