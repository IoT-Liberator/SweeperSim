// SPDX-License-Identifier: Apache-2.0
//! An emulated chip, as the code around it sees it: it runs up to a moment,
//! takes and shows values at named points and talks over its serial ports.
//! The circuits that must answer its firmware at once live beside it and
//! publish points too; everything else is the caller's business. All times are
//! the simulator's ticks; a chip that counts another clock converts.

pub(crate) mod stm32f103;
#[cfg(test)]
mod tests;

use std::borrow::Cow;

/// A pin, a timer output, a serial port or a value of a circuit, as the chip
/// that named it knows it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Point(pub(crate) u32);

/// What stands at a point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Value {
    /// Nothing drives it.
    Open,
    /// A logic level.
    Level(bool),
    /// A part of the pin's rail or of a converter's full scale, 0 to 1: an
    /// analog voltage or the share of time an output is high.
    Share(f64),
    /// A physical quantity, in the unit the point's name says.
    Number(f64),
    /// What an inertial sensor takes or holds, in its converter's counts.
    Motion { gyro: [i16; 3], accel: [i16; 3] },
}

/// A part beside a chip that answers its firmware at once.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Circuit {
    /// A BQ24773 battery charger on an I²C bus.
    Charger { bus: u32, address: u8 },
    /// A BMI160 inertial sensor on the second SPI, with its interrupt line at
    /// `ready`. `limit`: how many samples it takes before it stops.
    Imu { ready: Point, limit: Option<u64> },
    /// An analog switch that puts one of eight sources on `output`: the two
    /// `select` outputs choose one of four, and `bank`, when there is one, one
    /// of the two sets of four.
    AnalogSwitch { output: Point, select: [Point; 2], bank: Option<Point> },
}

/// What left a chip, or happened to it, during a slice.
#[derive(Debug, PartialEq)]
pub(crate) enum Happened {
    Byte { at: u64, port: Point, byte: u8 },
    /// Words exchanged with a device on a synchronous bus of the chip, at the
    /// chip's own instruction count.
    Transfer { stamp: u64, bus: u8, sent: Vec<u8>, received: Vec<u8> },
    /// Library firmware says that it has started.
    Ready,
    /// The chip asks to be reset; the caller calls [`Processor::reset`] with the cause.
    Reset { cause: &'static str },
}

pub(crate) trait Processor {
    /// The point that a place name of the description's `sim:wires` means.
    fn point(&self, name: &str) -> Result<Point, String>;
    /// Start a slice towards `until`. Returns how far other processors may
    /// already run beside it.
    fn begin(&mut self, until: u64) -> Result<u64, String>;
    /// End the slice and return where it stopped, at `until` or a few ticks
    /// past it. `out` receives what happened, also when the slice failed.
    fn finish(&mut self, out: &mut Vec<Happened>) -> Result<u64, String>;
    /// Restart the chip. What survives a reset of the real one stays.
    fn reset(&mut self, cause: &'static str) -> Result<(), String>;
    /// What the board puts at a point from now on.
    fn set(&mut self, point: Point, value: Value);
    /// What stands at a point now. Changes nothing.
    fn get(&self, point: Point) -> Value;
    /// Give a byte to a serial port now. `false`: the port was not receiving
    /// and the byte is lost.
    fn send(&mut self, port: Point, byte: u8) -> Result<bool, String>;
    /// How long one byte takes at the rate the firmware has programmed.
    fn frame_ticks(&self, port: Point) -> Option<u64>;
    /// The CPU's registers; none when no CPU is emulated.
    fn registers(&self) -> Vec<(&'static str, u64)>;
    /// Memory or peripheral registers, read without any effect on them.
    fn read(&self, from: u64, bytes: usize) -> Result<Cow<'_, [u8]>, String>;
}
