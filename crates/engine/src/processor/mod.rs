// SPDX-License-Identifier: Apache-2.0
//! An emulated chip, as the code around it sees it: it runs up to a moment,
//! takes and shows values at named points and talks over its serial ports.
//! The circuits that must answer its firmware at once live beside it and
//! publish points too; everything else is the caller's business. All times are
//! the simulator's ticks; a chip that counts another clock converts.

use sweepersim_error::Error;
pub(crate) mod allwinner_r16;
pub(crate) mod rk3308;
pub(crate) mod stm32f103;
#[cfg(test)]
pub(crate) mod tests;
pub(crate) mod worker_client;

use std::borrow::Cow;
use std::time::Duration;

/// A pin, a PWM output, a serial port or a value of a circuit, as the chip
/// that named it knows it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Point(pub(crate) u32);

/// A pin or port and the level that means its signal's sense.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Level {
    pub point: Point,
    pub active_high: bool,
}

/// What a caller wants of the place it names.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PointKind {
    /// A digital pin, driven by the chip or by the board.
    Pin,
    /// A pin with an input of an analog converter.
    Analog,
    /// The duty of a timer or PWM output, open while it is off.
    Pwm,
    /// The share of time a pin is high as configured, whether a timer or the
    /// program drives it; open when neither does.
    PwmPin,
    /// A serial port. `get` says whether the program has set it up to talk.
    Serial,
    /// A value of a circuit beside the chip.
    Circuit,
}

/// What stands at a point: a level, a share of the pin's rail or of a
/// converter's full scale (an analog voltage, or the share of time an output
/// is high), or a part's physical quantities in the unit its point names.
pub(crate) use sweepersim_worker_link::proto::Value;

/// A part beside a chip that answers its firmware at once.
pub(crate) use sweepersim_worker_link::circuit::Circuit;

pub(crate) trait Reading {
    /// Whether a logic level stands here and it is high.
    fn high(&self) -> bool;
    /// The one quantity of a part's point.
    fn number(&self) -> Option<f64>;
}

impl Reading for Value {
    fn high(&self) -> bool {
        *self == Self::Level(true)
    }

    fn number(&self) -> Option<f64> {
        match self {
            Self::Numbers(n) if n.len() == 1 => Some(n[0]),
            _ => None,
        }
    }
}

/// Why a chip resets itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ResetCause {
    /// The program asked.
    Software,
    /// The watchdog expired; a chip with two has a second one with a window.
    Watchdog,
    WindowWatchdog,
}

/// What left a chip, or happened to it, during a slice.
#[derive(Debug, PartialEq)]
pub(crate) enum Happened {
    /// `at`: when it left the port, or the end of the slice where the chip
    /// cannot say.
    Byte { at: u64, port: Point, byte: u8 },
    /// Words exchanged with a device on a synchronous bus of the chip.
    /// `since_reset`: ticks from the chip's latest reset to the exchange.
    Transfer {
        since_reset: u64,
        bus: u8,
        sent: Vec<u8>,
        received: Vec<u8>,
    },
    /// A pin changed, or a value of a circuit, at a moment within the slice.
    Pin { at: u64, pin: Point, value: Value },
    /// A step of a transfer that a bus controller completed, for observers.
    BusState {
        at: u64,
        bus: u8,
        status: u8,
        byte: u8,
    },
    /// Something the chip says about itself. `ends`: why the run cannot go on.
    Notice { line: String, ends: Option<String> },
    /// Library firmware says that it has started.
    Ready,
    /// The chip asks to be reset; the caller calls [`Processor::reset`] with the cause.
    Reset { cause: ResetCause },
}

/// What running a chip has cost the host, for a run's closing account.
/// Nothing its firmware sees depends on it.
#[derive(Clone, Default)]
pub(crate) struct HostCost {
    /// How the emulation is reached.
    pub describe: String,
    pub quanta: u64,
    /// Host time from posting a quantum to holding its reply.
    pub wait: Duration,
    /// Of that, the time the emulator itself spent.
    pub worker: Duration,
    /// Extra round trips for a full ring of events.
    pub saturated: u64,
}

impl HostCost {
    /// The line of a run's account that says it.
    pub(crate) fn line(&self) -> String {
        let per_quantum = |total: Duration| total.as_secs_f64() * 1e6 / self.quanta.max(1) as f64;
        format!(
            "IPC {} quanta={} host_wait={:.3}s worker={:.3}s wait_per_quantum_us={:.2} \
             overhead_per_quantum_us={:.2} saturated={}",
            self.describe,
            self.quanta,
            self.wait.as_secs_f64(),
            self.worker.as_secs_f64(),
            per_quantum(self.wait),
            per_quantum(self.wait.saturating_sub(self.worker)),
            self.saturated,
        )
    }
}

pub(crate) trait Processor {
    /// The point that a place name of the description's `sim:wires` means,
    /// such as `PB1`, `TIM3_CH4`, `PB10/TIM2_CH3` or `USART2` on an STM32, or
    /// `NAME.quantity` of a circuit beside the chip. Refused when the chip has
    /// no such place or circuit, or the place is not of this kind.
    fn point(&self, name: &str, kind: PointKind) -> Result<Point, Error>;
    /// The chip's time: where its latest slice stopped, also a failed one.
    fn now(&self) -> u64;
    /// Start a slice towards `until` and return the tick before which nothing
    /// of this slice can reach another chip: a caller of several chips may run
    /// the others up to it meanwhile, and where it is no later than [`now`],
    /// it gives all chips the same `until` and carries bytes and levels over
    /// once all have finished.
    ///
    /// [`now`]: Processor::now
    fn begin(&mut self, until: u64) -> Result<u64, Error>;
    /// End the slice and return where it stopped: at `until`, or past it, a
    /// few ticks for an emulated core and more for a chip that the host's
    /// hardware runs or one that its own timer woke from sleep. A slice towards a tick that is not after [`now`] runs
    /// nothing. `out` receives what happened, also when the slice failed.
    ///
    /// [`now`]: Processor::now
    fn finish(&mut self, out: &mut Vec<Happened>) -> Result<u64, Error>;
    /// Restart the chip. What survives a reset of the real one stays.
    fn reset(&mut self, cause: ResetCause) -> Result<(), Error>;
    /// What the board puts at a point from now on; [`Value::Open`] takes it
    /// away. A point that takes no value ignores it.
    fn set(&mut self, point: Point, value: Value);
    /// Whether [`Processor::set_at`] can be used.
    fn sets_ahead(&self) -> bool {
        false
    }
    /// Put a level on a pin from tick `at` on, which is after [`now`], and no
    /// later than the end of the next slice: the program sees it at that
    /// moment without a slice ending there. Not called unless
    /// [`Processor::sets_ahead`].
    ///
    /// [`now`]: Processor::now
    fn set_at(&mut self, _at: u64, _point: Point, _high: bool) {}
    /// What stands at a point now. Changes nothing.
    fn get(&self, point: Point) -> Value;
    /// Give a byte to a serial port now. `false`: the port was not receiving
    /// and the byte is lost.
    fn send(&mut self, port: Point, byte: u8) -> Result<bool, Error>;
    /// Bytes given to a serial port that the program has not taken yet.
    fn waiting(&self, port: Point) -> usize;
    /// How long one byte takes at the rate the firmware has programmed.
    fn frame_ticks(&self, port: Point) -> Option<u64>;
    /// The CPU's registers; none when no CPU is emulated.
    fn registers(&self) -> Vec<(&'static str, u64)>;
    /// Memory or peripheral registers, read without any effect on them.
    fn read(&self, from: u64, bytes: usize) -> Result<Cow<'_, [u8]>, Error>;
    /// The host's cost so far; nothing for a chip that does not count it.
    fn report(&self) -> HostCost {
        HostCost::default()
    }
}

/// What can be asked of an emulated processor without changing it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Inspect {
    Registers,
    /// Flash, RAM or peripheral registers, as [`Processor::read`] reads them.
    Memory {
        from: u64,
        bytes: u32,
    },
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum Inspected {
    Registers(Vec<(String, u64)>),
    Memory(Vec<u8>),
}
