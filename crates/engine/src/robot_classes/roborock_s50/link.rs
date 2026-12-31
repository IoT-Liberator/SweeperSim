// SPDX-License-Identifier: Apache-2.0
//! What passes between the S50's two halves: the AP's bytes and levels one way,
//! the MCU's report of an interval the other, and what the Linux half asks of
//! whatever stands in the MCU's place.

use sweepersim_error::Error;
use crate::{
    library_runner::names::Published,
    physics::disturbances::Disturbance,
    processor::{Inspect, Inspected},
    sensors::lidar::Table,
};

pub(crate) use crate::sensors::lidar::Ray as RaySample;

/// The motion controller as the Linux half drives it. One request is
/// outstanding at most.
pub(crate) trait Mcu {
    /// Run `ticks` of the simulator's clock with `rx` on the wires and the
    /// scanner turning as `table` says.
    fn step(&mut self, ticks: u64, rx: ApInputs, table: Table) -> Result<FromMcu, Error>;
    /// Start such an interval and return at once; [`Mcu::finish`] must collect
    /// its report before the next request.
    fn begin(&mut self, ticks: u64, rx: ApInputs, table: Table) -> Result<(), Error>;
    fn finish(&mut self) -> Result<FromMcu, Error>;
    /// Press panel key `A`, `B` or `C` for `ms`.
    fn button(&mut self, key: char, ms: u32) -> Result<FromMcu, Error>;
    /// Record a compass read the AP completed. It advances nothing and has no
    /// reply.
    fn compass(&mut self, at: u64, bus: u8, address: u8, record: Vec<u8>) -> Result<(), Error>;
    /// Change the world or a part, in order with the intervals.
    fn disturb(&mut self, change: Disturbance) -> Result<(), Error>;
    fn configure(&mut self, battery_soc: Option<f64>, sense: bool) -> Result<(), Error>;
    /// Read the MCU without changing it; the answer is the report's `inspected`.
    fn inspect(&mut self, query: Inspect) -> Result<FromMcu, Error>;
}

#[derive(Debug, Default)]
pub(crate) struct FromMcu {
    pub ticks: u64,
    pub events: Vec<[u64; 4]>,
    pub resets: Vec<(u64, &'static str)>,
    /// Lines the chip said about itself.
    pub notices: Vec<String>,
    /// Decoded TLV 7 reports since the MCU first booted.
    pub received: u64,
    /// Version replies (TLV 1, 64 bytes) since the MCU first booted.
    pub replies: u64,
    /// AP bytes that arrived while the MCU receiver was disabled.
    pub rx_inactive: u64,
    /// Axle pose in the same scene coordinates as the ray endpoints.
    pub pose: Option<[f64; 3]>,
    /// Height of the axle point above the floor, and chassis roll and
    /// pitch. The AP projects the scene magnetic field using this attitude.
    pub z_roll_pitch: Option<[f64; 3]>,
    pub rays: Vec<RaySample>,
    pub ready: bool,
    pub led_pwm_pct: Option<f64>,
    pub panel_pct: Option<[Option<f64>; 4]>,
    /// Panel keys: one currently held, presses so far, name of the last one.
    pub key_pressed: bool,
    pub key_count: u32,
    pub last_key: Option<&'static str>,
    /// The board view, when the run publishes it and it is due.
    pub sense: Option<Vec<Published>>,
    pub inspected: Option<Result<Inspected, Error>>,
    /// Host time the worker spent on the request. Diagnostic only: nothing
    /// the guest can observe may depend on it.
    pub host_ns: u64,
}

/// What the AP puts on the wires to the MCU.
pub(crate) enum FromAp {
    Byte(u8),
    Idle(bool),
}

/// AP outputs headed to the MCU, each at its AP tick. Their order is kept,
/// even when several UART and GPIO writes share a timestamp in a single AP slice.
#[derive(Default)]
pub(crate) struct ApInputs {
    pub events: Vec<(u64, FromAp)>,
    pub uart: usize,
    /// The AP tick at which the interval that carries these begins.
    pub from_ap: u64,
}

impl ApInputs {
    /// The parallel link transports writes one slice later, so the caller adds
    /// that slice to keep the offset of each AP timer read within it.
    pub fn byte(&mut self, at: u64, byte: u8) {
        self.uart += 1;
        self.events.push((at, FromAp::Byte(byte)));
    }

    pub fn idle(&mut self, at: u64, high: bool) {
        self.events.push((at, FromAp::Idle(high)));
    }

    pub fn is_empty(&self) -> bool {
        self.events.is_empty()
    }

    pub fn has_edges(&self) -> bool {
        self.uart != self.events.len()
    }

    pub fn take(&mut self, from_ap: u64) -> Self {
        let mut batch = std::mem::take(self);
        batch.from_ap = from_ap;
        batch
    }
}
