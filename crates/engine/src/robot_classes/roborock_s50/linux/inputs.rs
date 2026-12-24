// SPDX-License-Identifier: Apache-2.0
//! What a run is given while it goes, applied to the Linux half as it stands.

use super::*;
use crate::{
    physics::disturbances::{record, Disturbance},
    session::FaultSpec,
};

/// Bytes the guest's console takes before it refuses more.
const CONSOLE_INPUT: usize = 65_536;

impl LinuxHalf {
    /// Press panel key `A`, `B` or `C`.
    pub(crate) fn key(&mut self, key: char, out: &mut Listener) -> Result<(), String> {
        self.advance_mcu(true, out)?;
        let frame = self.press(key, out)?;
        self.link.receive(&frame, self.ticks, out)?;
        self.observe(&frame, out)?;
        let name = ["KeyA", "KeyB", "KeyC"][usize::from(key as u8 - b'A')];
        let acknowledged = frame.key_pressed && frame.last_key == Some(name);
        self.tell(out, Report::Key { key, acknowledged })
    }

    /// Type on the guest's console; `false`: its queue has no room, and
    /// nothing was taken.
    pub(crate) fn type_on_console(&mut self, bytes: &[u8], out: &mut Listener) -> Result<bool, String> {
        if self.chip.waiting(self.points.console) + bytes.len() > CONSOLE_INPUT {
            self.tell(out, Report::Refused { why: "UART0 input queue full".into() })?;
            return Ok(false);
        }
        for &byte in bytes {
            self.chip.send(self.points.console, byte)?;
            self.console_pending = true;
            self.linux_tap.uart0(true, self.ticks, byte);
        }
        self.tell(out, Report::Uart0Queued { count: bytes.len() })?;
        Ok(true)
    }

    /// Whether the robot has the parts for [`Self::disturb`] to change.
    pub(crate) fn check_fault(&self, spec: &FaultSpec, ending: bool) -> Result<(), String> {
        Disturbance::from_spec(spec, ending, &[], &self.floors).map(drop)
    }

    /// Change the world or a part as `spec` says; `ending`: undo what had a
    /// duration.
    pub(crate) fn disturb(&mut self, spec: &FaultSpec, ending: bool, out: &mut Listener) -> Result<(), String> {
        let change = Disturbance::from_spec(spec, ending, &[], &self.floors)?;
        // Before the link opens there is no interval to close, and opening it
        // here would shift the link.
        if self.link.last.is_some() {
            self.advance_mcu(true, out)?;
        }
        self.mcu.disturb(change)?;
        let at_ns = tick::ns(AP_CLOCK.tick(self.ticks));
        self.tell(out, Report::Disturbance { record: record(spec, ending), at_ns })
    }

    /// Report the peripheral events of both processors from now on, or not.
    pub(crate) fn set_tracing(&mut self, on: bool) {
        self.tap.on = on;
        self.linux_tap.on = on;
        self.chip.set(self.points.bus_trace, Value::Level(on));
    }

    /// The run stands here: report the events gathered so far. The wall time
    /// until the next slice counts neither as run time nor for the pacing.
    pub(crate) fn stand_still(&mut self, out: &mut Listener) -> Result<(), String> {
        if let Some(events) = self.tap.flush(0) {
            self.tell(out, events)?;
        }
        self.trace_linux(true, out)?;
        self.stood.get_or_insert_with(Instant::now);
        Ok(())
    }

    /// Report the robot's map every so many virtual seconds, or stop.
    pub(crate) fn map_every(&mut self, period: Option<f64>) {
        let now = self.ticks;
        self.robot_map = period.map(|seconds| RobotMap::new(seconds, now));
    }

    /// Read the MCU without changing it, or how the run is sliced: a reply of
    /// an interval that runs beside the AP is kept for the next slice.
    pub(crate) fn inspect(&mut self, what: Inspect) -> Result<Inspected, String> {
        if self.flying && self.held.is_none() {
            self.held = Some(self.mcu.finish()?);
        }
        self.mcu.inspect(what)?.inspected.unwrap_or_else(|| Err("no answer".into()))
    }
}
