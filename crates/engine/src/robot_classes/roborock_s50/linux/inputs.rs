// SPDX-License-Identifier: Apache-2.0
//! What a run is given while it goes, applied to the Linux half as it stands.

use super::*;
use crate::{
    physics::disturbances::{record, Disturbance},
    session::FaultSpec,
};
use sweepersim_error::Error;

/// Bytes the guest's console takes before it refuses more.
const CONSOLE_INPUT: usize = 65_536;

impl LinuxHalf {
    /// Type on the guest's console; `false`: its queue has no room, and
    /// nothing was taken.
    pub(crate) fn type_on_console(
        &mut self,
        bytes: &[u8],
        out: &mut Listener,
    ) -> Result<bool, Error> {
        if self.chip.waiting(self.points.console) + bytes.len() > CONSOLE_INPUT {
            self.tell(
                out,
                Report::Refused {
                    why: "UART0 input queue full".into(),
                },
            )?;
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
    pub(crate) fn check_fault(&self, spec: &FaultSpec, ending: bool) -> Result<(), Error> {
        self.disturbance(spec, ending).map(drop)
    }

    /// The change `spec` asks of the world or a part.
    pub(crate) fn disturbance(&self, spec: &FaultSpec, ending: bool) -> Result<Disturbance, Error> {
        match Disturbance::from_spec(spec, ending, &[], &self.floors)? {
            Disturbance::Part { part, .. } if !self.parts.contains(&part) => {
                Err(Error::fault(part.absent()))
            }
            change => Ok(change),
        }
    }

    /// Say that the change `spec` asked for was made.
    pub(crate) fn disturbed(
        &mut self,
        spec: &FaultSpec,
        ending: bool,
        out: &mut Listener,
    ) -> Result<(), Error> {
        let at_ns = tick::ns(AP_CLOCK.tick(self.ticks));
        self.tell(
            out,
            Report::Disturbance {
                record: record(spec, ending),
                at_ns,
            },
        )
    }

    /// Report the peripheral events of both processors from now on, or not.
    pub(crate) fn set_tracing(&mut self, on: bool) {
        self.tap.on = on;
        self.linux_tap.on = on;
        self.chip.set(self.points.bus_trace, Value::Level(on));
    }

    /// The run stands here: report the events gathered so far. The wall time
    /// until the next slice counts neither as run time nor for the pacing.
    pub(crate) fn stand_still(&mut self, out: &mut Listener) -> Result<(), Error> {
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
}
