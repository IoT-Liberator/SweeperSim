// SPDX-License-Identifier: Apache-2.0
//! Optional bench terminal on the service console's serial port, separate from
//! the application processor's cable.
use crate::{processor::Processor, robot_classes::roborock_s50::wiring::pinout::Serial};
use std::collections::VecDeque;
use sweepersim_error::Error;

#[derive(Default)]
pub(crate) struct Terminal {
    wire: VecDeque<(u64, u8)>,
    pub(crate) inactive: u64,
}

impl Terminal {
    pub(crate) fn deadline(&self) -> Option<u64> {
        self.wire.front().map(|p| p.0)
    }

    // Sample the configured terminal rate at submission. A byte is
    // received after a full 8N1 frame, even when appended to a busy wire.
    pub(crate) fn enqueue(
        &mut self,
        chip: &dyn Processor,
        port: Serial,
        now: u64,
        bytes: Vec<u8>,
    ) -> Result<(), Error> {
        let frame = chip.frame_ticks(port.point).ok_or_else(|| {
            Error::fault(format!("USART{} has no programmed baud rate", port.number))
        })?;
        let mut at = self.wire.back().map_or(now, |p| now.max(p.0));
        if bytes.len() as u64 > (u64::MAX - at) / frame {
            return Err(Error::fault(format!(
                "USART{} tick count overflow",
                port.number
            )));
        }
        self.wire.extend(bytes.into_iter().map(|b| {
            at += frame;
            (at, b)
        }));
        Ok(())
    }

    pub(crate) fn inject(
        &mut self,
        chip: &mut dyn Processor,
        port: Serial,
        now: u64,
    ) -> Result<(), Error> {
        while self.deadline().is_some_and(|at| at <= now) {
            let (_, byte) = self.wire.pop_front().unwrap();
            if !chip.send(port.point, byte)? {
                self.inactive += 1;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
