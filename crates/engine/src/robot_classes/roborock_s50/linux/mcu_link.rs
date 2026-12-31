// SPDX-License-Identifier: Apache-2.0
//! The serial link between the two processors, as the AP side holds it.

use super::*;
use crate::tick;
use sweepersim_error::Error;

/// The AP side of ttyS2: what has crossed the link and how far the two
/// clocks have been committed.
#[derive(Default)]
pub(super) struct Link {
    /// MCU bytes waiting for room in the UART2 receive FIFO.
    pub(super) queue: VecDeque<(u64, u8)>,
    /// Register libraries may poll DR more often than one character takes.
    /// Keep the register trace intact, but serialize arrival at the AP.
    /// None preserves the original emulator-to-emulator schedule.
    pub(super) wire: Option<u64>,
    pub(super) console: McuLines,
    /// AP tick the MCU has been stepped to. `None` until the link opens.
    pub(super) last: Option<u64>,
    pub(super) ap_epoch: u64,
    pub(super) mcu_epoch: u64,
    pub(super) mcu_ticks: u64,
    pub(super) sync_gap_us: f64,
    pub(super) sync_peak_us: f64,
    pub(super) tx: u64,
    pub(super) rx: u64,
    pub(super) replies: u64,
    pub(super) reports: u64,
    pub(super) startup: u64,
    pub(super) resets: u64,
    pub(super) inactive: u64,
    pub(super) booting: bool,
    pub(super) led_tick: u64,
}

impl Link {
    pub(super) fn next_byte(&mut self) -> Option<u8> {
        if self.queue.front()?.0 > self.mcu_ticks {
            return None;
        }
        self.queue.pop_front().map(|(_, byte)| byte)
    }

    /// The AP and MCU tick of the instant the link opened, once known.
    pub(super) fn epochs(&self) -> Option<(u64, u64)> {
        // The MCU has run its own start by then, so its tick there is not zero.
        (self.mcu_epoch != 0).then_some((self.ap_epoch, self.mcu_epoch))
    }

    /// The half's moment of an MCU tick.
    pub(super) fn moment(&self, mcu: u64) -> Option<u64> {
        moment(self.epochs(), mcu)
    }

    /// Elapsed AP time against acknowledged MCU time, excluding the MCU's
    /// own boot before the link opened.
    pub(super) fn sample_sync(&mut self, now: u64) -> f64 {
        if self.last.is_some() {
            let ap = i128::from(AP_CLOCK.tick(now) - AP_CLOCK.tick(self.ap_epoch));
            let mcu = i128::from(self.mcu_ticks) - i128::from(self.mcu_epoch);
            self.sync_gap_us = (ap - mcu).abs() as f64 / (tick::PER_MS / 1000) as f64;
            self.sync_peak_us = self.sync_peak_us.max(self.sync_gap_us);
        }
        self.sync_gap_us
    }

    /// Bookkeeping common to every MCU reply.
    pub(super) fn note(
        &mut self,
        frame: &FromMcu,
        now: u64,
        out: &mut Listener,
    ) -> Result<(), Error> {
        self.mcu_ticks = frame.ticks;
        self.inactive = frame.rx_inactive;
        for line in &frame.notices {
            out(now, Report::McuNotice(line.clone()))?;
        }
        for (tick, source) in &frame.resets {
            self.resets += 1;
            self.booting = true;
            let at = self.moment(*tick);
            out(
                now,
                Report::McuReset {
                    source,
                    ticks: *tick,
                    count: self.resets,
                    at,
                },
            )?;
        }
        if self.booting && frame.ready {
            self.booting = false;
            out(
                now,
                Report::McuReadyAfterReset {
                    ticks: frame.ticks,
                    inactive: self.inactive,
                },
            )?;
        }
        Ok(())
    }

    pub(super) fn relay(
        &mut self,
        frame: &FromMcu,
        now: u64,
        out: &mut Listener,
    ) -> Result<(), Error> {
        for event in frame.events.iter().filter(|event| event[1] == 1) {
            if let Some(text) = self.console.push(event[2] as u8) {
                let at = self.moment(event[0]);
                out(now, Report::McuConsole { text, at })?;
            }
        }
        Ok(())
    }

    /// Show the MCU console and queue its UART2 bytes for the AP.
    pub(super) fn receive(
        &mut self,
        frame: &FromMcu,
        now: u64,
        out: &mut Listener,
    ) -> Result<(), Error> {
        self.relay(frame, now, out)?;
        for event in frame.events.iter().filter(|event| event[1] == 2) {
            let due = if let Some(free) = &mut self.wire {
                *free = (*free).max(event[0]) + crate::CHAR_TICKS;
                *free
            } else {
                0
            };
            self.queue.push_back((due, event[2] as u8));
            self.rx += 1;
        }
        Ok(())
    }
}
