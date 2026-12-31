// SPDX-License-Identifier: Apache-2.0
//! Bus and serial traces that leave the Linux half in batches.

use super::*;

/// MCU time between two batches of traced events: 20 ms at 72 MHz.
pub(super) const TAP_PERIOD: u64 = 1_440_000;

pub(super) const TAP_BATCH: usize = 512;

/// What the MCU does on its pins, for an observer: every byte on USART1 and
/// USART2, every SPI2 exchange, the IMU's data-ready line, the two wheel
/// encoders and the panel keys and bumper switches, as `[tick, channel, a, b]`
/// with the channel numbers of the MCU bench:
/// 1 USART1 TX byte, 2 USART2 TX byte, 3 USART2 RX byte, 4 SPI2 (MOSI, MISO),
/// 5 IMU data-ready level, 6 left encoder level, 7 right encoder
/// level, 8 panel keys (mask: bit 0 Start/Clean, bit 1 Dock/Home, bit 2 Spot,
/// set while pressed), 9 bumper switches (mask: bit 0 left, bit 1 right,
/// set while pressed). Nothing is sent unless asked for, and the run does not depend on it.
#[derive(Default)]
pub(super) struct Tap {
    pub(super) on: bool,
    pub(super) held: Vec<[u64; 4]>,
    pub(super) flushed: u64,
    /// AP and MCU tick of the instant the link opened, once it has: where the
    /// events stand on the half's clock.
    pub(super) epochs: Option<(u64, u64)>,
}

impl Tap {
    /// Keeps the frame's events and reports a batch once enough have gathered.
    pub(super) fn take(&mut self, frame: &FromMcu) -> Option<Report> {
        if !self.on {
            return None;
        }
        self.held.extend_from_slice(&frame.events);
        let due = frame.ticks.saturating_sub(self.flushed) >= TAP_PERIOD;
        if self.held.len() >= TAP_BATCH || due {
            return self.flush(frame.ticks);
        }
        None
    }

    pub(super) fn flush(&mut self, now: u64) -> Option<Report> {
        self.flushed = self.flushed.max(now);
        (!self.held.is_empty()).then(|| Report::McuEvents {
            rows: std::mem::take(&mut self.held),
            epochs: self.epochs,
        })
    }
}

/// AP time between two batches of traced Linux events: 20 ms at 24 MHz.
pub(super) const LINUX_TAP_PERIOD: u64 = 480_000;

/// Most Linux events kept while the link to the MCU is not open yet.
pub(super) const LINUX_TAP_HOLD: usize = 1 << 21;

/// The Linux side's peripheral events, for an observer, in the shape of the
/// MCU's events: `LINUX_EVENTS [[tick,channel,a,b],...]`, with `tick` in the
/// MCU's 72 MHz clock (the MCU events' own, see [`LinuxTap::batches`]) and the
/// channel numbers continuing those of [`Tap`]:
/// 10 UART0 TX byte, the console as the guest wrote it (`a` the byte, `b` 0);
/// 11 UART0 RX byte, what was typed for the guest
/// (`a` the byte, `b` 0);
/// 12 scanner UART, the scanner's bytes handed to the guest's UART1 in one
/// burst: consecutive 0.5 ms slices of AP time, at most 255 bytes (`a` the
/// burst's first byte, `b` its byte count).
/// 13 a two-wire controller's interrupt acknowledged (`a` status, `b` data register).
/// 14 DLDO output transition (`a` supply number, `b` millivolts or 0 for off).
/// Recorded only while the run is traced, like the MCU's; nothing is kept
/// otherwise, and the run does not depend on it.
#[derive(Default)]
pub(super) struct LinuxTap {
    pub(super) on: bool,
    /// `[AP tick, channel, a, b]`, in the order they happened.
    pub(super) held: Vec<[u64; 4]>,
    /// The open scanner burst: AP tick of its first byte, first byte, count,
    /// AP tick at which the slice of its last byte ends.
    pub(super) burst: Option<(u64, u8, u64, u64)>,
    /// Newest MCU tick sent per channel, so that a channel never goes back.
    pub(super) sent: [u64; 5],
    pub(super) flushed: u64,
}

impl LinuxTap {
    /// A bus step (channel 13) or a supply change (14) at AP tick `ap`.
    pub(super) fn peripheral(&mut self, ap: u64, channel: u64, a: u64, b: u64) {
        if self.on {
            self.hold([ap, channel, a, b]);
        }
    }

    pub(super) fn hold(&mut self, event: [u64; 4]) {
        if self.held.len() < LINUX_TAP_HOLD {
            self.held.push(event);
        }
    }

    /// A UART0 byte: `rx` for what the guest received, else what it wrote.
    pub(super) fn uart0(&mut self, rx: bool, ap: u64, byte: u8) {
        if self.on {
            self.hold([ap, 10 + u64::from(rx), u64::from(byte), 0]);
        }
    }

    /// A scanner byte handed to the guest in the slice of AP time that
    /// starts at `start` and lasts `step`.
    pub(super) fn scanner(&mut self, start: u64, step: u64, byte: u8) {
        if !self.on {
            return;
        }
        if let Some((_, _, count, end)) = &mut self.burst {
            if *count < 255 && (*end == start || *end == start + step) {
                *count += 1;
                *end = start + step;
                return;
            }
        }
        self.close();
        self.burst = Some((start, byte, 1, start + step));
    }

    pub(super) fn close(&mut self) {
        if let Some((at, first, count, _)) = self.burst.take() {
            self.hold([at, 12, u64::from(first), count]);
        }
    }

    /// The batches to report, at most [`TAP_BATCH`] events each. `clock` is the
    /// link's `(AP tick, MCU tick)` pair of one instant, once the link is
    /// open: until then nothing can be put on the MCU's clock and everything
    /// waits. An AP instant is the MCU's `mcu + 3 (ap - ap_epoch)`; what
    /// happened before the MCU existed (Linux boots first) comes out as tick
    /// 0. `now` is the AP time; an open burst waits until a whole slice has
    /// passed without a byte, unless `force`. Without `force`, nothing is
    /// sent before a batch or the period is due.
    pub(super) fn batches(
        &mut self,
        clock: Option<(u64, u64)>,
        now: u64,
        force: bool,
    ) -> Vec<Vec<[u64; 4]>> {
        let Some((ap_epoch, mcu_epoch)) = clock.filter(|_| self.on) else {
            return Vec::new();
        };
        if self
            .burst
            .is_some_and(|(.., end)| force || now > end + 2 * QUANTUM)
        {
            self.close();
        }
        if !force
            && self.held.len() < TAP_BATCH
            && now.saturating_sub(self.flushed) < LINUX_TAP_PERIOD
        {
            return Vec::new();
        }
        self.flushed = self.flushed.max(now);
        let held = std::mem::take(&mut self.held);
        held.chunks(TAP_BATCH)
            .map(|chunk| {
                let on_mcu_clock = |&[ap, channel, a, b]: &[u64; 4]| {
                    let mcu = i128::from(mcu_epoch) + 3 * (i128::from(ap) - i128::from(ap_epoch));
                    let slot = &mut self.sent[channel as usize - 10];
                    *slot = (*slot).max(mcu.max(0) as u64);
                    [*slot, channel, a, b]
                };
                chunk.iter().map(on_mcu_clock).collect()
            })
            .collect()
    }
}
