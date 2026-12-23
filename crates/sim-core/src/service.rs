// SPDX-License-Identifier: Apache-2.0
//! Optional USART1 bench terminal, separate from the USART2 AP cable.
use s50_stm32::Mcu;
use std::collections::VecDeque;

const USART1: u32 = 0x4001_3800;

#[derive(Default)]
pub(super) struct Terminal {
    wire: VecDeque<(u64, u8)>,
    pub(crate) inactive: u64,
}

impl Terminal {
    pub(super) fn deadline(&self) -> Option<u64> {
        self.wire.front().map(|p| p.0)
    }

    // Sample the configured terminal rate at submission. A byte is
    // received after a full 8N1 frame, even when appended to a busy wire.
    pub(super) fn enqueue(&mut self, m: &Mcu, now: u64, bytes: Vec<u8>) -> Result<(), String> {
        let brr = m.periph_peek(USART1 + 8).unwrap_or_default();
        let (_, hclk, _, pclk2) = m.sys().p.rcc_clocks();
        if brr == 0 || pclk2 == 0 {
            return Err("USART1 has no programmed baud rate".into());
        }
        let frame = (10 * u64::from(brr) * u64::from(hclk)).div_ceil(u64::from(pclk2));
        let mut at = self.wire.back().map_or(now, |p| now.max(p.0));
        if bytes.len() as u64 > (u64::MAX - at) / frame {
            return Err("USART1 tick count overflow".into());
        }
        self.wire.extend(bytes.into_iter().map(|b| {
            at += frame;
            (at, b)
        }));
        Ok(())
    }

    pub(super) fn inject(&mut self, m: &mut Mcu, now: u64) -> Result<(), String> {
        while self.deadline().is_some_and(|at| at <= now) {
            let (_, byte) = self.wire.pop_front().unwrap();
            // The MCU keeps APB running in ordinary sleep, not in STOP.
            let enabled = m.pwr_mode() < 2
                && m.periph_peek(0x4002_1018).unwrap_or_default() & (1 << 14) != 0
                && m.periph_peek(USART1 + 12).unwrap_or_default() & 0x2004 == 0x2004;
            if !enabled {
                self.inactive += 1;
            } else if !m.uart_rx_byte(USART1, byte) {
                return Err("USART1 RX unavailable".into());
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Bench, Options, CHAR_TICKS, USART2};

    fn setup() -> (Bench, Options) {
        let mut bench = Bench::default();
        let m = &mut bench.mcu;
        m.init();
        m.periph_write(0x4002_1018, 4, 1 << 14);
        m.periph_write(0x4002_101c, 4, 1 << 17);
        for port in [USART1, USART2] {
            m.periph_write(port + 12, 4, 0x2004);
        }
        let opts = Options {
            external: true,
            image: Default::default(),
            ram_kib: 64,
            end: 0,
            imu: false,
            trace: false,
            trace_duty: false,
            live: true,
        };
        (bench, opts)
    }

    #[test]
    fn command_silence_and_separate_receive_deadlines() {
        let (mut b, opts) = setup();
        let tick = 72_000;
        assert_eq!(b.deadline(tick), tick);
        b.ticks = tick;
        b.inject(&opts).unwrap();
        assert_eq!(b.rx_count, 0);
        assert!(b.events.is_empty());
        for port in [USART1, USART2] {
            assert_eq!(b.mcu.uart_rx_pending(port), 0);
        }
        assert!(b.service.enqueue(&b.mcu, tick, vec![1]).is_err());
        b.mcu.periph_write(USART1 + 8, 4, 78);
        b.service.enqueue(&b.mcu, tick, vec![11]).unwrap();
        b.service.enqueue(&b.mcu, tick, vec![22]).unwrap();
        b.enqueue(tick, [33, 44]);
        b.inject(&opts).unwrap();
        assert_eq!(b.mcu.periph_read(USART2 + 4, 4), 33);
        assert_eq!(b.deadline(u64::MAX), tick + CHAR_TICKS);
        b.ticks += CHAR_TICKS;
        b.inject(&opts).unwrap();
        assert_eq!(b.mcu.periph_read(USART2 + 4, 4), 44);
        assert_eq!(b.mcu.uart_rx_pending(USART1), 0);
        for (elapsed, byte) in [(780, 11), (1560, 22)] {
            assert_eq!(b.deadline(u64::MAX), tick + elapsed);
            b.ticks = tick + elapsed;
            b.inject(&opts).unwrap();
            assert_eq!(b.mcu.periph_read(USART1 + 4, 4), byte);
        }
        assert_eq!(b.rx_count, 2);
        assert_eq!(b.events, [[tick, 3, 33, 0], [tick + CHAR_TICKS, 3, 44, 0]]);
    }

    #[test]
    fn command_divisor_and_disabled_receivers_do_not_replay_stale_bytes() {
        let (mut b, opts) = setup();
        b.mcu.periph_write(0x4002_1004, 4, 4 << 11); // APB2 prescaler /2
        b.mcu.periph_write(USART1 + 8, 4, 625);
        b.service.enqueue(&b.mcu, 0, vec![1]).unwrap();
        assert_eq!(b.service.deadline(), Some(12_500));
        b.enqueue(12_500, [2]);
        b.ticks = 12_500;
        for port in [USART1, USART2] {
            b.mcu.periph_write(port + 12, 4, 0);
        }
        b.inject(&opts).unwrap();
        assert_eq!((b.service.inactive, b.rx_inactive), (1, 1));
        for port in [USART1, USART2] {
            b.mcu.periph_write(port + 12, 4, 0x2004);
            assert_eq!(b.mcu.uart_rx_pending(port), 0);
        }
        assert_eq!(b.service.deadline(), None);
        assert_eq!(b.next_rx, None);
    }

    #[test]
    fn stopped_usarts_cannot_replay_bytes_from_the_sleep_interval() {
        let (mut b, opts) = setup();
        b.mcu.periph_write(USART1 + 8, 4, 78);
        // Keep one byte already received, then send through STOP and wake.
        b.service.enqueue(&b.mcu, 0, vec![1, 2, 3]).unwrap();
        b.enqueue(CHAR_TICKS, [4, 5, 6]);
        for (i, (sleeping, deep)) in [(false, true), (true, true), (true, false)]
            .into_iter().enumerate()
        {
            b.mcu.periph_write(0xe000_ed10, 4, if deep { 4 } else { 0 });
            b.mcu.sys().cpu_sleeping.set(sleeping);
            // The service and AP cables have different baud rates.
            let until = (i as u64 + 1) * 780;
            while b.ticks < until {
                b.ticks = b.deadline(until);
                b.inject(&opts).unwrap();
            }
        }
        assert_eq!((b.service.inactive, b.rx_inactive), (1, 1));
        assert_eq!(b.rx_count, 3);
        assert_eq!((b.next_rx, b.service.deadline()), (None, None));
        for (port, first, last) in [(USART1, 1, 3), (USART2, 4, 6)] {
            assert_eq!(b.mcu.uart_rx_pending(port), 2);
            assert_eq!(b.mcu.periph_read(port + 4, 4), first);
            assert_eq!(b.mcu.periph_read(port + 4, 4), last);
        }
    }

    #[test]
    fn both_receive_buffers_hold_sixteen_then_overrun_without_host_retries() {
        let (mut b, opts) = setup();
        b.mcu.periph_write(USART1 + 8, 4, 78);
        b.service.enqueue(&b.mcu, 0, (0..17).collect()).unwrap();
        b.enqueue(0, 0..17);
        while b.next_rx.is_some() || b.service.deadline().is_some() {
            b.ticks = b.deadline(u64::MAX);
            b.inject(&opts).unwrap();
        }
        assert_eq!(b.rx_count, 17);
        for port in [USART1, USART2] {
            assert_eq!(b.mcu.uart_rx_pending(port), 16);
            assert_eq!(b.mcu.periph_peek(port).unwrap() & 0x28, 0x28);
            assert_eq!(b.mcu.periph_read(port + 4, 4), 0);
            assert_eq!(b.mcu.periph_read(port, 4) & 8, 8);
            for byte in 1..16 {
                assert_eq!(b.mcu.periph_read(port + 4, 4), byte);
            }
            assert_eq!(b.mcu.periph_peek(port).unwrap() & 0x28, 0);
            assert_eq!(b.mcu.uart_rx_pending(port), 0);
        }
    }
}
