// SPDX-License-Identifier: Apache-2.0
//! Optional USART1 bench terminal, separate from the USART2 AP cable.
use s50_stm32::Mcu;
use std::collections::VecDeque;

const USART1: u32 = 0x4001_3800;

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
    pub(crate) fn enqueue(&mut self, m: &Mcu, now: u64, bytes: Vec<u8>) -> Result<(), String> {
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

    pub(crate) fn inject(&mut self, m: &mut Mcu, now: u64) -> Result<(), String> {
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
mod tests;
