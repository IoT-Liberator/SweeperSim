// SPDX-License-Identifier: Apache-2.0
//! Optional bench terminal on the service console's serial port, separate from
//! the application processor's cable.
use crate::s50_wiring::pinout::Serial;
use s50_stm32::Mcu;
use std::collections::VecDeque;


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
    pub(crate) fn enqueue(&mut self, m: &Mcu, port: Serial, now: u64, bytes: Vec<u8>) -> Result<(), String> {
        let brr = m.periph_peek(port.base + 8).unwrap_or_default();
        let (_, hclk, pclk1, pclk2) = m.sys().p.rcc_clocks();
        let pclk = if port.number == 1 { pclk2 } else { pclk1 };
        if brr == 0 || pclk == 0 {
            return Err(format!("USART{} has no programmed baud rate", port.number));
        }
        let frame = (10 * u64::from(brr) * u64::from(hclk)).div_ceil(u64::from(pclk));
        let mut at = self.wire.back().map_or(now, |p| now.max(p.0));
        if bytes.len() as u64 > (u64::MAX - at) / frame {
            return Err(format!("USART{} tick count overflow", port.number));
        }
        self.wire.extend(bytes.into_iter().map(|b| {
            at += frame;
            (at, b)
        }));
        Ok(())
    }

    pub(crate) fn inject(&mut self, m: &mut Mcu, port: Serial, now: u64) -> Result<(), String> {
        while self.deadline().is_some_and(|at| at <= now) {
            let (_, byte) = self.wire.pop_front().unwrap();
            // The MCU keeps APB running in ordinary sleep, not in STOP.
            let enabled = m.pwr_mode() < 2
                && port.clocked(m)
                && m.periph_peek(port.base + 12).unwrap_or_default() & 0x2004 == 0x2004;
            if !enabled {
                self.inactive += 1;
            } else if !m.uart_rx_byte(port.base, byte) {
                return Err(format!("USART{} RX unavailable", port.number));
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
