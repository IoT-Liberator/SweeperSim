// SPDX-License-Identifier: MIT OR Apache-2.0
//! The serial ports: their registers, receive queues and interrupts.
use super::*;

impl DeviceIo {
    /// Interrupt-enable register as last written by the guest.
    pub fn ier(&self, port: usize) -> u32 {
        self.stored(UART_BASE + port as u32 * UART_STRIDE + 4)
    }

    pub(super) fn update_uart_irq(&mut self, port: usize, ier: u32) {
        let rx = ier & 1 != 0 && self.queues.get(port).is_some_and(|q| !q.is_empty());
        self.gic.line(UART_IRQ + port, rx || self.thre[port]);
    }

    pub(super) fn uart(addr: u32) -> Option<(usize, u32, u32)> {
        let off = addr.checked_sub(UART_BASE)?;
        let port = (off / UART_STRIDE) as usize;
        (port < UART_PORTS).then_some((port, addr & !(UART_STRIDE - 1), off % UART_STRIDE))
    }

    /// A read of a port's register, which may take a byte or acknowledge an
    /// interrupt.
    pub(super) fn uart_read(&mut self, addr: u32, port: usize, base: u32, off: u32) -> u32 {
        if matches!(off, 0 | 4) && self.stored(base + 12) & 0x80 != 0 {
            // Divisor latch, kept apart from the data and enable registers.
            return self.stored(addr + 0x200);
        }
        if self.queues.get(port).is_some_and(|queue| !queue.is_empty()) {
            match off {
                0 => {
                    let byte = self.queues[port].pop_front().unwrap_or(0);
                    if self.queues[port].is_empty() {
                        self.gic.line(UART_IRQ + port, self.thre[port]);
                    }
                    return byte.into();
                }
                0x14 => return 0x61,
                0x7c => return 14,
                0x84 => return self.queues[port].len().min(32) as u32,
                8 if self.stored(base + 4) & 1 != 0 => return 0xc4,
                _ => {}
            }
        }
        match off {
            8 => {
                // RX is higher priority. Only a read identifying THRE
                // acknowledges the transmit interrupt.
                self.gic.line(UART_IRQ + port, false);
                if std::mem::take(&mut self.thre[port]) {
                    0xc2
                } else {
                    0xc1
                }
            }
            0x14 => 0x60,
            0x7c => 6,
            _ => self.stored(addr),
        }
    }

    /// A write that is not to the divisor latch; the port if it sent a byte.
    pub(super) fn uart_store(
        &mut self,
        port: usize,
        base: u32,
        off: u32,
        value: u32,
    ) -> Option<usize> {
        if !matches!(off, 0 | 4) {
            return None;
        }
        let mut sent = None;
        if off == 0 {
            self.uart_tx[port] += 1;
            sent = Some(port);
        }
        let prev = self.stored(base + 4);
        let ier = if off == 4 { value } else { prev };
        if ier & 2 == 0 {
            self.thre[port] = false;
        } else if off == 0 || prev & 2 == 0 {
            self.thre[port] = true;
        }
        self.update_uart_irq(port, ier);
        sent
    }
}
