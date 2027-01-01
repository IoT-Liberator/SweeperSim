// SPDX-License-Identifier: MIT OR Apache-2.0
//! The machine's UART, a PL011: its one device besides the interrupt
//! controller. Bytes move at once: there is no baud rate.

use std::collections::VecDeque;

const RX: u32 = 1 << 4;
const TX: u32 = 1 << 5;
const RX_TIMEOUT: u32 = 1 << 6;

#[derive(Default)]
pub struct Pl011 {
    pub rx: VecDeque<u8>,
    /// Transmitted bytes with the guest counter at the write.
    pub tx: Vec<(u64, u8)>,
    ibrd: u32,
    fbrd: u32,
    lcr: u32,
    cr: u32,
    ifls: u32,
    imsc: u32,
    /// Latched: set by a transmission, cleared through ICR.
    tx_raw: bool,
}

impl Pl011 {
    fn raw(&self) -> u32 {
        let rx = if self.rx.is_empty() {
            0
        } else {
            RX | RX_TIMEOUT
        };
        rx | if self.tx_raw { TX } else { 0 }
    }

    /// The guest asked for receive interrupts: what is typed now reaches it,
    /// not a driver that drains the FIFO while it starts.
    pub fn listening(&self) -> bool {
        self.imsc & (RX | RX_TIMEOUT) != 0
    }

    pub fn irq(&self) -> bool {
        self.raw() & self.imsc != 0
    }

    pub fn read(&mut self, offset: u64) -> u64 {
        u64::from(match offset {
            0x00 => u32::from(self.rx.pop_front().unwrap_or(0)),
            // TXFE, and RXFE when there is nothing to read.
            0x18 => 0x80 | if self.rx.is_empty() { 0x10 } else { 0 },
            0x24 => self.ibrd,
            0x28 => self.fbrd,
            0x2c => self.lcr,
            0x30 => self.cr,
            0x34 => self.ifls,
            0x38 => self.imsc,
            0x3c => self.raw(),
            0x40 => self.raw() & self.imsc,
            // PeriphID and PrimeCell ID, which the AMBA bus matches on.
            0xfe0 => 0x11,
            0xfe4 => 0x10,
            0xfe8 => 0x14,
            0xff0 => 0x0d,
            0xff4 => 0xf0,
            0xff8 => 0x05,
            0xffc => 0xb1,
            _ => 0,
        })
    }

    pub fn write(&mut self, offset: u64, value: u64, now: u64) {
        let value = value as u32;
        match offset {
            0x00 => {
                self.tx.push((now, value as u8));
                self.tx_raw = true;
            }
            0x24 => self.ibrd = value,
            0x28 => self.fbrd = value,
            0x2c => self.lcr = value,
            0x30 => self.cr = value,
            0x34 => self.ifls = value,
            0x38 => self.imsc = value,
            0x44 => {
                if value & TX != 0 {
                    self.tx_raw = false;
                }
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interrupts_follow_the_mask() {
        let mut uart = Pl011::default();
        uart.write(0x00, u64::from(b'a'), 7);
        assert!(!uart.irq());
        uart.write(0x38, u64::from(TX), 8);
        assert!(uart.irq());
        uart.write(0x44, u64::from(TX), 9);
        assert!(!uart.irq());
        uart.rx.push_back(b'x');
        uart.write(0x38, u64::from(RX), 10);
        assert!(uart.irq() && uart.read(0x18) & 0x10 == 0);
        assert_eq!(uart.read(0x00), u64::from(b'x'));
        assert!(!uart.irq() && uart.read(0x18) & 0x10 != 0);
        assert_eq!(uart.tx, [(7, b'a')]);
    }
}
