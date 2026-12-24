// SPDX-License-Identifier: MIT OR Apache-2.0
//! DesignWare APB UART, a 16550 with registers four bytes apart, as
//! `drivers/tty/serial/8250/8250_dw.c` and `8250_dwlib.c` probe it. Bytes move
//! at once: the divisor is stored, no baud rate is simulated, the receive
//! queue does not overflow.

use std::collections::VecDeque;

const INT_RX: u32 = 1;
const INT_TX_EMPTY: u32 = 2;
const DIVISOR_ACCESS: u32 = 0x80;
const LOOPBACK: u32 = 0x10;
/// Component parameters: 32-bit bus, a 64-byte FIFO.
const CPR: u32 = 2 | (64 / 16) << 16;

#[derive(Default)]
pub struct Uart {
    rx: VecDeque<u8>,
    pub tx: Vec<(u64, u8)>,
    divisor: [u32; 2],
    ier: u32,
    fifo: bool,
    /// Bytes from which on received data is announced; below it, a character
    /// timeout is, at once.
    trigger: usize,
    lcr: u32,
    mcr: u32,
    scratch: u32,
    /// The transmitter emptied and nothing has acknowledged it.
    tx_empty: bool,
}

impl Uart {
    pub fn receive(&mut self, bytes: &[u8]) {
        self.rx.extend(bytes);
    }

    pub fn waiting(&self) -> usize {
        self.rx.len()
    }

    /// Whether the receive request for a DMA burst of `bytes` is up: the burst
    /// is there and, with FIFOs, the trigger level is reached. What stays below
    /// it is announced by the character timeout.
    pub fn burst(&self, bytes: usize) -> bool {
        let trigger = if self.fifo { self.trigger } else { 0 };
        self.rx.len() >= bytes.max(trigger)
    }

    /// Back to power-on. What was sent is already on the wire.
    pub fn reset(&mut self) {
        *self = Self {
            tx: std::mem::take(&mut self.tx),
            ..Self::default()
        };
    }

    pub fn listening(&self) -> bool {
        self.ier & INT_RX != 0
    }

    /// The interrupt identification: the highest pending cause, 1 for none.
    fn cause(&self) -> u32 {
        if self.ier & INT_RX != 0 && !self.rx.is_empty() {
            if self.fifo && self.rx.len() < self.trigger {
                0x0c
            } else {
                0x04
            }
        } else if self.ier & INT_TX_EMPTY != 0 && self.tx_empty {
            0x02
        } else {
            0x01
        }
    }

    pub fn irq(&self) -> bool {
        self.cause() != 0x01
    }

    pub fn read(&mut self, offset: u32) -> u32 {
        let divisor = self.lcr & DIVISOR_ACCESS != 0;
        match offset {
            0x00 if divisor => self.divisor[0],
            0x00 => u32::from(self.rx.pop_front().unwrap_or(0)),
            0x04 if divisor => self.divisor[1],
            0x04 => self.ier,
            0x08 => {
                let cause = self.cause();
                if cause == 0x02 {
                    self.tx_empty = false;
                }
                cause | if self.fifo { 0xc0 } else { 0 }
            }
            0x0c => self.lcr,
            0x10 => self.mcr,
            // Line status: the transmitter is always empty.
            0x14 => 0x60 | u32::from(!self.rx.is_empty()),
            // Modem status: in loopback the control lines, else a peer ready.
            0x18 if self.mcr & LOOPBACK != 0 => {
                (self.mcr & 2) << 3 | (self.mcr & 1) << 5 | (self.mcr & 0xc) << 4
            }
            0x18 => 0xb0,
            0x1c => self.scratch,
            // UART status: never busy; transmit FIFO empty, receive not.
            0x7c => 0x06 | u32::from(!self.rx.is_empty()) << 3,
            0x84 => self.rx.len() as u32,
            0xf4 => CPR,
            // Component version "310*".
            0xf8 => 0x3331_302a,
            _ => 0,
        }
    }

    pub fn write(&mut self, offset: u32, value: u32, now: u64) {
        let divisor = self.lcr & DIVISOR_ACCESS != 0;
        match offset {
            0x00 if divisor => self.divisor[0] = value & 0xff,
            0x00 => {
                if self.mcr & LOOPBACK != 0 {
                    self.rx.push_back(value as u8);
                } else {
                    self.tx.push((now, value as u8));
                }
                self.tx_empty = true;
            }
            0x04 if divisor => self.divisor[1] = value & 0xff,
            0x04 => {
                // Enabling the transmit interrupt on an empty transmitter
                // raises it.
                if value & !self.ier & INT_TX_EMPTY != 0 {
                    self.tx_empty = true;
                }
                self.ier = value & 0x0f;
            }
            0x08 => {
                self.fifo = value & 1 != 0;
                // One byte, a quarter, a half, or all but two of 64.
                self.trigger = [1, 16, 32, 62][(value >> 6 & 3) as usize];
                if value & 2 != 0 {
                    self.rx.clear();
                }
            }
            0x0c => self.lcr = value & 0xff,
            0x10 => self.mcr = value,
            0x1c => self.scratch = value & 0xff,
            _ => {}
        }
    }
}
