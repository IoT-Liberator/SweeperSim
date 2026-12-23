// SPDX-License-Identifier: MIT OR Apache-2.0
//! SPI master as `drivers/spi/spi-rockchip.c` uses it, by PIO or DMA: 64-word
//! FIFOs, full duplex and receive-only transfers, the receive threshold
//! interrupt. Words move at once; the baud divisor is only stored.

use std::collections::VecDeque;

/// A device behind one chip select.
pub trait SpiDevice: Send {
    /// The controller's own select line. A board that selects by GPIO watches
    /// that pad instead.
    fn select(&mut self, selected: bool);
    /// One word each way, 4, 8 or 16 bits as the controller is set.
    fn transfer(&mut self, word: u16, now: u64) -> u16;
}

const CONTROL0: u32 = 0x00;
const CONTROL1: u32 = 0x04;
const ENABLE: u32 = 0x08;
const SELECT: u32 = 0x0c;
const DIVISOR: u32 = 0x10;
const TX_THRESHOLD: u32 = 0x14;
const RX_THRESHOLD: u32 = 0x18;
const TX_LEVEL: u32 = 0x1c;
const RX_LEVEL: u32 = 0x20;
const STATUS: u32 = 0x24;
const INTERRUPT_MASK: u32 = 0x2c;
const INTERRUPT_STATUS: u32 = 0x30;
const RAW_STATUS: u32 = 0x34;
const DMA_CONTROL: u32 = 0x3c;
const TX_DMA_LEVEL: u32 = 0x40;
const RX_DMA_LEVEL: u32 = 0x44;
const VERSION: u32 = 0x48;
const TX_DATA: u32 = 0x400;
const RX_DATA: u32 = 0x800;

const FIFO: usize = 64;
const TRANSMIT_ONLY: u32 = 1;
const RECEIVE_ONLY: u32 = 2;
const TX_EMPTY: u32 = 1;
const RX_FULL: u32 = 1 << 4;

#[derive(Default)]
pub struct Spi {
    devices: [Option<Box<dyn SpiDevice>>; 2],
    control0: u32,
    control1: u32,
    enabled: bool,
    select: u32,
    divisor: u32,
    tx_threshold: u32,
    rx_threshold: u32,
    mask: u32,
    dma_control: u32,
    dma_levels: [u32; 2],
    tx: VecDeque<u16>,
    rx: VecDeque<u16>,
    /// Words a receive-only transfer has still to clock in.
    to_receive: u32,
}

impl Spi {
    pub fn attach(&mut self, select: usize, device: Box<dyn SpiDevice>) {
        self.devices[select] = Some(device);
    }

    /// Back to power-on, the devices still wired.
    pub fn reset(&mut self) {
        self.write(SELECT, 0, 0);
        *self = Self {
            devices: std::mem::take(&mut self.devices),
            ..Self::default()
        };
    }

    fn raw(&self) -> u32 {
        let full = self.rx.len() > self.rx_threshold as usize;
        (TX_EMPTY * u32::from(self.tx.is_empty())) | (RX_FULL * u32::from(full))
    }

    pub fn irq(&self) -> bool {
        self.raw() & self.mask != 0
    }

    fn pump(&mut self, now: u64) {
        if !self.enabled || self.select == 0 {
            return;
        }
        let width = match self.control0 & 3 {
            0 => 0x000f,
            1 => 0x00ff,
            _ => 0xffff,
        };
        let device = &mut self.devices[usize::from(self.select & 1 == 0)];
        // Nothing is kept of what comes in while only transmitting.
        let keep = self.control0 >> 18 & 3 != TRANSMIT_ONLY;
        while !keep || self.rx.len() < FIFO {
            let word = if let Some(word) = self.tx.pop_front() {
                word
            } else if self.to_receive > 0 {
                self.to_receive -= 1;
                0
            } else {
                break;
            };
            // An open line reads ones.
            let got = device
                .as_mut()
                .map_or(0xffff, |d| d.transfer(word & width, now));
            if keep {
                self.rx.push_back(got & width);
            }
        }
    }

    /// Whether the DMA request of one direction is up for a burst of `bytes`.
    pub fn request(&self, receive: bool, bytes: usize) -> bool {
        // Frames of one or two bytes, CTRLR0 bits 1:0.
        let words = bytes.div_ceil(1 + usize::from(self.control0 & 3 == 2));
        if receive {
            self.dma_control & 1 != 0 && self.rx.len() >= words
        } else {
            self.dma_control & 2 != 0 && self.enabled && self.tx.len() + words <= FIFO
        }
    }

    pub fn read(&mut self, offset: u32, now: u64) -> u32 {
        match offset {
            CONTROL0 => self.control0,
            CONTROL1 => self.control1,
            ENABLE => u32::from(self.enabled),
            SELECT => self.select,
            DIVISOR => self.divisor,
            TX_THRESHOLD => self.tx_threshold,
            RX_THRESHOLD => self.rx_threshold,
            TX_LEVEL => self.tx.len() as u32,
            RX_LEVEL => self.rx.len() as u32,
            // Never busy.
            STATUS => {
                u32::from(self.tx.len() >= FIFO) << 1
                    | u32::from(self.tx.is_empty()) << 2
                    | u32::from(self.rx.is_empty()) << 3
                    | u32::from(self.rx.len() >= FIFO) << 4
            }
            INTERRUPT_MASK => self.mask,
            INTERRUPT_STATUS => self.raw() & self.mask,
            RAW_STATUS => self.raw(),
            VERSION => 0x0011_0002,
            DMA_CONTROL => self.dma_control,
            TX_DMA_LEVEL => self.dma_levels[0],
            RX_DMA_LEVEL => self.dma_levels[1],
            RX_DATA => {
                let word = self.rx.pop_front().unwrap_or(0);
                self.pump(now);
                u32::from(word)
            }
            _ => 0,
        }
    }

    pub fn write(&mut self, offset: u32, value: u32, now: u64) {
        match offset {
            CONTROL0 => self.control0 = value,
            CONTROL1 => self.control1 = value,
            ENABLE => {
                let enable = value & 1 != 0;
                if enable && !self.enabled {
                    let receive_only = self.control0 >> 18 & 3 == RECEIVE_ONLY;
                    self.to_receive = if receive_only {
                        (self.control1 & 0xffff) + 1
                    } else {
                        0
                    };
                } else if !enable {
                    self.tx.clear();
                    self.rx.clear();
                    self.to_receive = 0;
                }
                self.enabled = enable;
            }
            SELECT => {
                let changed = self.select ^ value & 3;
                self.select = value & 3;
                for (n, device) in self.devices.iter_mut().enumerate() {
                    if let Some(device) = device.as_mut().filter(|_| changed >> n & 1 != 0) {
                        device.select(value >> n & 1 != 0);
                    }
                }
            }
            DIVISOR => self.divisor = value,
            // The driver finds the depth by what reads back.
            TX_THRESHOLD if value < FIFO as u32 => self.tx_threshold = value,
            RX_THRESHOLD if value < FIFO as u32 => self.rx_threshold = value,
            INTERRUPT_MASK => self.mask = value,
            DMA_CONTROL => self.dma_control = value,
            TX_DMA_LEVEL => self.dma_levels[0] = value,
            RX_DMA_LEVEL => self.dma_levels[1] = value,
            TX_DATA if self.tx.len() < FIFO => self.tx.push_back(value as u16),
            _ => {}
        }
        self.pump(now);
    }
}
