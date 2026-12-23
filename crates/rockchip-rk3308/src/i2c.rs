// SPDX-License-Identifier: MIT OR Apache-2.0
//! The RK3x I2C master as `drivers/i2c/busses/i2c-rk3x.c` drives it: a START,
//! then up to 32 bytes per chunk sent or received, then a STOP, each ending in
//! a pending bit after the time the bits take on the wire. The bus is not
//! clocked bit by bit and nothing stretches it.

use std::collections::BTreeMap;

/// A device on a bus. A repeated start is a second `start` without a `stop`.
pub trait I2cDevice: Send {
    fn start(&mut self, read: bool);
    /// `false`: not acknowledged.
    fn write(&mut self, byte: u8, now: u64) -> bool;
    fn read(&mut self, now: u64) -> u8;
    fn stop(&mut self);
}

const CONTROL: u32 = 0x00;
const DIVISOR: u32 = 0x04;
const RX_ADDRESS: u32 = 0x08;
const RX_REGISTER: u32 = 0x0c;
const TX_COUNT: u32 = 0x10;
const RX_COUNT: u32 = 0x14;
const INTERRUPT_ENABLE: u32 = 0x18;
const PENDING: u32 = 0x1c;
const FINISHED: u32 = 0x20;
const TX_DATA: u32 = 0x100;
const RX_DATA: u32 = 0x200;

const ENABLE: u32 = 1;
const START: u32 = 1 << 3;
const STOP: u32 = 1 << 4;
/// Address and register from their own registers, then a read.
const MODE_REGISTER_TX: u32 = 1;

const SENT: u32 = 1 << 2;
const RECEIVED: u32 = 1 << 3;
const STARTED: u32 = 1 << 4;
const STOPPED: u32 = 1 << 5;
const NOT_ACKNOWLEDGED: u32 = 1 << 6;

#[derive(Clone, Copy)]
enum Step {
    Start,
    Send(u32),
    Receive(u32),
    Stop,
}

#[derive(Default)]
pub struct I2c {
    devices: BTreeMap<u8, Box<dyn I2cDevice>>,
    /// The device the current transfer addressed.
    selected: Option<u8>,
    addressed: bool,
    control: u32,
    divisor: u32,
    rx_address: u32,
    rx_register: u32,
    tx_count: u32,
    rx_count: u32,
    enabled: u32,
    pending: u32,
    finished: u32,
    tx: [u8; 32],
    rx: [u8; 32],
    due: Option<(u64, Step)>,
}

impl I2c {
    pub fn attach(&mut self, address: u8, device: Box<dyn I2cDevice>) {
        self.devices.insert(address, device);
    }

    /// Back to power-on, the devices still wired.
    pub fn reset(&mut self) {
        if let Some(device) = self.device() {
            device.stop();
        }
        *self = Self {
            devices: std::mem::take(&mut self.devices),
            ..Self::default()
        };
    }

    pub fn due(&self) -> Option<u64> {
        self.due.map(|(at, _)| at)
    }

    pub fn irq(&self) -> bool {
        self.pending & self.enabled != 0
    }

    fn device(&mut self) -> Option<&mut Box<dyn I2cDevice>> {
        self.devices.get_mut(&self.selected?)
    }

    /// Send the address byte: `false` if nobody answers.
    fn address(&mut self, byte: u8) -> bool {
        self.addressed = true;
        self.selected = Some(byte >> 1).filter(|a| self.devices.contains_key(a));
        match self.device() {
            Some(device) => {
                device.start(byte & 1 != 0);
                true
            }
            None => false,
        }
    }

    fn send(&mut self, count: u32, now: u64) -> bool {
        for i in 0..count as usize {
            let byte = self.tx[i];
            let acknowledged = if self.addressed {
                self.device().is_some_and(|d| d.write(byte, now))
            } else {
                self.address(byte)
            };
            if !acknowledged {
                return false;
            }
            self.finished += 1;
        }
        true
    }

    fn receive(&mut self, count: u32, now: u64) -> bool {
        if self.control >> 1 & 3 == MODE_REGISTER_TX && !self.addressed {
            // A valid bit per byte sits above the three bytes.
            let address = self.rx_address as u8;
            let registers: Vec<u8> = (0..3)
                .filter(|i| self.rx_register & 1 << (24 + i) != 0)
                .map(|i| (self.rx_register >> (8 * i)) as u8)
                .collect();
            if !registers.is_empty() {
                if !self.address(address & !1) {
                    return false;
                }
                for register in registers {
                    if !self.device().is_some_and(|d| d.write(register, now)) {
                        return false;
                    }
                }
            }
            if !self.address(address | 1) {
                return false;
            }
        }
        for i in 0..count as usize {
            let Some(device) = self.device() else {
                return false;
            };
            self.rx[i] = device.read(now);
            self.finished += 1;
        }
        true
    }

    pub fn advance(&mut self, now: u64) {
        let Some((at, step)) = self.due.filter(|&(at, _)| at <= now) else {
            return;
        };
        self.due = None;
        self.pending |= match step {
            Step::Start => STARTED,
            Step::Send(n) if self.send(n, at) => SENT,
            Step::Receive(n) if self.receive(n, at) => RECEIVED,
            Step::Send(_) | Step::Receive(_) => NOT_ACKNOWLEDGED,
            Step::Stop => {
                if let Some(device) = self.device() {
                    device.stop();
                }
                self.selected = None;
                STOPPED
            }
        };
    }

    fn schedule(&mut self, step: Step, bytes: u32, now: u64, clock_hz: u64) {
        if self.control & ENABLE == 0 {
            return;
        }
        // SCL is the clock divided by 8 * (low + 1 + high + 1).
        let cycles = 8 * u64::from((self.divisor & 0xffff) + (self.divisor >> 16) + 2);
        let bit_ns = (cycles * 1_000_000_000).div_ceil(clock_hz.max(1));
        let bits = 1 + 9 * u64::from(bytes);
        self.due = Some((now + bits * bit_ns, step));
    }

    pub fn read(&self, offset: u32) -> u32 {
        let word = |bytes: &[u8; 32], at: u32| {
            let at = (at as usize) & 0x1c;
            u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
        };
        match offset {
            CONTROL => self.control,
            DIVISOR => self.divisor,
            RX_ADDRESS => self.rx_address,
            RX_REGISTER => self.rx_register,
            TX_COUNT => self.tx_count,
            RX_COUNT => self.rx_count,
            INTERRUPT_ENABLE => self.enabled,
            PENDING => self.pending,
            FINISHED => self.finished,
            _ if (TX_DATA..TX_DATA + 32).contains(&offset) => word(&self.tx, offset),
            _ if (RX_DATA..RX_DATA + 32).contains(&offset) => word(&self.rx, offset),
            _ => 0,
        }
    }

    pub fn write(&mut self, offset: u32, value: u32, now: u64, clock_hz: u64) {
        match offset {
            CONTROL => {
                let raised = value & !self.control;
                self.control = value;
                if value & ENABLE == 0 {
                    // Between two messages the driver switches the controller
                    // off; the device sees a repeated start.
                    self.due = None;
                } else if raised & START != 0 {
                    self.addressed = false;
                    self.finished = 0;
                    self.schedule(Step::Start, 0, now, clock_hz);
                } else if raised & STOP != 0 {
                    self.schedule(Step::Stop, 0, now, clock_hz);
                }
            }
            DIVISOR => self.divisor = value,
            RX_ADDRESS => self.rx_address = value,
            RX_REGISTER => self.rx_register = value,
            TX_COUNT => {
                self.tx_count = value.min(32);
                self.schedule(Step::Send(self.tx_count), self.tx_count, now, clock_hz);
            }
            RX_COUNT => {
                self.rx_count = value.min(32);
                self.schedule(Step::Receive(self.rx_count), self.rx_count, now, clock_hz);
            }
            INTERRUPT_ENABLE => self.enabled = value,
            PENDING => self.pending &= !value,
            _ if (TX_DATA..TX_DATA + 32).contains(&offset) => {
                let at = (offset - TX_DATA) as usize & 0x1c;
                self.tx[at..at + 4].copy_from_slice(&value.to_le_bytes());
            }
            _ => {}
        }
    }
}
