// SPDX-License-Identifier: MIT OR Apache-2.0
//! sun8i TWI master. The A23/A33 register layout and statuses are shared
//! with the sun6i variant in Linux drivers/i2c/busses/i2c-mv64xxx.c.
//! Complete one serial step per interrupt-flag acknowledgement. SCL edges
//! are not simulated. The guest owns retries, delays and transfer timeouts.

use std::collections::BTreeMap;

pub trait Target {
    fn start(&mut self, read: bool);
    fn write(&mut self, byte: u8, tick: u64) -> bool;
    fn read(&mut self, tick: u64) -> u8;
    fn stop(&mut self);
}

impl Target for sweepersim_parts::Qmc {
    fn start(&mut self, read: bool) {
        self.start(read)
    }
    fn write(&mut self, byte: u8, tick: u64) -> bool {
        self.write(byte, tick);
        true
    }
    fn read(&mut self, tick: u64) -> u8 {
        self.read(tick)
    }
    fn stop(&mut self) {
        self.stop()
    }
}

const IE: u32 = 0x80;
const BUS: u32 = 0x40;
const START: u32 = 0x20;
const STOP: u32 = 0x10;
const IF: u32 = 8; // write one to clear
const ACK: u32 = 4;
const IDLE: u8 = 0xf8;

pub struct Twi<T> {
    targets: BTreeMap<u8, (T, bool)>,
    selected: Option<u8>,
    ctl: u32,
    data: u8,
    status: u8,
    own_addr: u32,
    extended: u32,
    clock: u32,
    feature: u32,
    lines: u32,
}

impl<T> Default for Twi<T> {
    fn default() -> Self {
        Self {
            targets: BTreeMap::new(),
            selected: None,
            ctl: 0,
            data: 0,
            status: IDLE,
            own_addr: 0,
            extended: 0,
            clock: 0,
            feature: 0,
            lines: 0x0a,
        }
    }
}

impl<T: Target> Twi<T> {
    pub fn attach(&mut self, address: u8, device: T, powered: bool) {
        self.targets.insert(address, (device, powered));
    }

    pub fn target(&mut self, address: u8) -> Option<&mut T> {
        self.targets.get_mut(&address).map(|p| &mut p.0)
    }

    pub fn set_power(&mut self, address: u8, powered: bool) {
        if let Some((_, on)) = self.targets.get_mut(&address) {
            *on = powered;
        }
    }

    fn active(&mut self) -> Option<&mut T> {
        let (device, powered) = self.targets.get_mut(&self.selected?)?;
        powered.then_some(device)
    }

    pub(crate) fn receiver(&mut self) -> Option<(u8, &mut T)> {
        match self.status {
            0x50 | 0x58 => Some((self.selected?, self.active()?)),
            _ => None,
        }
    }

    pub fn irq(&self) -> bool {
        self.ctl & (BUS | IE | IF) == BUS | IE | IF
    }

    pub fn read(&self, off: u32) -> u32 {
        match off {
            0 => self.own_addr,
            4 => self.extended,
            8 => self.data.into(),
            12 => self.ctl,
            16 => self.status.into(),
            20 => self.clock,
            28 => self.feature,
            32 => {
                // Both lines have pull-ups unless driven low manually.
                let sda = self.lines & 3 != 1;
                let scl = self.lines & 12 != 4;
                self.lines | (u32::from(sda) << 4) | (u32::from(scl) << 5)
            }
            _ => 0, // including soft reset, which self-clears
        }
    }

    pub fn write(&mut self, off: u32, value: u32, tick: u64) {
        match off {
            0 => self.own_addr = value & 0xff,
            4 => self.extended = value & 0xff,
            8 => self.data = value as u8,
            12 => self.control(value, tick),
            20 => self.clock = value & 0x7f,
            24 if value & 1 != 0 => {
                // A bus reset between transfers preserves divider and enable.
                self.release();
                self.data = 0;
            }
            28 => self.feature = value & 3,
            32 => self.lines = value & 15,
            _ => {}
        }
    }

    fn release(&mut self) {
        if let Some(device) = self.active() {
            device.stop();
        }
        self.selected = None;
        self.status = IDLE;
        self.ctl &= !(START | STOP | IF);
    }

    fn control(&mut self, value: u32, tick: u64) {
        // Linux masks the interrupt on entry, stages START/STOP or ACK,
        // acknowledges IF in a separate write, then unmasks. The command
        // survives the write clearing IF even when its bit is now zero.
        let waiting = self.ctl & IF != 0;
        self.ctl = (self.ctl & (START | STOP | IF)) | (value & (IE | BUS | ACK | START | STOP));
        if self.ctl & BUS == 0 {
            self.release();
            return;
        }
        if waiting && value & IF == 0 {
            return;
        }
        if self.ctl & STOP != 0 {
            self.release();
        } else if self.ctl & START != 0 {
            self.ctl = (self.ctl & !START) | IF;
            self.status = if self.status == IDLE { 0x08 } else { 0x10 };
        } else if waiting {
            self.status = self.advance(tick);
            self.ctl |= IF;
        }
    }

    fn advance(&mut self, tick: u64) -> u8 {
        match self.status {
            0x08 | 0x10 => {
                let read = self.data & 1 != 0;
                self.selected = Some(self.data >> 1);
                if let Some(device) = self.active() {
                    device.start(read);
                    if read {
                        0x40
                    } else {
                        0x18
                    }
                } else {
                    self.selected = None;
                    if read {
                        0x48
                    } else {
                        0x20
                    }
                }
            }
            0x18 | 0x28 => {
                let byte = self.data;
                if self.active().is_some_and(|t| t.write(byte, tick)) {
                    0x28
                } else {
                    0x30
                }
            }
            0x40 | 0x50 => {
                self.data = self.active().map_or(0xff, |t| t.read(tick));
                if self.ctl & ACK != 0 {
                    0x50
                } else {
                    0x58
                }
            }
            _ => 0x00, // bus error: only STOP or a new START is legal
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[derive(Default)]
    struct Bytes(u8);
    impl Target for Bytes {
        fn start(&mut self, _: bool) {}
        fn write(&mut self, v: u8, _: u64) -> bool {
            self.0 = v;
            v != 0xff
        }
        fn read(&mut self, _: u64) -> u8 {
            self.0 += 1;
            self.0
        }
        fn stop(&mut self) {}
    }
    fn step(bus: &mut Twi<Bytes>, data: u8, command: u32, status: u32) {
        assert!(bus.irq());
        bus.write(12, BUS, 0);
        assert!(!bus.irq());
        assert_eq!(bus.read(12), BUS | IF);
        bus.write(8, data.into(), 0);
        bus.write(12, BUS | command, 0);
        bus.write(12, BUS | (command & ACK) | IF, 0);
        assert!(!bus.irq());
        bus.write(12, BUS | IE, 0);
        assert_eq!(bus.irq(), status != IDLE as u32);
        assert_eq!(bus.read(16), status);
    }
    #[test]
    fn address_nack_has_no_autonomous_retries() {
        let mut bus = Twi::default();
        bus.attach(0x2c, Bytes::default(), false);
        for address in [0x0c, 0x0d, 0x2c] {
            bus.write(12, BUS | IE | START, 0);
            assert_eq!(bus.read(16), 8);
            step(&mut bus, address << 1, 0, 0x20);
            step(&mut bus, 0, STOP, 0xf8);
            assert_eq!(bus.read(32), 0x3a);
            bus.write(12, BUS | IE | START, 0);
            step(&mut bus, address << 1 | 1, 0, 0x48);
            step(&mut bus, 0, STOP, 0xf8);
        }
    }
    #[test]
    fn repeated_start_and_last_byte_nack() {
        let mut bus = Twi::default();
        bus.attach(0x2d, Bytes::default(), true);
        bus.write(12, BUS | IE | START, 0);
        step(&mut bus, 0x5a, 0, 0x18);
        step(&mut bus, 9, 0, 0x28);
        step(&mut bus, 0, START, 0x10);
        step(&mut bus, 0x5b, 0, 0x40);
        step(&mut bus, 0, ACK, 0x50);
        assert_eq!(bus.read(8), 10);
        step(&mut bus, 0, 0, 0x58);
        assert_eq!(bus.read(8), 11);
        step(&mut bus, 0, STOP, 0xf8);
    }
    #[test]
    fn data_nack_and_soft_reset() {
        let mut bus = Twi::default();
        bus.attach(1, Bytes::default(), true);
        bus.write(20, 33, 0);
        bus.write(12, BUS | IE | START, 0);
        step(&mut bus, 2, 0, 0x18);
        step(&mut bus, 0xff, 0, 0x30);
        bus.write(24, 1, 0);
        assert!(!bus.irq());
        assert_eq!((bus.read(16), bus.read(20), bus.read(24)), (0xf8, 33, 0));
        bus.write(32, 4, 0);
        assert_eq!(bus.read(32), 0x14);
    }
}
