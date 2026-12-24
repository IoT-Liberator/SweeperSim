// SPDX-License-Identifier: MIT OR Apache-2.0
//! One GPIO bank in the first register layout of
//! `drivers/gpio/gpio-rockchip.c` (version register zero). No debounce.

pub const DATA: u32 = 0x00;
const DIRECTION: u32 = 0x04;
const ENABLE: u32 = 0x30;
const MASK: u32 = 0x34;
const EDGE: u32 = 0x38;
const HIGH: u32 = 0x3c;
const STATUS: u32 = 0x40;
const RAW_STATUS: u32 = 0x44;
const DEBOUNCE: u32 = 0x48;
const END_OF_INTERRUPT: u32 = 0x4c;
pub const PADS: u32 = 0x50;

#[derive(Default)]
pub struct Gpio {
    data: u32,
    direction: u32,
    enable: u32,
    mask: u32,
    edge: u32,
    high: u32,
    debounce: u32,
    /// Pads something outside drives, and their levels.
    driven: u32,
    outside: u32,
    /// The pads' levels, and edges seen on them.
    pads: u32,
    latched: u32,
}

impl Gpio {
    pub fn drive(&mut self, pin: u32, level: Option<bool>) {
        let bit = 1 << pin;
        self.driven = self.driven & !bit | if level.is_some() { bit } else { 0 };
        self.outside = self.outside & !bit | if level == Some(true) { bit } else { 0 };
    }

    /// Back to power-on, the pads still driven from outside.
    pub fn reset(&mut self) {
        *self = Self {
            driven: self.driven,
            outside: self.outside,
            ..Self::default()
        };
    }

    pub fn external(&self, pin: u32) -> Option<bool> {
        (self.driven >> pin & 1 != 0).then_some(self.outside >> pin & 1 != 0)
    }

    pub fn output(&self, pin: u32) -> Option<bool> {
        (self.direction >> pin & 1 != 0).then_some(self.data >> pin & 1 != 0)
    }

    pub fn pads(&mut self, levels: u32) {
        let changed = self.pads ^ levels;
        // Rising where the polarity is high, falling where it is low.
        self.latched |= changed & !(levels ^ self.high) & self.edge & self.enable;
        self.pads = levels;
    }

    fn raw(&self) -> u32 {
        let level = !(self.pads ^ self.high) & !self.edge;
        (level | self.latched) & self.enable
    }

    pub fn irq(&self) -> bool {
        self.raw() & !self.mask != 0
    }

    pub fn read(&self, offset: u32) -> u32 {
        match offset {
            DATA => self.data,
            DIRECTION => self.direction,
            ENABLE => self.enable,
            MASK => self.mask,
            EDGE => self.edge,
            HIGH => self.high,
            STATUS => self.raw() & !self.mask,
            RAW_STATUS => self.raw(),
            DEBOUNCE => self.debounce,
            PADS => self.pads,
            _ => 0,
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        match offset {
            DATA => self.data = value,
            DIRECTION => self.direction = value,
            ENABLE => {
                self.enable = value;
                self.latched &= value;
            }
            MASK => self.mask = value,
            EDGE => self.edge = value,
            HIGH => self.high = value,
            DEBOUNCE => self.debounce = value,
            END_OF_INTERRUPT => self.latched &= !value,
            _ => {}
        }
    }
}
