// SPDX-License-Identifier: MIT OR Apache-2.0
//! General register files: pin multiplexing and pulls as
//! `drivers/pinctrl/pinctrl-rockchip.c` lays them out for the RK3308. The rest
//! is storage.

use crate::Pin;
use std::collections::BTreeMap;

/// Above this, registers are ordinary words (boot mode, chip id).
const MASKED_END: u32 = 0x500;
const PULL: u32 = 0xa0;

/// Pads whose field is not two bits in its group's first register:
/// (bank, pin, register, shift, mask), the driver's recalculated list.
const IRREGULAR: [(u8, u8, u32, u32, u32); 15] = [
    (1, 14, 0x28, 12, 0xf),
    (1, 15, 0x2c, 0, 0x3),
    (1, 18, 0x30, 4, 0xf),
    (1, 19, 0x30, 8, 0xf),
    (1, 20, 0x30, 12, 0xf),
    (1, 21, 0x34, 0, 0xf),
    (1, 22, 0x34, 4, 0xf),
    (1, 23, 0x34, 8, 0xf),
    (2, 2, 0x40, 4, 0x3),
    (2, 3, 0x40, 6, 0x3),
    (2, 16, 0x50, 0, 0x3),
    (3, 10, 0x68, 4, 0x3),
    (3, 11, 0x68, 6, 0x3),
    (3, 12, 0x68, 8, 0xf),
    (3, 13, 0x68, 12, 0xf),
];

#[derive(Default)]
pub struct Grf {
    registers: BTreeMap<u32, u32>,
}

impl Grf {
    pub fn read(&self, offset: u32) -> u32 {
        self.registers.get(&offset).copied().unwrap_or(0)
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        let value = if offset < MASKED_END {
            crate::masked(self.read(offset), value)
        } else {
            value
        };
        self.registers.insert(offset, value);
    }

    pub fn function(&self, pin: Pin) -> u8 {
        let (bank, index) = (pin.bank() as u32, pin.index());
        let irregular = IRREGULAR
            .iter()
            .find(|e| u32::from(e.0) == bank && u32::from(e.1) == index);
        let (register, shift, mask) = match irregular {
            Some(&(_, _, register, shift, mask)) => (register, shift, mask),
            None => (bank * 0x20 + index / 8 * 8, index % 8 * 2, 3),
        };
        (self.read(register) >> shift & mask) as u8
    }

    /// `Some(true)` pulled up, `Some(false)` pulled down.
    pub fn pull(&self, pin: Pin) -> Option<bool> {
        let register = PULL + pin.bank() as u32 * 16 + pin.index() / 8 * 4;
        match self.read(register) >> (pin.index() % 8 * 2) & 3 {
            1 => Some(true),
            2 => Some(false),
            _ => None,
        }
    }
}
