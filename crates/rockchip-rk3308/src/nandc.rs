// SPDX-License-Identifier: MIT OR Apache-2.0
//! The NAND flash controller as `drivers/rkflash/nandc.c` uses its version 6
//! registers: command, address and data ports for each chip select and an
//! internal DMA of whole KiB between RAM and the page. The page holds the data
//! at its start and, for each KiB, four bytes of the driver's own in the spare
//! area; the ECC bytes of the real controller are not made, so no read ever
//! needs correcting.

use crate::nand::{Nand, DATA};
use std::collections::BTreeMap;

const CONTROL: u32 = 0x00;
const TRANSFER: u32 = 0x08;
const DATA_ADDRESS: u32 = 0x14;
const SPARE_ADDRESS: u32 = 0x18;
const DMA_STATUS: u32 = 0x1c;
const PORTS: u32 = 0x800;
const READY: u32 = 1 << 9;
const TO_FLASH: u32 = 1 << 1;
const START: u32 = 1 << 2;
const DONE: u32 = 1 << 20;
const BUS_ERROR: u32 = 1;
/// The driver's bytes of each KiB in the spare area, past the bad block mark.
const META: usize = DATA + 2;
/// And where they are in its spare buffer, one stride per KiB.
const STRIDE: u64 = 64;
const KIB: usize = 1024;

#[derive(Default)]
pub struct Nandc {
    registers: BTreeMap<u32, u32>,
    /// On chip select 0; the others are empty.
    chip: Option<Nand>,
    pending: bool,
}

fn range(base: u64, ram: &mut [u8], address: u64, length: usize) -> Option<&mut [u8]> {
    let at = usize::try_from(address.checked_sub(base)?).ok()?;
    ram.get_mut(at..at.checked_add(length)?)
}

impl Nandc {
    pub fn attach(&mut self, chip: Nand) {
        self.chip = Some(chip);
    }

    /// Back to power-on, the chip still there.
    pub fn reset(&mut self) {
        *self = Self {
            chip: self.chip.take(),
            ..Self::default()
        };
    }

    fn get(&self, offset: u32) -> u32 {
        self.registers.get(&offset).copied().unwrap_or(0)
    }

    pub fn read(&mut self, offset: u32) -> u32 {
        match offset {
            CONTROL => self.get(CONTROL) | READY,
            PORTS => self.chip.as_mut().map_or(0xff, |c| c.read().into()),
            // No other select has a chip to drive the bus.
            _ if offset > PORTS && offset.is_multiple_of(0x100) => 0xff,
            _ => self.get(offset),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        match offset {
            PORTS..=0x808 => {
                if let Some(chip) = &mut self.chip {
                    match offset - PORTS {
                        4 => chip.address(value as u8),
                        8 => chip.command(value as u8),
                        _ => {}
                    }
                }
            }
            TRANSFER => {
                self.pending = value & START != 0;
                self.registers.insert(TRANSFER, value & !DONE);
            }
            _ => {
                self.registers.insert(offset, value);
            }
        }
    }

    /// Move the data of a started transfer.
    pub fn transfer(&mut self, base: u64, ram: &mut [u8]) {
        if !std::mem::take(&mut self.pending) {
            return;
        }
        let control = self.get(TRANSFER);
        let chunks = (control >> 22 & 0x3f) as usize;
        let data = u64::from(self.get(DATA_ADDRESS));
        let spare = u64::from(self.get(SPARE_ADDRESS));
        let mut moved = 0;
        for chunk in 0..chunks.min(DATA / KIB) {
            let Some(page) = self.chip.as_mut().map(Nand::register) else {
                break;
            };
            let at = chunk as u64;
            let (within, meta) = (chunk * KIB, META + chunk * 4);
            let Some(bytes) = range(base, ram, data + at * KIB as u64, KIB) else {
                break;
            };
            if control & TO_FLASH != 0 {
                page[within..within + KIB].copy_from_slice(bytes);
            } else {
                bytes.copy_from_slice(&page[within..within + KIB]);
            }
            let Some(bytes) = range(base, ram, spare + at * STRIDE, 4) else {
                break;
            };
            if control & TO_FLASH != 0 {
                page[meta..meta + 4].copy_from_slice(bytes);
            } else {
                bytes.copy_from_slice(&page[meta..meta + 4]);
            }
            moved += 1;
        }
        let error = if moved == chunks { 0 } else { BUS_ERROR };
        self.registers
            .insert(DMA_STATUS, (chunks as u32) << 16 | error);
        self.registers.insert(TRANSFER, control & !START | DONE);
    }
}
