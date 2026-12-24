// SPDX-License-Identifier: MIT OR Apache-2.0
//! The Synopsys DesignWare SD/MMC host controller as
//! `drivers/mmc/host/dw_mmc.c` programs it, with nothing in its slot: a command
//! ends at once, and one that expects a response times out. Without that the
//! driver's scan for a card waits for ever.

const CTRL: u32 = 0x00;
const INTMASK: u32 = 0x24;
const CMD: u32 = 0x2c;
const MINTSTS: u32 = 0x40;
const RINTSTS: u32 = 0x44;
/// Controller, FIFO and DMA reset: they clear themselves.
const RESETS: u32 = 0b111;
const INTERRUPT_ENABLE: u32 = 1 << 4;
const START: u32 = 1 << 31;
/// The command only hands the card clock's setting to the controller.
const UPDATE_CLOCK: u32 = 1 << 21;
const EXPECTS_RESPONSE: u32 = 1 << 6;
const COMMAND_DONE: u32 = 1 << 2;
const RESPONSE_TIMEOUT: u32 = 1 << 8;

#[derive(Default)]
pub struct Sdmmc {
    control: u32,
    mask: u32,
    command: u32,
    raised: u32,
}

impl Sdmmc {
    pub fn read(&self, offset: u32) -> u32 {
        match offset {
            CTRL => self.control,
            INTMASK => self.mask,
            CMD => self.command,
            MINTSTS => self.raised & self.mask,
            RINTSTS => self.raised,
            _ => 0,
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        match offset {
            CTRL => self.control = value & !RESETS,
            INTMASK => self.mask = value,
            CMD => {
                self.command = value & !START;
                if value & START != 0 && value & UPDATE_CLOCK == 0 {
                    self.raised |= COMMAND_DONE;
                    if value & EXPECTS_RESPONSE != 0 {
                        self.raised |= RESPONSE_TIMEOUT;
                    }
                }
            }
            RINTSTS => self.raised &= !value,
            _ => {}
        }
    }

    pub fn irq(&self) -> bool {
        self.control & INTERRUPT_ENABLE != 0 && self.raised & self.mask != 0
    }
}
