// SPDX-License-Identifier: MIT OR Apache-2.0
//! A parallel SLC NAND chip of 256 MiB, 2 KiB pages with 64 spare bytes and
//! 64 pages a block (identity 98 DA 90 15 F6 16), with the commands of
//! `drivers/rkflash/flash.c`. Its contents are a file, the pages in order, each
//! data then spare: erased bytes read `FF` and programming only clears bits.
//! Operations take no time and no bit ever fails.

use std::fs::File;
use std::io::{self, Read, Seek, SeekFrom, Write};
use sweepersim_rockchip_nand::Geometry;

pub use sweepersim_rockchip_nand::{DATA, PAGE};
/// The chip and its size are the flash layer's figures: four physical blocks a
/// superblock.
const CHIP: Geometry = Geometry::RK3308_256MIB;
const PAGES_PER_BLOCK: u32 = CHIP.pages;
const PAGES: u32 = CHIP.superblocks * 4 * PAGES_PER_BLOCK;
const IDENTITY: [u8; 6] = [0x98, 0xda, 0x90, 0x15, 0xf6, 0x16];
/// Ready and not write protected; bit 0 says the last operation failed.
const READY: u8 = 0xe0;

/// What the data bus gives.
#[derive(Clone, Copy, Default)]
enum Output {
    #[default]
    Nothing,
    Identity(usize),
    Status,
    /// The page register from this column.
    Page(usize),
}

pub struct Nand {
    file: File,
    command: u8,
    /// The address cycles since the command.
    address: Vec<u8>,
    register: [u8; PAGE],
    output: Output,
    failed: bool,
}

impl Nand {
    /// The chip holding `file`, open for reading and writing.
    pub fn new(file: File) -> io::Result<Self> {
        let size = file.metadata()?.len();
        if size != CHIP.raw_bytes() {
            let why = format!(
                "a NAND image of this chip is {} bytes, not {size}",
                CHIP.raw_bytes()
            );
            return Err(io::Error::new(io::ErrorKind::InvalidData, why));
        }
        Ok(Self {
            file,
            command: 0,
            address: Vec::new(),
            register: [0xff; PAGE],
            output: Output::Nothing,
            failed: false,
        })
    }

    /// The page the last three address cycles name.
    fn row(&self) -> u32 {
        let cycles = &self.address[self.address.len().saturating_sub(3)..];
        let row = cycles.iter().rev().fold(0, |r, &b| r << 8 | u32::from(b));
        row % PAGES
    }

    fn column(&self) -> usize {
        match self.address[..] {
            [low, high, ..] => usize::from(low) | usize::from(high) << 8,
            _ => 0,
        }
    }

    fn seek(&mut self, row: u32) -> io::Result<()> {
        let at = u64::from(row) * PAGE as u64;
        self.file.seek(SeekFrom::Start(at)).map(drop)
    }

    fn load(&mut self) -> io::Result<()> {
        self.seek(self.row())?;
        self.file.read_exact(&mut self.register)
    }

    fn program(&mut self) -> io::Result<()> {
        let mut page = [0; PAGE];
        let row = self.row();
        self.seek(row)?;
        self.file.read_exact(&mut page)?;
        page.iter_mut()
            .zip(&self.register)
            .for_each(|(old, new)| *old &= new);
        self.seek(row)?;
        self.file.write_all(&page)
    }

    fn erase(&mut self) -> io::Result<()> {
        self.seek(self.row() / PAGES_PER_BLOCK * PAGES_PER_BLOCK)?;
        let blank = [0xff; PAGE];
        (0..PAGES_PER_BLOCK).try_for_each(|_| self.file.write_all(&blank))
    }

    /// The status bit tells the guest; the host's user is told why.
    fn finished(&mut self, what: &str, result: io::Result<()>) {
        self.failed = result.is_err();
        if let Err(error) = result {
            eprintln!("NAND: {what} of page {} failed: {error}", self.row());
        }
    }

    pub fn command(&mut self, command: u8) {
        match command {
            0x00 | 0x60 => self.address.clear(),
            0x80 => {
                self.address.clear();
                self.register = [0xff; PAGE];
            }
            0x05 => self.address.clear(),
            0x90 => {
                self.address.clear();
                self.output = Output::Identity(0);
            }
            0xff => self.output = Output::Nothing,
            0x70 => self.output = Output::Status,
            // ECC the chip did itself: nothing to correct.
            0x7a => self.output = Output::Nothing,
            0x30 => {
                let loaded = self.load();
                self.finished("read", loaded);
                if self.failed {
                    // The page read before is not this one.
                    self.register = [0xff; PAGE];
                }
                self.output = Output::Page(self.column());
            }
            0xe0 => self.output = Output::Page(self.column()),
            0x10 => {
                let programmed = self.program();
                self.finished("program", programmed);
            }
            0xd0 => {
                let erased = self.erase();
                self.finished("erase", erased);
            }
            _ => {}
        }
        self.command = command;
    }

    pub fn address(&mut self, byte: u8) {
        self.address.push(byte);
    }

    /// One data bus read cycle.
    pub fn read(&mut self) -> u8 {
        match &mut self.output {
            Output::Nothing => 0,
            Output::Status => READY | u8::from(self.failed),
            Output::Identity(at) => {
                *at += 1;
                IDENTITY.get(*at - 1).copied().unwrap_or(0)
            }
            Output::Page(at) => {
                *at += 1;
                self.register.get(*at - 1).copied().unwrap_or(0xff)
            }
        }
    }

    /// The page register, for the controller's own transfers.
    pub fn register(&mut self) -> &mut [u8; PAGE] {
        &mut self.register
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_failed_read_does_not_hand_on_the_page_before() {
        let path = std::env::temp_dir().join(format!("sweepersim-nand-{}", std::process::id()));
        File::create(&path)
            .unwrap()
            .set_len(CHIP.raw_bytes())
            .unwrap();
        // Open for writing alone, so that every read fails.
        let mut nand = Nand::new(File::options().write(true).open(&path).unwrap()).unwrap();
        nand.register().fill(0x12);
        nand.command(0x00);
        (0..5).for_each(|_| nand.address(0));
        nand.command(0x30);
        assert_eq!(nand.read(), 0xff);
        nand.command(0x70);
        assert_eq!(nand.read(), READY | 1);
        let _ = std::fs::remove_file(&path);
    }
}
