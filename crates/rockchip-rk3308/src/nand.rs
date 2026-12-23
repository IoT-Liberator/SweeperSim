// SPDX-License-Identifier: MIT OR Apache-2.0
//! A parallel SLC NAND chip of 256 MiB, 2 KiB pages with 64 spare bytes and
//! 64 pages a block (identity 98 DA 90 15 F6 16), with the commands of
//! `drivers/rkflash/flash.c`. Its contents are a file, the pages in order, each
//! data then spare: erased bytes read `FF` and programming only clears bits.
//! Operations take no time and no bit ever fails.

use std::fs::File;
use std::io::{self, Read, Seek, SeekFrom, Write};
use std::path::Path;

pub const DATA: usize = 2048;
/// A page with its spare area.
pub const PAGE: usize = DATA + 64;
const PAGES_PER_BLOCK: u32 = 64;
const PAGES: u32 = 2048 * PAGES_PER_BLOCK;
const SIZE: u64 = PAGES as u64 * PAGE as u64;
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
    /// Write the file of a blank chip.
    pub fn create(path: &Path) -> io::Result<()> {
        let mut file = File::create_new(path)?;
        let block = vec![0xff; PAGE * PAGES_PER_BLOCK as usize];
        (0..PAGES / PAGES_PER_BLOCK).try_for_each(|_| file.write_all(&block))
    }

    /// The chip holding `file`, open for reading and writing.
    pub fn new(file: File) -> io::Result<Self> {
        let size = file.metadata()?.len();
        if size != SIZE {
            let why = format!("a NAND image of this chip is {SIZE} bytes, not {size}");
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
                self.failed = self.load().is_err();
                self.output = Output::Page(self.column());
            }
            0xe0 => self.output = Output::Page(self.column()),
            0x10 => self.failed = self.program().is_err(),
            0xd0 => self.failed = self.erase().is_err(),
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
