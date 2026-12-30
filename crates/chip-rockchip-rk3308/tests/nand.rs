// SPDX-License-Identifier: MIT OR Apache-2.0
//! The NAND flash controller and its chip, driven as `drivers/rkflash/nandc.c`
//! and `flash.c` of Rockchip's 4.4 kernel drive them.

use std::fs::File;
use std::io::{Read, Seek, SeekFrom};
use std::path::PathBuf;
use sweepersim_chip_rockchip_rk3308::{Nand, Rk3308};
use sweepersim_cpu::GuestRam;

const NANDC: u64 = 0xff4b_0000;
const DATA: u64 = NANDC + 0x800;
const ADDRESS: u64 = NANDC + 0x804;
const COMMAND: u64 = NANDC + 0x808;
const RAM: u64 = 0x20_0000;
/// Data and spare of a page, and pages of the chip.
const PAGE: u64 = 2048 + 64;
const PAGES: u64 = 2048 * 64;

/// A blank chip's file, removed when dropped.
struct Blank(PathBuf);

impl Blank {
    fn new(name: &str) -> Self {
        let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(name);
        std::fs::remove_file(&path).ok();
        std::fs::write(&path, vec![0xff; (PAGES * PAGE) as usize]).unwrap();
        Self(path)
    }

    fn open(&self) -> Nand {
        let file = File::options().read(true).write(true).open(&self.0);
        Nand::new(file.unwrap()).unwrap()
    }

    fn page(&self, page: u64) -> Vec<u8> {
        let mut file = File::open(&self.0).unwrap();
        file.seek(SeekFrom::Start(page * PAGE)).unwrap();
        let mut bytes = vec![0; PAGE as usize];
        file.read_exact(&mut bytes).unwrap();
        bytes
    }
}

impl Drop for Blank {
    fn drop(&mut self) {
        std::fs::remove_file(&self.0).ok();
    }
}

fn get(c: &mut Rk3308, at: u64) -> u32 {
    c.read(at, 4)
        .unwrap_or_else(|| panic!("nothing at {at:#x}"))
}

fn set(c: &mut Rk3308, at: u64, value: u32) {
    assert!(c.write(at, 4, value), "nothing at {at:#x}");
}

fn row(c: &mut Rk3308, page: u64) {
    for shift in [0, 8, 16] {
        set(c, ADDRESS, (page >> shift) as u32 & 0xff);
    }
}

/// Internal DMA of `chunks` KiB with data at `RAM` and spare at `RAM + 8 KiB`.
fn dma(c: &mut Rk3308, ram: &mut [u8], to_flash: u32, chunks: u32) {
    set(c, NANDC + 0x14, RAM as u32);
    set(c, NANDC + 0x18, RAM as u32 + 0x2000);
    set(
        c,
        NANDC + 0x10,
        1 | (1 - to_flash) << 1 | 1 << 2 | 2 << 3 | 7 << 6 | 16 << 9,
    );
    let control = to_flash << 1 | 1 << 3 | 1 << 5 | 1 << 10 | chunks << 22 | 1 << 29;
    set(c, NANDC + 0x08, control);
    set(c, NANDC + 0x08, control | 1 << 2);
    c.transfer(&mut GuestRam::new(ram, RAM));
    assert_ne!(get(c, NANDC + 0x08) & 1 << 20, 0, "transfer ready");
    assert_eq!(get(c, NANDC + 0x1c) >> 16 & 0x1f, chunks);
    assert_eq!(get(c, NANDC + 0x20), 0, "no ECC error");
}

fn program(c: &mut Rk3308, ram: &mut [u8], page: u64) -> u32 {
    set(c, COMMAND, 0x80);
    set(c, ADDRESS, 0);
    set(c, ADDRESS, 0);
    row(c, page);
    dma(c, ram, 1, 2);
    set(c, COMMAND, 0x10);
    set(c, COMMAND, 0x70);
    get(c, DATA)
}

fn read_page(c: &mut Rk3308, ram: &mut [u8], page: u64) {
    set(c, COMMAND, 0x00);
    set(c, ADDRESS, 0);
    set(c, ADDRESS, 0);
    row(c, page);
    set(c, COMMAND, 0x30);
    set(c, COMMAND, 0x05);
    set(c, ADDRESS, 0);
    set(c, ADDRESS, 0);
    set(c, COMMAND, 0xe0);
    ram.fill(0);
    dma(c, ram, 0, 2);
}

#[test]
fn the_chip_identifies_itself_on_the_first_select_only() {
    let blank = Blank::new("id.nand");
    let c = &mut Rk3308::new();
    c.attach_nand(blank.open());
    // The version register of the newer controller reads zero.
    assert_eq!(get(c, NANDC + 0x80), 0);
    assert_ne!(get(c, NANDC) & 1 << 9, 0, "ready");
    set(c, COMMAND, 0xff);
    set(c, COMMAND, 0x90);
    set(c, ADDRESS, 0);
    let id: Vec<u32> = (0..6).map(|_| get(c, DATA)).collect();
    assert_eq!(id, [0x98, 0xda, 0x90, 0x15, 0xf6, 0x16]);
    set(c, COMMAND + 0x100, 0x90);
    set(c, ADDRESS + 0x100, 0);
    assert_eq!(get(c, DATA + 0x100), 0xff);
}

#[test]
fn a_page_is_programmed_read_back_and_erased_in_the_file() {
    let blank = Blank::new("page.nand");
    assert_eq!(std::fs::metadata(&blank.0).unwrap().len(), PAGES * PAGE);
    let c = &mut Rk3308::new();
    c.attach_nand(blank.open());
    let ram = &mut vec![0u8; 0x4000];
    let page = 64 * 5 + 3;

    ram[..2048]
        .iter_mut()
        .enumerate()
        .for_each(|(i, b)| *b = i as u8);
    ram[0x2000..0x2004].copy_from_slice(&[1, 2, 3, 4]);
    ram[0x2040..0x2044].copy_from_slice(&[5, 6, 7, 8]);
    assert_eq!(program(c, ram, page) & 1, 0, "passed");
    let stored = blank.page(page);
    assert_eq!(&stored[..2048], &ram[..2048]);
    assert_eq!(stored[2048], 0xff, "not marked bad");

    read_page(c, ram, page);
    assert_eq!(ram[1027], 3);
    assert_eq!(&ram[0x2000..0x2004], &[1, 2, 3, 4]);
    assert_eq!(&ram[0x2040..0x2044], &[5, 6, 7, 8]);
    // The bad block look: one byte of the spare area, without DMA.
    set(c, COMMAND, 0x00);
    set(c, ADDRESS, 2048 & 0xff);
    set(c, ADDRESS, 2048 >> 8);
    row(c, page);
    set(c, COMMAND, 0x30);
    assert_eq!(get(c, DATA), 0xff);

    set(c, COMMAND, 0x60);
    row(c, 64 * 5);
    set(c, COMMAND, 0xd0);
    read_page(c, ram, page);
    assert!(ram[..2048].iter().all(|&b| b == 0xff));
    assert!(blank.page(page).iter().all(|&b| b == 0xff));
}

#[test]
fn a_file_of_another_size_is_not_a_chip() {
    let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("short.nand");
    std::fs::write(&path, [0; 16]).unwrap();
    assert!(Nand::new(File::open(&path).unwrap()).is_err());
    std::fs::remove_file(path).ok();
}
