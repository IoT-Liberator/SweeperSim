// SPDX-License-Identifier: MIT OR Apache-2.0
//! A freshly written chip with no bad blocks and no history: the logical disk
//! in order from superblock 6, two open superblocks left erased, and one block
//! each for the system info, the map, the vendor area and the three tables.

use crate::Geometry;
use std::io::{self, Read, Write};

const PAGE: usize = 4096;
const BOOT_SUPERBLOCKS: u32 = 4;
const SYSTEM_SUPERBLOCKS: u32 = 24;
/// The open superblocks come first, then the disk.
const ACTIVE: u32 = BOOT_SUPERBLOCKS;
const SECOND: u32 = ACTIVE + 1;
const FIRST_DATA: u32 = SECOND + 1;
const UNMAPPED: u32 = u32::MAX;
const ENTRIES: u32 = 1024;

const USER: u16 = 0xf095;
const SYSTEM: u16 = 0xf0a4;
const MAP: u16 = 0xf0c2;
const VENDOR: u16 = 0xf086;
const TABLE: u16 = 0xf0d1;
const FACTORY: u16 = 0xf0e0;

/// An FTL page to be written: its data and the layer's spare bytes.
struct Page {
    data: [u8; PAGE],
    spare: [u8; 16],
}

fn put(bytes: &mut [u8], at: usize, value: &[u8]) {
    bytes[at..at + value.len()].copy_from_slice(value);
}

fn hash(data: &[u8]) -> u32 {
    data.iter().fold(0x47c6_a7e6, |h, &byte| {
        h ^ (h << 5).wrapping_add(h >> 2).wrapping_add(u32::from(byte))
    })
}

impl Page {
    fn new(data: [u8; PAGE], tag: u16, second: u16, words: [u32; 3]) -> Self {
        let mut spare = [0; 16];
        put(&mut spare, 0, &tag.to_le_bytes());
        put(&mut spare, 2, &second.to_le_bytes());
        for (at, word) in [4, 8, 12].into_iter().zip(words) {
            put(&mut spare, at, &word.to_le_bytes());
        }
        Self { data, spare }
    }

    fn hashed(data: [u8; PAGE], tag: u16, block: u32, serial: u32, third: u32) -> Self {
        let sum = hash(&data);
        Self::new(data, tag, block as u16, [serial, third, sum])
    }
}

struct Layout {
    geometry: Geometry,
    /// Superblocks the disk fills.
    used: u32,
    logical_pages: u32,
}

impl Layout {
    fn new(geometry: Geometry) -> Self {
        let used = geometry.superblocks - SYSTEM_SUPERBLOCKS - geometry.reserve;
        Self {
            geometry,
            used,
            logical_pages: used * 2 * geometry.pages,
        }
    }

    fn blocks(&self) -> u32 {
        self.geometry.superblocks * 2
    }

    fn system_block(&self) -> u32 {
        self.blocks() - SYSTEM_SUPERBLOCKS * 2
    }

    /// Where logical page `n` goes: the planes of a superblock take turns.
    fn address(&self, n: u32) -> u32 {
        let per_superblock = 2 * self.geometry.pages;
        let superblock = FIRST_DATA + n / per_superblock;
        let slot = n % per_superblock;
        (superblock * 2 + slot % 2) * 1024 + slot / 2
    }

    fn system_info(&self) -> Page {
        let block = self.system_block();
        let mut data = [0xff; PAGE];
        data[..48].fill(0);
        put(&mut data, 0, &0x4654_4c53u32.to_le_bytes());
        put(&mut data, 4, &0x5000_0056u32.to_le_bytes());
        put(&mut data, 8, &((self.used * 2) as u16).to_le_bytes());
        // One die; the modes of the active, second and temporary superblock.
        put(&mut data, 10, &[1, 1, 1, 0]);
        put(&mut data, 14, &(ACTIVE as u16).to_le_bytes());
        put(&mut data, 18, &(SECOND as u16).to_le_bytes());
        put(&mut data, 22, &u16::MAX.to_le_bytes());
        put(&mut data, 36, &self.logical_pages.to_le_bytes());
        put(&mut data, 40, &3u32.to_le_bytes());
        for superblock in 0..self.geometry.superblocks - SYSTEM_SUPERBLOCKS {
            let valid = if superblock < BOOT_SUPERBLOCKS {
                u16::MAX
            } else if superblock < FIRST_DATA + self.used {
                (2 * self.geometry.pages) as u16
            } else {
                0
            };
            put(
                &mut data,
                48 + 2 * superblock as usize,
                &valid.to_le_bytes(),
            );
        }
        Page::hashed(data, SYSTEM, block, 2, 0)
    }

    fn map(&self, region: u32) -> Page {
        let mut data = [0xff; PAGE];
        let first = region * ENTRIES;
        for n in first..self.logical_pages.min(first + ENTRIES) {
            put(
                &mut data,
                4 * (n - first) as usize,
                &self.address(n).to_le_bytes(),
            );
        }
        Page::hashed(data, MAP, self.system_block() + 1, 1, region)
    }

    /// The extended data and the erase counts, empty but for their marks.
    fn vendor(&self, page: u32) -> Option<Page> {
        let mut data = [0; PAGE];
        let region = match page {
            0 => {
                put(&mut data, 0, &0x4654_4c53u32.to_le_bytes());
                0
            }
            1 => {
                put(&mut data, 0, &0x4254_4345u32.to_le_bytes());
                put(&mut data, 12, &1536u32.to_le_bytes());
                8
            }
            _ => return None,
        };
        let block = self.system_block() + 2;
        Some(Page::hashed(data, VENDOR, block, 1, region))
    }

    /// The bad block table in `block`, listing the boot area and the three
    /// table blocks.
    fn table(&self, block: u32, version: u32, partner: u32) -> Page {
        let blocks = self.blocks();
        let bad: Vec<u32> = (0..BOOT_SUPERBLOCKS * 2)
            .chain(blocks - 3..blocks)
            .collect();
        let mut data = [0; PAGE];
        for b in &bad {
            data[*b as usize / 8] |= 1 << (b % 8);
        }
        let counts = partner | (bad.len() as u32) << 16;
        let words = [version, counts, SYSTEM_SUPERBLOCKS];
        Page::new(data, TABLE, block as u16, words)
    }

    /// The factory scan found nothing.
    fn factory(&self, block: u32) -> Page {
        Page::new([0; PAGE], FACTORY, block as u16, [0; 3])
    }

    /// Page `page` of FTL block `block`, or nothing for an erased one. `disk`
    /// holds the logical pages of the block's superblock, if it has any.
    fn page(&self, block: u32, page: u32, disk: &[u8]) -> Option<Page> {
        let superblock = block / 2;
        if (FIRST_DATA..FIRST_DATA + self.used).contains(&superblock) {
            let slot = 2 * page + block % 2;
            let n = (superblock - FIRST_DATA) * 2 * self.geometry.pages + slot;
            let data = disk[slot as usize * PAGE..][..PAGE].try_into().unwrap();
            let words = [n, n, UNMAPPED];
            return Some(Page::new(data, USER, superblock as u16, words));
        }
        let (system, blocks) = (self.system_block(), self.blocks());
        match block.checked_sub(system)? {
            0 => (page == 0).then(|| self.system_info()),
            1 => (page < self.logical_pages.div_ceil(ENTRIES)).then(|| self.map(page)),
            2 => self.vendor(page),
            _ if page > 0 => None,
            _ if block == blocks - 3 => Some(self.table(block, 1, blocks - 2)),
            _ if block == blocks - 2 => Some(self.table(block, 0, blocks - 3)),
            _ if block == blocks - 1 => Some(self.factory(block)),
            _ => None,
        }
    }
}

/// Write the raw chip that reads back as `logical`, which must be exactly
/// [`Geometry::logical_bytes`] long.
pub fn write(geometry: Geometry, mut logical: impl Read, mut raw: impl Write) -> io::Result<()> {
    let layout = Layout::new(geometry);
    // The map must fit one block without its index page.
    assert!(layout.logical_pages.div_ceil(ENTRIES) < geometry.pages || layout.logical_pages == 0);
    let mut disk = vec![0; 2 * geometry.pages as usize * PAGE];
    for superblock in 0..geometry.superblocks {
        if (FIRST_DATA..FIRST_DATA + layout.used).contains(&superblock) {
            logical.read_exact(&mut disk)?;
        }
        for block in [2 * superblock, 2 * superblock + 1] {
            let pages: Vec<_> = (0..geometry.pages)
                .map(|page| layout.page(block, page, &disk))
                .collect();
            // Two physical blocks, each holding one half of every page.
            for half in 0..2 {
                for page in &pages {
                    let mut bytes = [0xff; 2048 + 64];
                    if let Some(page) = page {
                        put(&mut bytes, 0, &page.data[half * 2048..][..2048]);
                        // Past the bad block mark, four bytes for each KiB.
                        put(&mut bytes, 2050, &page.spare[half * 8..][..8]);
                    }
                    raw.write_all(&bytes)?;
                }
            }
        }
    }
    if logical.read(&mut [0])? != 0 {
        let why = format!("the disk is longer than {} bytes", geometry.logical_bytes());
        return Err(io::Error::new(io::ErrorKind::InvalidData, why));
    }
    Ok(())
}
