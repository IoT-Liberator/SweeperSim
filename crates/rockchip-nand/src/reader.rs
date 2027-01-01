// SPDX-License-Identifier: MIT OR Apache-2.0
//! The logical disk of a raw chip, found the way the driver's start-up finds
//! it: the bad block table from the top, page 0 of every system block, the
//! newest system info, then the map, then what the open superblocks hold that
//! is newer than the map. The chip may have been stopped at any moment: as to
//! the driver, a page torn or failing its hash is not there.

use crate::Geometry;
use std::io::{self, Read, Seek, SeekFrom, Write};

#[derive(Debug)]
pub struct Report {
    pub sectors: u64,
    /// Serial number of the system info block in use.
    pub serial: u32,
    pub bad_blocks: Vec<u32>,
    pub free_superblocks: u32,
    /// Closed superblocks whose stored count of valid pages is not the map's.
    pub wrong_counts: Vec<u32>,
    /// Open superblocks with something written in them: none on a fresh chip.
    pub written_open_superblocks: Vec<u32>,
    /// Regions of the vendor area, with the first word of each.
    pub extended: Vec<(u16, u32)>,
}

fn bad(why: impl Into<String>) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, why.into())
}

fn u16_at(bytes: &[u8], at: usize) -> u16 {
    u16::from_le_bytes(bytes[at..at + 2].try_into().unwrap())
}

fn u32_at(bytes: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap())
}

/// A programmed FTL page.
struct Page {
    data: Vec<u8>,
    spare: [u8; 16],
}

impl Page {
    fn tag(&self) -> u16 {
        u16_at(&self.spare, 0)
    }

    /// A stored hash of zero is not checked.
    fn hash_good(&self) -> bool {
        let mut sum = 0x47c6_a7e6u32;
        for &byte in &self.data {
            let mixed = (sum << 5).wrapping_add(sum >> 2);
            sum ^= mixed.wrapping_add(byte.into());
        }
        let stored = u32_at(&self.spare, 12);
        stored == 0 || stored == sum
    }
}

struct Chip<R> {
    raw: R,
    pages: u32,
}

impl<R: Read + Seek> Chip<R> {
    /// Page `page` of FTL block `block`; nothing if it is erased or torn, which
    /// is one with the second half's spare bytes unwritten.
    fn page(&mut self, block: u32, page: u32) -> io::Result<Option<Page>> {
        let mut data = Vec::with_capacity(4096);
        let mut spare = [0xff; 16];
        let mut erased = true;
        for half in 0..2 {
            let row = u64::from((2 * block + half) * self.pages + page);
            let mut bytes = [0; 2112];
            // Following pages need no seek, which would drop a buffer.
            let at = self.raw.stream_position()?;
            self.raw
                .seek(SeekFrom::Current((row * 2112) as i64 - at as i64))?;
            self.raw.read_exact(&mut bytes)?;
            erased &= bytes.iter().all(|&b| b == 0xff);
            data.extend_from_slice(&bytes[..2048]);
            spare[half as usize * 8..][..8].copy_from_slice(&bytes[2050..2058]);
        }
        let whole = !erased && spare[8..] != [0xff; 8];
        Ok(whole.then_some(Page { data, spare }))
    }

    /// Whether nothing at all is written in the two blocks of `superblock`.
    fn erased(&mut self, superblock: u32) -> io::Result<bool> {
        let mut bytes = vec![0; self.pages as usize * 4 * 2112];
        let start = u64::from(superblock) * bytes.len() as u64;
        self.raw.seek(SeekFrom::Start(start))?;
        self.raw.read_exact(&mut bytes)?;
        Ok(bytes.iter().all(|&b| b == 0xff))
    }

    /// The user page at `address`, if it holds logical page `n`.
    fn user(&mut self, address: u32, n: u32) -> io::Result<Option<Page>> {
        let (block, page) = (address / 1024, address % 1024);
        Ok(self
            .page(block, page)?
            .filter(|p| p.tag() == 0xf095 && u32_at(&p.spare, 8) == n)
            .filter(|p| u32::from(u16_at(&p.spare, 2)) == block / 2))
    }

    /// The pages of `block` tagged `tag`, in rising order.
    fn tagged(&mut self, block: u32, tag: u16) -> io::Result<Vec<Page>> {
        let mut found = Vec::new();
        for page in 0..self.pages {
            found.extend(self.page(block, page)?.filter(|p| p.tag() == tag));
        }
        Ok(found)
    }

    /// The bad block table in use, one flag for each FTL block.
    fn bad_blocks(&mut self, blocks: u32) -> io::Result<Vec<bool>> {
        let mut found = None;
        for block in (blocks.saturating_sub(15)..blocks).rev() {
            let first = match self.page(block, 0)? {
                Some(page) => Some(page),
                None => self.page(block, 1)?,
            };
            if let Some(page) = first.filter(|p| p.tag() == 0xf0d1) {
                found = Some((block, page));
                break;
            }
        }
        let (mut block, first) = found.ok_or_else(|| bad("no bad block table"))?;
        let partner = u32::from(u16_at(&first.spare, 8));
        if partner < blocks {
            let newer = self.page(partner, 0)?.is_some_and(|p| {
                p.tag() == 0xf0d1 && u32_at(&p.spare, 4) > u32_at(&first.spare, 4)
            });
            if newer {
                block = partner;
            }
        }
        let table = self.tagged(block, 0xf0d1)?.pop().unwrap();
        Ok((0..blocks)
            .map(|b| table.data[b as usize / 8] >> (b % 8) & 1 != 0)
            .collect())
    }
}

/// Every region of a map or vendor area: blocks by rising serial number, pages
/// in rising order, the last copy of a region winning.
fn regions<R: Read + Seek>(
    chip: &mut Chip<R>,
    blocks: &mut [(u32, u32)],
    tag: u16,
    count: u16,
) -> io::Result<Vec<Option<Vec<u8>>>> {
    blocks.sort_unstable();
    let mut found = vec![None; count.into()];
    for &(_, block) in blocks.iter() {
        for page in chip.tagged(block, tag)? {
            let region = u16_at(&page.spare, 8);
            // The index of a full block.
            if region == 0xfaf5 {
                continue;
            }
            if !page.hash_good() {
                continue;
            }
            let slot = found.get_mut(usize::from(region));
            *slot.ok_or_else(|| bad(format!("region {region}")))? = Some(page.data);
        }
    }
    Ok(found)
}

/// Write the logical disk on the chip `raw` to `logical`.
pub fn read(
    geometry: Geometry,
    raw: impl Read + Seek,
    mut logical: impl Write,
) -> io::Result<Report> {
    let mut chip = Chip {
        raw,
        pages: geometry.pages,
    };
    let blocks = geometry.superblocks * 2;
    let data_superblocks = geometry.superblocks - 24;
    let table = chip.bad_blocks(blocks)?;

    let (mut infos, mut maps, mut vendors) = (Vec::new(), Vec::new(), Vec::new());
    for block in data_superblocks * 2..blocks {
        if table[block as usize] {
            continue;
        }
        if let Some(page) = chip.page(block, 0)? {
            let entry = (u32_at(&page.spare, 4), block);
            match page.tag() {
                0xf0a4 => infos.push(entry),
                0xf0c2 => maps.push(entry),
                0xf086 => vendors.push(entry),
                _ => {}
            }
        }
    }

    infos.sort_unstable();
    let mut newest = None;
    for &(serial, block) in infos.iter().rev() {
        let good = chip.tagged(block, 0xf0a4)?;
        newest = good
            .into_iter()
            .rev()
            .find(|p| p.hash_good() && u32_at(&p.data, 0) == 0x4654_4c53)
            .map(|p| (serial, p.data));
        if newest.is_some() {
            break;
        }
    }
    let (serial, info) = newest.ok_or_else(|| bad("no system info"))?;
    if info[10] != 1 {
        return Err(bad(format!("{} dies", info[10])));
    }
    let size = u32::from(u16_at(&info, 8));
    if size > data_superblocks * 2 {
        return Err(bad(format!("a disk of {size} blocks")));
    }
    let logical_pages = size * geometry.pages;

    let map = regions(&mut chip, &mut maps, 0xf0c2, 63)?;
    let vendor = regions(&mut chip, &mut vendors, 0xf086, 80)?;
    let extended = (0..)
        .zip(&vendor)
        .filter_map(|(region, data)| Some((region, u32_at(data.as_ref()?, 0))))
        .collect();

    // Where the map has each logical page.
    let mut addresses: Vec<u32> = (0..logical_pages)
        .map(|n| {
            map[n as usize / 1024]
                .as_ref()
                .map_or(u32::MAX, |region| u32_at(region, n as usize % 1024 * 4))
        })
        .collect();
    let in_data = |address: u32| {
        let (block, page) = (address / 1024, address % 1024);
        block < data_superblocks * 2 && page < geometry.pages && !table[block as usize]
    };

    // The active, the second and the temporary superblock: what was written
    // there after the map was saved has a higher sequence number than its page.
    let open: Vec<u32> = [14, 18, 22]
        .map(|at| u32::from(u16_at(&info, at)))
        .into_iter()
        .filter(|&superblock| superblock < data_superblocks)
        .collect();
    let mut written_open_superblocks = Vec::new();
    for &superblock in &open {
        if chip.erased(superblock)? {
            continue;
        }
        written_open_superblocks.push(superblock);
        for slot in 0..2 * geometry.pages {
            let address = (2 * superblock + slot % 2) * 1024 + slot / 2;
            if !in_data(address) {
                continue;
            }
            let Some(found) = chip.page(address / 1024, address % 1024)? else {
                continue;
            };
            let (sequence, n) = (u32_at(&found.spare, 4), u32_at(&found.spare, 8));
            if n >= logical_pages || chip.user(address, n)?.is_none() {
                continue;
            }
            let mapped = addresses[n as usize];
            let newer = !in_data(mapped)
                || chip
                    .user(mapped, n)?
                    .is_none_or(|old| u32_at(&old.spare, 4) < sequence);
            if newer {
                addresses[n as usize] = address;
            }
        }
    }

    // A page the map names and the chip no longer holds reads as zeros.
    let mut valid = vec![0u32; data_superblocks as usize];
    for (n, &address) in (0..).zip(&addresses) {
        let found = if in_data(address) {
            chip.user(address, n)?
        } else {
            None
        };
        match found {
            Some(page) => {
                logical.write_all(&page.data)?;
                valid[(address / 2048) as usize] += 1;
            }
            None => logical.write_all(&[0; 4096])?,
        }
    }

    let (mut wrong_counts, mut free_superblocks) = (Vec::new(), 0);
    for superblock in 0..data_superblocks {
        let stored = u16_at(&info, 48 + 2 * superblock as usize);
        if stored == u16::MAX || open.contains(&superblock) {
            continue;
        }
        free_superblocks += u32::from(stored == 0);
        if u32::from(stored) != valid[superblock as usize] {
            wrong_counts.push(superblock);
        }
    }

    Ok(Report {
        sectors: u64::from(logical_pages) * 8,
        serial,
        bad_blocks: (0..blocks).filter(|&b| table[b as usize]).collect(),
        free_superblocks,
        wrong_counts,
        written_open_superblocks,
        extended,
    })
}
