// SPDX-License-Identifier: MIT OR Apache-2.0
//! Reading one file of an ext2, ext3 or ext4 file system, without its
//! journal and without writing anything.

use crate::disk::{Disk, SECTOR};
use sweepersim_error::Error;

const ROOT: u32 = 2;
const EXTENTS: u32 = 0x8_0000;
const INLINE_DATA: u32 = 0x1000_0000;
const DIRECTORY_LIMIT: u64 = 1 << 20;

pub struct Ext4<'a> {
    disk: &'a mut Disk,
    start: u64,
    block: u64,
    per_group: u32,
    inode_size: u64,
    descriptor_size: u64,
    first_block: u64,
}

struct Inode {
    mode: u16,
    size: u64,
    flags: u32,
    map: [u8; 60],
}

fn le16(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}

fn le32(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(b[at..at + 4].try_into().expect("four bytes"))
}

const DAMAGED: &str = "damaged file system";

fn damaged() -> Error {
    Error::damaged(DAMAGED)
}

impl<'a> Ext4<'a> {
    /// `start` is the first sector of the partition.
    pub fn open(disk: &'a mut Disk, start: u64) -> Result<Self, Error> {
        let mut sb = vec![0; 1024];
        disk.read(start + 2, &mut sb)
            .map_err(|e| Error::damaged(e.to_string()).caused_by(e))?;
        if le16(&sb, 56) != 0xef53 {
            return Err(Error::damaged("no ext2, ext3 or ext4 file system"));
        }
        let log = le32(&sb, 24);
        let per_group = le32(&sb, 40);
        let inode_size = if le32(&sb, 76) == 0 {
            128
        } else {
            u64::from(le16(&sb, 88))
        };
        let wide = le32(&sb, 96) & 0x80 != 0;
        let descriptor_size = if wide { u64::from(le16(&sb, 254)) } else { 32 };
        if log > 6
            || per_group == 0
            || !(128..=4096).contains(&inode_size)
            || !(32..=1024).contains(&descriptor_size)
        {
            return Err(damaged());
        }
        let first_block = u64::from(le32(&sb, 20));
        Ok(Self {
            disk,
            start,
            block: 1024 << log,
            per_group,
            inode_size,
            descriptor_size,
            first_block,
        })
    }

    fn bytes(&mut self, offset: u64, length: usize) -> Result<Vec<u8>, Error> {
        let skip = (offset % SECTOR as u64) as usize;
        let mut buffer = vec![0; (skip + length).div_ceil(SECTOR) * SECTOR];
        self.disk
            .read(self.start + offset / SECTOR as u64, &mut buffer)
            .map_err(|e| Error::damaged(e.to_string()).caused_by(e))?;
        buffer.drain(..skip);
        buffer.truncate(length);
        Ok(buffer)
    }

    fn blocks(&mut self, number: u64) -> Result<Vec<u8>, Error> {
        let offset = number.checked_mul(self.block).ok_or_else(damaged)?;
        self.bytes(offset, self.block as usize)
    }

    fn inode(&mut self, number: u32) -> Result<Inode, Error> {
        let index = number.checked_sub(1).ok_or_else(damaged)?;
        let group = u64::from(index / self.per_group);
        let table = (self.first_block + 1) * self.block + group * self.descriptor_size;
        let descriptor = self.bytes(table, self.descriptor_size as usize)?;
        let mut first = u64::from(le32(&descriptor, 8));
        if self.descriptor_size >= 64 {
            first |= u64::from(le32(&descriptor, 0x28)) << 32;
        }
        let within = u64::from(index % self.per_group) * self.inode_size;
        let at = first
            .checked_mul(self.block)
            .and_then(|at| at.checked_add(within))
            .ok_or_else(damaged)?;
        let raw = self.bytes(at, 128)?;
        Ok(Inode {
            mode: le16(&raw, 0),
            size: u64::from(le32(&raw, 4)) | u64::from(le32(&raw, 0x6c)) << 32,
            flags: le32(&raw, 32),
            map: raw[40..100].try_into().expect("sixty bytes"),
        })
    }

    /// Copy the blocks an extent tree node maps into `out`, which starts zeroed.
    /// Each node must be exactly one level below its parent.
    fn extents(&mut self, node: &[u8], out: &mut [u8], expected: Option<u16>) -> Result<(), Error> {
        if node.len() < 12 || le16(node, 0) != 0xf30a {
            return Err(damaged());
        }
        let (entries, depth) = (usize::from(le16(node, 2)), le16(node, 6));
        if depth > 5
            || expected.is_some_and(|expected| depth != expected)
            || 12 + 12 * entries > node.len()
        {
            return Err(damaged());
        }
        for entry in node[12..12 + 12 * entries].chunks(12) {
            if depth > 0 {
                let child = u64::from(le32(entry, 4)) | u64::from(le16(entry, 8)) << 32;
                let child = self.blocks(child)?;
                self.extents(&child, out, Some(depth - 1))?;
                continue;
            }
            let (logical, count) = (u64::from(le32(entry, 0)), le16(entry, 4));
            if count > 32768 {
                continue; // allocated but unwritten: zeros
            }
            let physical = u64::from(le32(entry, 8)) | u64::from(le16(entry, 6)) << 32;
            for i in 0..u64::from(count) {
                self.place(physical + i, logical + i, out)?;
            }
        }
        Ok(())
    }

    fn place(&mut self, physical: u64, logical: u64, out: &mut [u8]) -> Result<(), Error> {
        let at = logical.saturating_mul(self.block);
        if at >= out.len() as u64 || physical == 0 {
            return Ok(());
        }
        let data = self.blocks(physical)?;
        let at = at as usize;
        let take = data.len().min(out.len() - at);
        out[at..at + take].copy_from_slice(&data[..take]);
        Ok(())
    }

    /// The ext2 block map: twelve direct blocks, then one to three levels.
    fn indirect(
        &mut self,
        block: u32,
        level: u8,
        logical: &mut u64,
        out: &mut [u8],
    ) -> Result<(), Error> {
        let per_block = self.block / 4;
        if block == 0 || *logical * self.block >= out.len() as u64 {
            *logical += per_block.pow(level.into());
            return Ok(());
        }
        if level == 0 {
            self.place(block.into(), *logical, out)?;
            *logical += 1;
            return Ok(());
        }
        let table = self.blocks(block.into())?;
        for entry in table.chunks(4) {
            self.indirect(le32(entry, 0), level - 1, logical, out)?;
        }
        Ok(())
    }

    fn data(&mut self, inode: &Inode, limit: u64) -> Result<Vec<u8>, Error> {
        if inode.size > limit {
            return Err(Error::damaged(format!(
                "{} bytes, more than the {limit} allowed",
                inode.size
            )));
        }
        if inode.flags & INLINE_DATA != 0 {
            return Err(Error::damaged("inline data is not supported"));
        }
        let mut out = vec![0; inode.size as usize];
        if inode.flags & EXTENTS != 0 {
            let map = inode.map;
            self.extents(&map, &mut out, None)?;
        } else {
            let mut logical = 0;
            for i in 0..15 {
                let level = (i as u8).saturating_sub(11);
                self.indirect(le32(&inode.map, 4 * i), level, &mut logical, &mut out)?;
            }
        }
        Ok(out)
    }

    fn entry(&mut self, directory: &Inode, name: &str) -> Result<Option<u32>, Error> {
        let data = self.data(directory, DIRECTORY_LIMIT)?;
        let mut at = 0;
        while at + 8 <= data.len() {
            let (inode, length, name_len) = (
                le32(&data, at),
                usize::from(le16(&data, at + 4)),
                usize::from(data[at + 6]),
            );
            if length < 8 || at + length > data.len() || 8 + name_len > length {
                return Err(damaged());
            }
            if inode != 0 && &data[at + 8..at + 8 + name_len] == name.as_bytes() {
                return Ok(Some(inode));
            }
            at += length;
        }
        Ok(None)
    }

    /// The content of the regular file at `path`, following symbolic links.
    pub fn read_file(&mut self, path: &str, limit: u64) -> Result<Vec<u8>, Error> {
        let mut parts: Vec<String> = path
            .split('/')
            .rev()
            .filter(|p| !p.is_empty())
            .map(String::from)
            .collect();
        let mut at = ROOT;
        let mut links = 0;
        while let Some(part) = parts.pop() {
            let directory = self.inode(at)?;
            if directory.mode & 0xf000 != 0x4000 {
                return Err(Error::damaged("not a directory on the way"));
            }
            let found = self
                .entry(&directory, &part)?
                .ok_or_else(|| Error::damaged("no such file"))?;
            let inode = self.inode(found)?;
            if inode.mode & 0xf000 != 0xa000 {
                at = found;
                continue;
            }
            links += 1;
            if links > 8 {
                return Err(Error::damaged("too many symbolic links"));
            }
            // A short target lives in the block map itself.
            let target = if inode.size < 60 {
                inode.map[..inode.size as usize].to_vec()
            } else {
                self.data(&inode, 4096)?
            };
            let target = String::from_utf8(target).map_err(|_| damaged())?;
            if target.starts_with('/') {
                at = ROOT;
            }
            parts.extend(
                target
                    .split('/')
                    .rev()
                    .filter(|p| !p.is_empty())
                    .map(String::from),
            );
        }
        let inode = self.inode(at)?;
        if inode.mode & 0xf000 != 0x8000 {
            return Err(Error::damaged("not a regular file"));
        }
        self.data(&inode, limit)
    }
}
