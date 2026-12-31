// SPDX-License-Identifier: MIT OR Apache-2.0
//! Writing a small eMMC image: two partitions, a U-Boot environment and an
//! ext4 file system, for tests; no vendor layout is reproduced.

use super::crc32;
use crate::disk::SECTOR;
use std::collections::BTreeMap;
use sweepersim_error::Error;

const BLOCK: usize = 4096;
const ENV_START: usize = 2048;
const ENV_BYTES: usize = 0x20000;
const ROOT_START: usize = 4096;
const INODES: usize = 256;
const INODE_SIZE: usize = 256;
const INODE_TABLE: usize = 4;
/// One block group.
const MAX_BLOCKS: usize = 8 * BLOCK;

/// A file system under construction: paths, their mode and content.
#[derive(Default)]
pub struct Tree(BTreeMap<String, Node>);

enum Node {
    Directory,
    File { mode: u16, data: Vec<u8> },
    Link(String),
}

impl Tree {
    fn parents(&mut self, path: &str) -> String {
        let path = path.trim_matches('/').to_string();
        for (at, _) in path.match_indices('/') {
            self.0
                .entry(path[..at].to_string())
                .or_insert(Node::Directory);
        }
        path
    }

    pub fn directory(&mut self, path: &str) -> &mut Self {
        let path = self.parents(path);
        self.0.entry(path).or_insert(Node::Directory);
        self
    }

    pub fn file(&mut self, path: &str, mode: u16, data: Vec<u8>) -> &mut Self {
        let path = self.parents(path);
        self.0.insert(path, Node::File { mode, data });
        self
    }

    /// A symbolic link with a target shorter than 60 bytes.
    pub fn link(&mut self, path: &str, target: &str) -> &mut Self {
        let path = self.parents(path);
        self.0.insert(path, Node::Link(target.to_string()));
        self
    }
}

fn put16(b: &mut [u8], at: usize, v: u16) {
    b[at..at + 2].copy_from_slice(&v.to_le_bytes());
}

fn put32(b: &mut [u8], at: usize, v: u32) {
    b[at..at + 4].copy_from_slice(&v.to_le_bytes());
}

struct Volume {
    bytes: Vec<u8>,
    next_block: usize,
}

impl Volume {
    /// Contiguous blocks holding `data`; returns the first.
    fn store(&mut self, data: &[u8]) -> Result<usize, Error> {
        let first = self.next_block;
        let end = (first * BLOCK)
            .checked_add(data.len())
            .filter(|&e| e <= self.bytes.len())
            .ok_or_else(|| Error::damaged("the files do not fit in the root partition"))?;
        self.bytes[first * BLOCK..end].copy_from_slice(data);
        self.next_block = first + data.len().div_ceil(BLOCK);
        Ok(first)
    }

    fn inode(
        &mut self,
        number: usize,
        mode: u16,
        links: u16,
        data: &[u8],
        inline: bool,
    ) -> Result<(), Error> {
        let at = INODE_TABLE * BLOCK + (number - 1) * INODE_SIZE;
        let mut map = [0u8; 60];
        let mut blocks = 0;
        let mut flags = 0;
        if inline {
            map[..data.len()].copy_from_slice(data);
        } else {
            flags = 0x8_0000;
            blocks = data.len().div_ceil(BLOCK);
            put16(&mut map, 0, 0xf30a);
            put16(&mut map, 4, 4);
            if blocks != 0 {
                let first = self.store(data)?;
                put16(&mut map, 2, 1);
                put16(&mut map, 16, blocks as u16);
                put32(&mut map, 20, first as u32);
            }
        }
        let inode = &mut self.bytes[at..at + INODE_SIZE];
        put16(inode, 0, mode);
        put32(inode, 4, data.len() as u32);
        put16(inode, 26, links);
        put32(inode, 28, (blocks * BLOCK / SECTOR) as u32);
        put32(inode, 32, flags);
        inode[40..100].copy_from_slice(&map);
        put16(inode, 128, 32);
        Ok(())
    }
}

fn dirents(entries: &[(u32, u8, &str)]) -> Result<Vec<u8>, Error> {
    let mut block = vec![0u8; BLOCK];
    let mut at = 0;
    for (i, &(inode, kind, name)) in entries.iter().enumerate() {
        let need = (8 + name.len() + 3) & !3;
        if at + need > BLOCK || name.len() > 255 {
            return Err(Error::damaged("too many names in one directory"));
        }
        let length = if i + 1 == entries.len() {
            BLOCK - at
        } else {
            need
        };
        put32(&mut block, at, inode);
        put16(&mut block, at + 4, length as u16);
        block[at + 6] = name.len() as u8;
        block[at + 7] = kind;
        block[at + 8..at + 8 + name.len()].copy_from_slice(name.as_bytes());
        at += length;
    }
    Ok(block)
}

/// An ext4 file system of `blocks` 4 KiB blocks holding `tree`.
pub fn ext4(tree: &Tree, blocks: usize) -> Result<Vec<u8>, Error> {
    let data_start = INODE_TABLE + INODES * INODE_SIZE / BLOCK;
    if blocks <= data_start || blocks > MAX_BLOCKS {
        return Err(Error::damaged(format!(
            "the root partition must have {} to {MAX_BLOCKS} blocks",
            data_start + 1
        )));
    }
    let mut volume = Volume {
        bytes: vec![0; blocks * BLOCK],
        next_block: data_start,
    };
    // Inode 2 is the root; 1 and 3 to 10 are reserved.
    let mut number: BTreeMap<&str, u32> = BTreeMap::from([("", 2)]);
    for (i, path) in tree.0.keys().enumerate() {
        number.insert(path, 11 + i as u32);
    }
    if 11 + tree.0.len() > INODES {
        return Err(Error::damaged("too many files"));
    }
    let split =
        |path: &'_ str| -> (usize, usize) { path.rfind('/').map_or((0, 0), |at| (at, at + 1)) };
    let mut directories = 0;
    for (&path, &inode) in &number {
        match tree.0.get(path) {
            None | Some(Node::Directory) => {
                directories += 1;
                let (end, _) = split(path);
                let parent = number[&path[..end]];
                let mut entries = vec![(inode, 2, "."), (parent, 2, "..")];
                let mut subdirectories = 0;
                for (child, node) in &tree.0 {
                    let (end, start) = split(child);
                    if child[..end] != *path {
                        continue;
                    }
                    let kind = match node {
                        Node::Directory => {
                            subdirectories += 1;
                            2
                        }
                        Node::File { .. } => 1,
                        Node::Link(_) => 7,
                    };
                    entries.push((number[child.as_str()], kind, &child[start..]));
                }
                volume.inode(
                    inode as usize,
                    0o040755,
                    2 + subdirectories,
                    &dirents(&entries)?,
                    false,
                )?;
            }
            Some(Node::File { mode, data }) => {
                volume.inode(inode as usize, 0o100000 | mode, 1, data, false)?
            }
            Some(Node::Link(target)) => {
                if target.len() >= 60 {
                    return Err(Error::damaged("link target too long"));
                }
                volume.inode(inode as usize, 0o120777, 1, target.as_bytes(), true)?;
            }
        }
    }
    let used_blocks = volume.next_block;
    let used_inodes = 10 + tree.0.len();
    let b = &mut volume.bytes;
    let sb = 1024;
    put32(b, sb, INODES as u32);
    put32(b, sb + 4, blocks as u32);
    put32(b, sb + 12, (blocks - used_blocks) as u32);
    put32(b, sb + 16, (INODES - used_inodes) as u32);
    put32(b, sb + 24, 2); // 4 KiB blocks
    put32(b, sb + 28, 2);
    put32(b, sb + 32, MAX_BLOCKS as u32);
    put32(b, sb + 36, MAX_BLOCKS as u32);
    put32(b, sb + 40, INODES as u32);
    put16(b, sb + 54, 0xffff); // no forced check
    put16(b, sb + 56, 0xef53);
    put16(b, sb + 58, 1); // clean
    put16(b, sb + 60, 1);
    put32(b, sb + 76, 1); // revision 1
    put32(b, sb + 84, 11);
    put16(b, sb + 88, INODE_SIZE as u16);
    put32(b, sb + 96, 0x2 | 0x40); // file types in directories, extents
    b[sb + 104..sb + 120].copy_from_slice(b"SweeperSim image");
    put16(b, sb + 348, 32);
    put16(b, sb + 350, 32);
    let group = BLOCK;
    put32(b, group, 2);
    put32(b, group + 4, 3);
    put32(b, group + 8, INODE_TABLE as u32);
    put16(b, group + 12, (blocks - used_blocks) as u16);
    put16(b, group + 14, (INODES - used_inodes) as u16);
    put16(b, group + 16, directories);
    // Bitmaps; what lies past the end counts as used.
    for (bitmap, used, total) in [(2, used_blocks, blocks), (3, used_inodes, INODES)] {
        for bit in (0..used).chain(total..MAX_BLOCKS) {
            b[bitmap * BLOCK + bit / 8] |= 1 << (bit % 8);
        }
    }
    Ok(volume.bytes)
}

/// A U-Boot environment block with its checksum.
pub fn environment(variables: &[(&str, &str)]) -> Result<Vec<u8>, Error> {
    let mut block = vec![0u8; 4];
    for (name, value) in variables {
        block.extend_from_slice(format!("{name}={value}\0").as_bytes());
    }
    if block.len() >= ENV_BYTES {
        return Err(Error::damaged("the environment is too long"));
    }
    block.resize(ENV_BYTES, 0);
    let crc = crc32(&block[4..]);
    block[..4].copy_from_slice(&crc.to_le_bytes());
    Ok(block)
}

/// A disk with the environment in partition 1 and the tree in partition 2.
pub fn disk(variables: &[(&str, &str)], tree: &Tree, root_blocks: usize) -> Result<Vec<u8>, Error> {
    let root = ext4(tree, root_blocks)?;
    let environment = environment(variables)?;
    let mut image = vec![0u8; ROOT_START * SECTOR + root.len()];
    for (i, (start, sectors)) in [
        (ENV_START, ENV_BYTES / SECTOR),
        (ROOT_START, root.len() / SECTOR),
    ]
    .into_iter()
    .enumerate()
    {
        let at = 446 + 16 * i;
        image[at + 4] = 0x83;
        put32(&mut image, at + 8, start as u32);
        put32(&mut image, at + 12, sectors as u32);
    }
    image[510] = 0x55;
    image[511] = 0xaa;
    image[ENV_START * SECTOR..ENV_START * SECTOR + environment.len()].copy_from_slice(&environment);
    image[ROOT_START * SECTOR..].copy_from_slice(&root);
    Ok(image)
}
