// SPDX-License-Identifier: MIT OR Apache-2.0
//! What a boot loader takes from a whole-disk image: the kernel, the board
//! description and the command line, all found by structure.
//!
//! - the partition table (MBR and its extended chain), numbered as Linux does;
//! - the U-Boot environment: the Allwinner partition named `env`, or else the
//!   partition that starts with a valid environment;
//! - its `bootcmd`, of which `run`, `setenv`, `ext4load` and `bootz` are
//!   followed;
//! - the kernel and, if `bootz` names one, a device tree, read from ext4;
//! - without a device tree, the Allwinner board script (FEX) appended to
//!   U-Boot in the boot area.
//!
//! No Boot ROM and no U-Boot code runs.

use sweepersim_error::{Context, Error};
/// Makes synthetic images for the tests.
#[cfg(test)]
mod build;
pub mod ext4;

use crate::disk::{Disk, SECTOR};
use std::collections::BTreeMap;

/// Where Allwinner images keep their own partition table.
const SUNXI_TABLE_SECTOR: u64 = 40960;
/// Where the Allwinner boot ROM's loader finds U-Boot on a card, and its copy.
const UBOOT_SECTORS: [u64; 2] = [38192, 32800];
const ENV_SIZES: [usize; 6] = [0x20000, 0x10000, 0x8000, 0x4000, 0x2000, 0x1000];
const FILE_LIMIT: u64 = 32 << 20;
/// More commands than any boot script runs.
const COMMAND_LIMIT: u32 = 1000;
/// Where a compressed kernel unpacks to the address the board expects it at.
const KERNEL_ADDRESS: u32 = 0x4000_8000;
/// Where U-Boot leaves the board script for a vendor kernel.
pub const FEX_ADDRESS: u32 = 0x4300_0000;

#[derive(Debug, PartialEq, Eq)]
pub enum Description {
    /// The Allwinner board script, for a vendor kernel booted with ATAGs.
    Fex(Vec<u8>),
    /// A flattened device tree and the address the boot command gives it.
    Dtb { blob: Vec<u8>, address: u32 },
}

#[derive(Debug)]
pub struct Boot {
    pub kernel: Vec<u8>,
    pub kernel_address: u32,
    pub description: Description,
    pub command_line: String,
}

/// A partition, numbered from 1 as in `mmcblk0pN`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Partition {
    pub number: u32,
    pub start: u64,
    pub sectors: u64,
}

fn le32(bytes: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(bytes[at..at + 4].try_into().expect("four bytes"))
}

fn read(disk: &mut Disk, sector: u64, bytes: usize) -> Result<Vec<u8>, Error> {
    let mut buffer = vec![0; bytes.div_ceil(SECTOR) * SECTOR];
    disk.read(sector, &mut buffer).context("flash image")?;
    buffer.truncate(bytes);
    Ok(buffer)
}

pub fn partitions(disk: &mut Disk) -> Result<Vec<Partition>, Error> {
    let table = read(disk, 0, SECTOR)?;
    if table[510..] != [0x55, 0xaa] {
        return Err(Error::damaged("flash image: no partition table in the first sector (a whole-disk image is needed, not one partition)"));
    }
    let entry = |sector: &[u8], i: usize| {
        let at = 446 + 16 * i;
        (
            sector[at + 4],
            u64::from(le32(sector, at + 8)),
            u64::from(le32(sector, at + 12)),
        )
    };
    let extended = |kind: u8| matches!(kind, 0x05 | 0x0f | 0x85);
    let mut found = Vec::new();
    let mut chain = None;
    for i in 0..4 {
        let (kind, start, sectors) = entry(&table, i);
        if extended(kind) {
            chain = Some(start);
        } else if kind != 0 && sectors != 0 {
            found.push(Partition {
                number: i as u32 + 1,
                start,
                sectors,
            });
        }
    }
    if let Some(base) = chain {
        let mut at = base;
        for number in 5..64 {
            let record = read(disk, at, SECTOR)?;
            if record[510..] != [0x55, 0xaa] {
                break;
            }
            let (kind, start, sectors) = entry(&record, 0);
            if kind != 0 && sectors != 0 {
                found.push(Partition {
                    number,
                    start: at + start,
                    sectors,
                });
            }
            let (next_kind, next, _) = entry(&record, 1);
            if !extended(next_kind) || next == 0 {
                break;
            }
            at = base + next;
        }
    }
    Ok(found)
}

/// `(name, first sector)` of each entry of the Allwinner table, if there is one.
fn sunxi_table(disk: &mut Disk) -> Result<Vec<(String, u64)>, Error> {
    if disk.sectors() < SUNXI_TABLE_SECTOR + 32 {
        return Ok(Vec::new());
    }
    let table = read(disk, SUNXI_TABLE_SECTOR, 16 << 10)?;
    if &table[8..16] != b"softw411" {
        return Ok(Vec::new());
    }
    let count = (le32(&table, 24) as usize).min(120);
    Ok((0..count)
        .map(|i| {
            let at = 32 + 128 * i;
            let name = table[at + 32..at + 48]
                .split(|&b| b == 0)
                .next()
                .unwrap_or_default();
            (
                String::from_utf8_lossy(name).into_owned(),
                SUNXI_TABLE_SECTOR + u64::from(le32(&table, at + 4)),
            )
        })
        .collect())
}

pub(crate) fn crc32(bytes: &[u8]) -> u32 {
    !bytes.iter().fold(!0u32, |crc, &byte| {
        (0..8).fold(crc ^ u32::from(byte), |c, _| {
            (c >> 1) ^ (0xedb8_8320 & 0u32.wrapping_sub(c & 1))
        })
    })
}

type Environment = BTreeMap<String, String>;

fn environment_at(disk: &mut Disk, sector: u64) -> Option<Environment> {
    let available = disk
        .sectors()
        .checked_sub(sector)?
        .saturating_mul(SECTOR as u64);
    ENV_SIZES
        .iter()
        .filter(|&&size| size as u64 <= available)
        .find_map(|&size| {
            let block = read(disk, sector, size).ok()?;
            (le32(&block, 0) == crc32(&block[4..])).then(|| {
                block[4..]
                    .split(|&b| b == 0)
                    .take_while(|entry| !entry.is_empty())
                    .filter_map(|entry| {
                        let (name, value) = std::str::from_utf8(entry).ok()?.split_once('=')?;
                        Some((name.to_string(), value.to_string()))
                    })
                    .collect()
            })
        })
}

fn environment(
    disk: &mut Disk,
    partitions: &[Partition],
    table: &[(String, u64)],
) -> Result<Environment, Error> {
    let named = table
        .iter()
        .find(|(name, _)| name == "env")
        .map(|&(_, start)| start);
    named
        .into_iter()
        .chain(partitions.iter().map(|p| p.start))
        .find_map(|start| environment_at(disk, start))
        .ok_or_else(|| {
            Error::damaged(
                "flash image: no partition holds a U-Boot environment with a valid checksum",
            )
        })
}

/// `${name}` replaced by its value, or by nothing.
fn expand(text: &str, environment: &Environment) -> String {
    let mut out = String::new();
    let mut rest = text;
    while let Some(at) = rest.find("${") {
        let Some(end) = rest[at..].find('}') else {
            break;
        };
        out.push_str(&rest[..at]);
        if let Some(value) = environment.get(&rest[at + 2..at + end]) {
            out.push_str(value);
        }
        rest = &rest[at + end + 1..];
    }
    out.push_str(rest);
    out
}

#[derive(Default)]
struct Script {
    /// `(partition, address, path)` of each file the command loads.
    loads: Vec<(u32, u32, String)>,
    /// Kernel address and device tree address.
    boot: Option<(u32, Option<u32>)>,
    commands: u32,
}

fn hex(word: &str) -> Result<u32, Error> {
    u32::from_str_radix(word.trim_start_matches("0x"), 16).map_err(|_| {
        Error::damaged(format!(
            "flash image: bootcmd has no hexadecimal address at \"{word}\""
        ))
    })
}

fn run(
    commands: &str,
    environment: &mut Environment,
    script: &mut Script,
    depth: u8,
) -> Result<(), Error> {
    if depth > 8 {
        return Err(Error::damaged("flash image: bootcmd runs itself"));
    }
    for command in commands.split(';') {
        if script.boot.is_some() {
            break;
        }
        script.commands += 1;
        if script.commands > COMMAND_LIMIT {
            return Err(Error::damaged(
                "flash image: bootcmd runs too many commands",
            ));
        }
        let command = expand(command, environment);
        let words: Vec<&str> = command.split_whitespace().collect();
        match words.as_slice() {
            [] => {}
            ["run", names @ ..] => {
                for name in names {
                    let value = environment.get(*name).cloned().ok_or_else(|| {
                        Error::damaged(format!(
                            "flash image: bootcmd runs the missing variable {name}"
                        ))
                    })?;
                    run(&value, environment, script, depth + 1)?;
                }
            }
            ["setenv", name] => {
                environment.remove(*name);
            }
            ["setenv", name, value @ ..] => {
                environment.insert((*name).to_string(), value.join(" "));
            }
            ["ext4load" | "load", "mmc", device, address, path] => {
                let partition = device
                    .split_once(':')
                    .and_then(|(_, p)| p.parse().ok())
                    .ok_or_else(|| {
                        Error::damaged(
                            "flash image: ext4load names no partition as device:partition",
                        )
                    })?;
                script
                    .loads
                    .push((partition, hex(address)?, (*path).to_string()));
            }
            ["bootz", kernel, rest @ ..] => {
                let tree = match rest {
                    [] | [_] => None,
                    [_, tree, ..] => Some(hex(tree)?),
                };
                script.boot = Some((hex(kernel)?, tree));
            }
            [other, ..] => {
                return Err(Error::damaged(format!(
                    "flash image: the loader does not know the U-Boot command \"{other}\""
                )))
            }
        }
    }
    Ok(())
}

/// The board script appended to U-Boot: its header gives a section count
/// and its own length, and U-Boot's header where it starts.
fn board_script(disk: &mut Disk) -> Result<Vec<u8>, Error> {
    for sector in UBOOT_SECTORS {
        if sector + 1 > disk.sectors() {
            continue;
        }
        let header = read(disk, sector, SECTOR)?;
        if &header[4..10] != b"uboot\0" {
            continue;
        }
        let (whole, loader) = (le32(&header, 20), le32(&header, 24));
        let room = whole
            .checked_sub(loader)
            .filter(|&r| loader % 512 == 0 && whole <= 4 << 20 && r >= 16);
        let Some(room) = room else { continue };
        let start = sector + u64::from(loader / 512);
        let head = read(disk, start, 16)?;
        let (sections, length) = (le32(&head, 0), le32(&head, 4));
        if (1..=4096).contains(&sections)
            && length <= room
            && u64::from(length) >= 16 + 40 * u64::from(sections)
        {
            return read(disk, start, length as usize);
        }
    }
    Err(Error::damaged("flash image: the boot command gives no device tree and there is no U-Boot with a board script in the boot area"))
}

/// Put `command_line` into `/chosen/bootargs` of a device tree, as U-Boot does.
pub fn set_command_line(blob: &[u8], command_line: &str) -> Result<Vec<u8>, Error> {
    let bad = || Error::damaged("flash image: invalid device tree");
    let word = |at: usize| -> Result<usize, Error> {
        let bytes = blob.get(at..at + 4).ok_or_else(bad)?;
        Ok(u32::from_be_bytes(bytes.try_into().expect("four bytes")) as usize)
    };
    if word(0)? != 0xd00d_feed {
        return Err(bad());
    }
    let (structure, strings, strings_len, structure_len) =
        (word(8)?, word(12)?, word(32)?, word(36)?);
    let names = blob.get(strings..strings + strings_len).ok_or_else(bad)?;
    let mut new_names = names.to_vec();
    let found = names
        .split(|&b| b == 0)
        .scan(0, |at, name| {
            let here = *at;
            *at += name.len() + 1;
            Some((here, name))
        })
        .find(|(_, name)| *name == b"bootargs");
    let name_at = found.map_or_else(
        || {
            new_names.extend_from_slice(b"bootargs\0");
            names.len()
        },
        |(at, _)| at,
    );

    let mut property = Vec::new();
    for value in [3, command_line.len() as u32 + 1, name_at as u32] {
        property.extend_from_slice(&value.to_be_bytes());
    }
    property.extend_from_slice(command_line.as_bytes());
    property.resize((property.len() + 4) & !3, 0);

    let body = blob
        .get(structure..structure + structure_len)
        .ok_or_else(bad)?;
    let mut out = Vec::new();
    let (mut at, mut depth, mut chosen, mut placed) = (0, 0, false, false);
    while at + 4 <= body.len() {
        let token = word(structure + at)?;
        let size = match token {
            1 => {
                let end = body[at + 4..]
                    .iter()
                    .position(|&b| b == 0)
                    .ok_or_else(bad)?;
                depth += 1;
                if depth == 2 {
                    chosen = &body[at + 4..at + 4 + end] == b"chosen";
                }
                4 + ((end + 4) & !3)
            }
            3 => 12 + ((word(structure + at + 4)? + 3) & !3),
            2 | 4 | 9 => 4,
            _ => return Err(bad()),
        };
        let old = chosen && depth == 2 && token == 3 && word(structure + at + 8)? == name_at;
        if !old {
            out.extend_from_slice(body.get(at..at + size).ok_or_else(bad)?);
        }
        // Properties come first in a node: place ours right after its name.
        if chosen && depth == 2 && token == 1 {
            out.extend_from_slice(&property);
            placed = true;
        }
        if token == 2 {
            if depth == 2 {
                chosen = false;
            }
            depth -= 1;
        }
        at += size;
    }
    if !placed {
        return Err(Error::damaged(
            "flash image: the device tree has no /chosen node",
        ));
    }
    // Header, memory reservations, structure, strings.
    let mut tree = blob.get(..structure).ok_or_else(bad)?.to_vec();
    tree.extend_from_slice(&out);
    let new_strings = tree.len();
    tree.extend_from_slice(&new_names);
    let total = tree.len();
    for (at, value) in [
        (4, total),
        (12, new_strings),
        (32, new_names.len()),
        (36, out.len()),
    ] {
        tree[at..at + 4].copy_from_slice(&(value as u32).to_be_bytes());
    }
    Ok(tree)
}

pub fn load(disk: &mut Disk) -> Result<Boot, Error> {
    let partitions = partitions(disk)?;
    let table = sunxi_table(disk)?;
    let mut environment = environment(disk, &partitions, &table)?;
    if !environment.contains_key("partitions") {
        // U-Boot builds this from the Allwinner table for the command line.
        let names: Vec<String> = table
            .iter()
            .filter_map(|(name, start)| {
                let number = partitions.iter().find(|p| p.start == *start)?.number;
                Some(format!("{name}@mmcblk0p{number}"))
            })
            .collect();
        if !names.is_empty() {
            environment.insert("partitions".into(), names.join(":"));
        }
    }
    let command = environment
        .get("bootcmd")
        .cloned()
        .ok_or_else(|| Error::damaged("flash image: the environment has no bootcmd"))?;
    let mut script = Script::default();
    run(&command, &mut environment, &mut script, 0)?;
    let (kernel_address, tree_address) = script
        .boot
        .ok_or_else(|| Error::damaged("flash image: bootcmd reaches no bootz"))?;
    if kernel_address != KERNEL_ADDRESS {
        return Err(Error::damaged(format!("flash image: bootz must name the kernel at {KERNEL_ADDRESS:#x}, not {kernel_address:#x}")));
    }
    let loaded = |disk: &mut Disk, address: u32| -> Result<Vec<u8>, Error> {
        let (number, _, path) = script
            .loads
            .iter()
            .rev()
            .find(|(_, at, _)| *at == address)
            .ok_or_else(|| {
                Error::damaged(format!(
                    "flash image: bootcmd boots {address:#x} but loads no file there"
                ))
            })?;
        let partition = *partitions
            .iter()
            .find(|p| p.number == *number)
            .ok_or_else(|| Error::damaged(format!("flash image: no partition {number}")))?;
        let mut fs = ext4::Ext4::open(disk, partition.start)
            .context(format!("flash image, partition {number}"))?;
        fs.read_file(path, FILE_LIMIT)
            .context(format!("flash image, partition {number}, {path}"))
    };
    let kernel = loaded(disk, kernel_address)?;
    let command_line = environment.get("bootargs").cloned().unwrap_or_default();
    let description = match tree_address {
        Some(address) => {
            let blob = set_command_line(&loaded(disk, address)?, &command_line)?;
            Description::Dtb { blob, address }
        }
        None => Description::Fex(board_script(disk)?),
    };
    Ok(Boot {
        kernel,
        kernel_address,
        description,
        command_line,
    })
}

/// The boot parameter list of a kernel without a device tree: one core's
/// flags, all of RAM and the command line.
pub fn atags(command_line: &str, ram: u32, ram_size: u32) -> Vec<u8> {
    let mut words: Vec<u32> = vec![5, 0x5441_0001, 1, 4096, 0, 4, 0x5441_0002, ram_size, ram];
    let mut text = command_line.as_bytes().to_vec();
    text.resize((text.len() + 4) & !3, 0);
    words.extend([2 + text.len() as u32 / 4, 0x5441_0009]);
    let mut list: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    list.extend_from_slice(&text);
    list.extend_from_slice(&[0; 8]);
    list
}

#[cfg(test)]
mod tests;
