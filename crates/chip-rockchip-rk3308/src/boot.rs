// SPDX-License-Identifier: MIT OR Apache-2.0
//! What the boot loader takes from the board's logical disk for the kernel: the
//! `boot` partition of its GUID partition table holds an Android boot image,
//! whose second stage is a Rockchip resource image with the device tree.

use crate::lz4;
use std::borrow::Cow;
use sweepersim_error::Error;

const SECTOR: usize = 512;
const PARTITION: &str = "boot";
const TREE: &str = "rk-kernel.dtb";

/// The arm64 `Image` and the device tree it boots with.
#[derive(Debug, PartialEq, Eq)]
pub struct Boot<'a> {
    /// Unpacked, where the image holds it in an LZ4 frame.
    pub kernel: Cow<'a, [u8]>,
    pub tree: &'a [u8],
}

fn bytes(of: &[u8], at: usize, length: usize) -> Result<&[u8], Error> {
    at.checked_add(length)
        .and_then(|end| of.get(at..end))
        .ok_or_else(|| Error::damaged("flash image: a part of the boot partition is cut short"))
}

fn le32(of: &[u8], at: usize) -> Result<usize, Error> {
    bytes(of, at, 4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize)
}

fn le64(of: &[u8], at: usize) -> Result<usize, Error> {
    let (low, high) = (le32(of, at)?, le32(of, at + 4)?);
    Ok((high << 32) | low)
}

fn partition(disk: &[u8]) -> Result<&[u8], Error> {
    let header = bytes(disk, SECTOR, 92)?;
    if &header[..8] != b"EFI PART" {
        return Err(Error::damaged("flash image: no partition table"));
    }
    let table = le64(header, 72)?.saturating_mul(SECTOR);
    let (count, size) = (le32(header, 80)?.min(256), le32(header, 84)?);
    for n in 0..count {
        let entry = bytes(disk, table.saturating_add(n.saturating_mul(size)), 128)?;
        let name = entry[56..]
            .chunks(2)
            .map(|c| u16::from_le_bytes([c[0], c[1]]));
        if name.take_while(|&c| c != 0).eq(PARTITION.encode_utf16()) {
            let (first, last) = (le64(entry, 32)?, le64(entry, 40)?);
            let length = last.saturating_sub(first).saturating_add(1);
            return bytes(
                disk,
                first.saturating_mul(SECTOR),
                length.saturating_mul(SECTOR),
            );
        }
    }
    Err(Error::damaged(format!(
        "flash image: no partition {PARTITION}"
    )))
}

/// A file of a resource image.
fn resource<'a>(image: &'a [u8], wanted: &str) -> Result<&'a [u8], Error> {
    if image.get(..4) != Some(b"RSCE") {
        return Err(Error::damaged(
            "flash image: the boot image has no resources",
        ));
    }
    // Header: table offset and entry size in blocks of 512, then the count.
    let header = bytes(image, 0, 16)?;
    let (table, entry) = (usize::from(header[9]), usize::from(header[10]));
    for n in 0..le32(header, 12)?.min(256) {
        let e = bytes(image, (table + n * entry) * SECTOR, SECTOR)?;
        if &e[..4] != b"ENTR" {
            break;
        }
        let name = e[4..260].split(|&b| b == 0).next().unwrap_or_default();
        if name == wanted.as_bytes() {
            return bytes(image, le32(e, 260)?.saturating_mul(SECTOR), le32(e, 264)?);
        }
    }
    Err(Error::damaged(format!(
        "flash image: the resources have no {wanted}"
    )))
}

fn kernel(stored: &[u8], memory: usize) -> Result<Cow<'_, [u8]>, Error> {
    if !stored.starts_with(&lz4::MAGIC) {
        return Ok(Cow::Borrowed(stored));
    }
    lz4::frame(stored, memory)
        .map(Cow::Owned)
        .map_err(|e| Error::damaged(format!("flash image: the packed kernel: {e}")))
}

/// What the board with `memory` bytes of memory boots from `disk`.
pub fn read(disk: &[u8], memory: usize) -> Result<Boot<'_>, Error> {
    let boot = partition(disk)?;
    if boot.get(..8) != Some(b"ANDROID!") {
        return Err(Error::damaged(
            "flash image: the boot partition holds no boot image",
        ));
    }
    let page = le32(boot, 36)?;
    if page == 0 {
        return Err(Error::damaged(
            "flash image: the boot image has no page size",
        ));
    }
    let (kernel_size, ramdisk_size, second_size) =
        (le32(boot, 8)?, le32(boot, 16)?, le32(boot, 24)?);
    let ramdisk_at = page + kernel_size.next_multiple_of(page);
    let second_at = ramdisk_at + ramdisk_size.next_multiple_of(page);
    Ok(Boot {
        kernel: kernel(bytes(boot, page, kernel_size)?, memory)?,
        tree: resource(bytes(boot, second_at, second_size)?, TREE)?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A disk with a `boot` partition from sector 4 that holds a kernel, a RAM
    /// disk and resources with a tree.
    fn disk() -> Vec<u8> {
        let mut disk = vec![0u8; 64 * SECTOR];
        disk[512..520].copy_from_slice(b"EFI PART");
        disk[512 + 72] = 2;
        disk[512 + 80] = 1;
        disk[512 + 84] = 128;
        let entry = 1024;
        disk[entry + 32] = 4;
        disk[entry + 40] = 63;
        for (i, c) in b"boot".iter().enumerate() {
            disk[entry + 56 + 2 * i] = *c;
        }
        let boot = 4 * SECTOR;
        let page = 2048;
        disk[boot..boot + 8].copy_from_slice(b"ANDROID!");
        disk[boot + 8] = 6;
        disk[boot + 16] = 1;
        disk[boot + 24..boot + 28].copy_from_slice(&1540u32.to_le_bytes());
        disk[boot + 36..boot + 40].copy_from_slice(&(page as u32).to_le_bytes());
        disk[boot + page..boot + page + 6].copy_from_slice(b"kernel");
        let second = boot + 3 * page;
        disk[second..second + 4].copy_from_slice(b"RSCE");
        disk[second + 9] = 1;
        disk[second + 10] = 1;
        disk[second + 12] = 1;
        let e = second + SECTOR;
        disk[e..e + 4].copy_from_slice(b"ENTR");
        disk[e + 4..e + 4 + TREE.len()].copy_from_slice(TREE.as_bytes());
        disk[e + 260] = 2;
        disk[e + 264] = 4;
        disk[second + 2 * SECTOR..second + 2 * SECTOR + 4].copy_from_slice(b"tree");
        disk
    }

    #[test]
    fn the_kernel_and_its_tree_come_from_the_boot_partition() {
        assert_eq!(
            read(&disk(), 1 << 20).unwrap(),
            (Boot {
                kernel: Cow::Borrowed(&b"kernel"[..]),
                tree: b"tree"
            })
        );
    }

    #[test]
    fn a_changed_disk_is_refused_or_read() {
        sweepersim_mutated_input::Fuzz::new("partitions of the logical disk").run(
            &[&disk()],
            |input| {
                let _ = read(input, 1 << 20);
            },
        );
    }

    #[test]
    fn a_disk_without_them_says_what_is_missing() {
        assert_eq!(
            read(&[0; 4096], 1 << 20).unwrap_err().to_string(),
            "flash image: no partition table"
        );
        let mut cut = disk();
        cut.truncate(4 * SECTOR + 3000);
        assert!(read(&cut, 1 << 20)
            .unwrap_err()
            .to_string()
            .contains("cut short"));
    }
}
