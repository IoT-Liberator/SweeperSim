// SPDX-License-Identifier: MIT OR Apache-2.0
//! The flash image behind the eMMC card: one open file, by sector.

use std::fs::File;
use std::io::{Read, Seek, SeekFrom, Write};
use std::path::Path;
use sweepersim_error::Error;

pub const SECTOR: usize = 512;

pub struct Disk {
    file: File,
    sectors: u64,
}

impl Disk {
    pub fn open(path: &Path, writable: bool) -> Result<Self, Error> {
        let failed = |e: std::io::Error| {
            let sentence = format!("cannot open the flash image {}: {e}", path.display());
            Error::io(sentence, e)
        };
        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(writable)
            .open(path)
            .map_err(failed)?;
        let sectors = file.metadata().map_err(failed)?.len() / SECTOR as u64;
        Ok(Self { file, sectors })
    }

    /// Whole sectors of the image.
    pub fn sectors(&self) -> u64 {
        self.sectors
    }

    fn seek(&mut self, sector: u64, bytes: usize) -> std::io::Result<()> {
        let count = (bytes / SECTOR) as u64;
        if bytes % SECTOR != 0
            || sector
                .checked_add(count)
                .is_none_or(|end| end > self.sectors)
        {
            return Err(std::io::Error::other(format!(
                "access beyond the image: sector {sector}, {bytes} bytes"
            )));
        }
        self.file
            .seek(SeekFrom::Start(sector * SECTOR as u64))
            .map(drop)
    }

    pub fn read(&mut self, sector: u64, buffer: &mut [u8]) -> std::io::Result<()> {
        self.seek(sector, buffer.len())?;
        self.file.read_exact(buffer)
    }

    pub fn write(&mut self, sector: u64, data: &[u8]) -> std::io::Result<()> {
        self.seek(sector, data.len())?;
        self.file.write_all(data)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::TempDir;

    #[test]
    fn writes_go_into_the_file_and_stay_inside_it() {
        let dir = TempDir::new();
        let image = dir.file("disk.img", &[1; 4 * SECTOR]);
        let mut disk = Disk::open(&image, true).unwrap();
        disk.write(1, &[2; SECTOR]).unwrap();
        assert!(disk.write(3, &[0; 2 * SECTOR]).is_err());
        let bytes = std::fs::read(&image).unwrap();
        assert_eq!(
            (bytes.len(), bytes[0], bytes[SECTOR], bytes[2 * SECTOR]),
            (4 * SECTOR, 1, 2, 1)
        );
        let mut read_only = std::fs::metadata(&image).unwrap().permissions();
        read_only.set_readonly(true);
        std::fs::set_permissions(&image, read_only).unwrap();
        assert!(Disk::open(&image, true)
            .err()
            .unwrap()
            .to_string()
            .contains("denied"));
    }
}
