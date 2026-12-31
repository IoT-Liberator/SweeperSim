// SPDX-License-Identifier: Apache-2.0
//! The flash translation layer Rockchip's RK3308 kernel keeps on parallel
//! NAND: what a logical disk image looks like on the raw chip.
//!
//! An FTL block is two physical blocks, an FTL page their two 2 KiB pages of
//! the same number, and a superblock two FTL blocks. The first four
//! superblocks belong to the boot loader and the last 24 to the layer itself.
//!
//! The raw file holds the chip's pages in order, each its data followed by its
//! spare area, erased bytes `FF`. Of the spare area the layer owns four bytes
//! for each KiB of data, past the bad block mark; the controller's ECC bytes
//! are not part of the file.
//!
//! [`write`] and [`read`] share only [`Geometry`], so that each checks the
//! other against the format.

mod reader;
mod writer;

pub use reader::{read, Report};
pub use writer::write;

/// The bytes of a page's data.
pub const DATA: usize = 2048;
/// A page with its spare area.
pub const PAGE: usize = DATA + 64;

#[derive(Clone, Copy, Debug)]
pub struct Geometry {
    /// Pages of a physical block.
    pub pages: u32,
    pub superblocks: u32,
    /// Superblocks of the data area that hold no part of the logical disk.
    pub reserve: u32,
}

impl Geometry {
    /// The 256 MiB chip 98 DA 90 15 F6 16.
    pub const RK3308_256MIB: Self = Self {
        pages: 64,
        superblocks: 512,
        reserve: 51,
    };

    pub fn logical_bytes(self) -> u64 {
        let superblocks = self.superblocks - 24 - self.reserve;
        u64::from(superblocks) * 2 * u64::from(self.pages) * 4096
    }

    pub fn raw_bytes(self) -> u64 {
        u64::from(self.superblocks) * 4 * u64::from(self.pages) * PAGE as u64
    }
}
