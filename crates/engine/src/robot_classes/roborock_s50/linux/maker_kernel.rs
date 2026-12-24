// SPDX-License-Identifier: Apache-2.0
//! Layout of the maker's kernel: Linux 3.4.39 for sun8i, SMP and PREEMPT (so a
//! spinlock is eight bytes), FLATMEM, no lock debugging. Symbol addresses and
//! field offsets were established by interoperability analysis; the walk of
//! [`super::maps`] gave the same frames as the guest helper for all 630 pages of
//! the five maps.

/// Kernel virtual address of the first RAM byte; lowmem covers all RAM.
pub(super) const LOWMEM: u32 = 0xc000_0000;
/// The kernel's version banner: its length, start and end. Nothing below
/// is trusted unless RAM holds it. The compiler and builder between the
/// two parts are not needed to recognise the build.
pub(super) const BANNER_AT: u32 = 0xc051_006e;
pub(super) const BANNER_LEN: usize = 142;
pub(super) const BANNER_START: &[u8] = b"Linux version 3.4.39 (";
pub(super) const BANNER_END: &[u8] = b") #1 SMP PREEMPT Fri Nov 27 11:26:03 CST 2020\n";
/// `&mem_map`.
pub(super) const MEM_MAP: u32 = 0xc083_ae58;
pub(super) const SHMEM_INODE_OPERATIONS: u32 = 0xc051_a740;
pub(super) const SHMEM_AOPS: u32 = 0xc051_a6c0;

// struct dentry. Fields before `d_iname` are given as distances back from it.
pub(super) const D_HASH_PPREV: u32 = 24;
pub(super) const D_PARENT: u32 = 20;
pub(super) const D_NAME_LEN: u32 = 12;
pub(super) const D_NAME: u32 = 8;
pub(super) const D_INODE: u32 = 4;
/// Offset of `d_iname` from the start of the dentry, and its length.
pub(super) const D_INAME: u32 = 36;
pub(super) const DNAME_INLINE_LEN: usize = 36;

// struct inode; `i_data`, the address_space, is inside it.
pub(super) const I_OP: u32 = 0x10;
pub(super) const I_MAPPING: u32 = 0x18;
pub(super) const I_INO: u32 = 0x1c;
pub(super) const I_SIZE: u32 = 0x58;

// struct address_space and the radix_tree_root inside it.
pub(super) const A_HOST: u32 = 0x00;
pub(super) const A_RNODE: u32 = 0x0c;
pub(super) const A_OPS: u32 = 0x4c;

// struct radix_tree_node, RADIX_TREE_MAP_SHIFT 6.
pub(super) const N_HEIGHT: u32 = 0x00;
pub(super) const N_SLOTS: u32 = 0x10;
pub(super) const MAP_SHIFT: u32 = 6;
pub(super) const INDIRECT: u32 = 1;
pub(super) const EXCEPTIONAL: u32 = 2;

// struct page, 36 bytes in this build.
pub(super) const PAGE_STRUCT: u32 = 36;
pub(super) const PG_FLAGS: u32 = 0;
pub(super) const PG_MAPPING: u32 = 4;
pub(super) const PG_INDEX: u32 = 8;
pub(super) const PG_UPTODATE: u32 = 1 << 3;
