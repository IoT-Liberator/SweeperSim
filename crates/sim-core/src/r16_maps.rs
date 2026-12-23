// SPDX-License-Identifier: Apache-2.0
//! The OEM application's shared-memory maps, read straight from guest RAM.
//!
//! The application keeps its live map in POSIX shared memory: tmpfs files
//! such as `/dev/shm/GridMap` (1024 x 1024 cells) and `/dev/shm/SharedMapInfo`
//! (pose and path). Their bytes are page-cache pages of the guest kernel, and
//! the host owns guest RAM, so it can copy them between two engine runs.
//! Nothing here writes to the guest.
//!
//! Two ways to find the pages:
//!
//! - [`PageCache`], the default, needs no change to the guest. It follows the
//!   guest kernel's own structures: the dentry of the file name, its inode,
//!   the inode's `address_space`, the radix tree of `struct page` pointers and
//!   each page's place in `mem_map`, which is its frame number. The offsets
//!   belong to the OEM kernel image, which is recognised by its banner. The
//!   tree is walked again at every read, so pages that the kernel adds or
//!   migrates later are found where they are now.
//! - [`GuestMaps`], the fallback, reads a table that the guest helper `/mapx`
//!   publishes. It works with any kernel but needs the helper in the image.

const PAGE: usize = 4096;
/// Frame number of the first RAM page (physical 0x4000_0000).
const FIRST_FRAME: usize = 0x4_0000;

/// The application's shared maps, as they are named in /dev/shm.
pub(super) const NAMES: [&str; 5] =
    ["GridMap", "SharedMapInfo", "HistoricalAccessMap", "PersistInfo", "StateChange"];

fn word(bytes: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(bytes.get(at..at + 4)?.try_into().ok()?))
}

fn page(ram: &[u8], frame: u32) -> Option<&[u8]> {
    let at = (frame as usize).checked_sub(FIRST_FRAME)?.checked_mul(PAGE)?;
    ram.get(at..at + PAGE)
}

/// Layout of the OEM kernel: Linux 3.4.39 for sun8i, SMP and PREEMPT (so a
/// spinlock is eight bytes), FLATMEM, no lock debugging. Symbol addresses and
/// field offsets were established by interoperability analysis; the walk
/// below gave the same frames as the guest helper for all 630 pages of the
/// five maps.
mod oem {
    /// Kernel virtual address of the first RAM byte; lowmem covers all RAM.
    pub const LOWMEM: u32 = 0xc000_0000;
    /// The kernel's version banner: its length, start and end. Nothing below
    /// is trusted unless RAM holds it. The compiler and builder between the
    /// two parts are not needed to recognise the build.
    pub const BANNER_AT: u32 = 0xc051_006e;
    pub const BANNER_LEN: usize = 142;
    pub const BANNER_START: &[u8] = b"Linux version 3.4.39 (";
    pub const BANNER_END: &[u8] = b") #1 SMP PREEMPT Fri Nov 27 11:26:03 CST 2020\n";
    /// `&mem_map`.
    pub const MEM_MAP: u32 = 0xc083_ae58;
    pub const SHMEM_INODE_OPERATIONS: u32 = 0xc051_a740;
    pub const SHMEM_AOPS: u32 = 0xc051_a6c0;

    // struct dentry. Fields before `d_iname` are given as distances back from it.
    pub const D_HASH_PPREV: u32 = 24;
    pub const D_PARENT: u32 = 20;
    pub const D_NAME_LEN: u32 = 12;
    pub const D_NAME: u32 = 8;
    pub const D_INODE: u32 = 4;
    /// Offset of `d_iname` from the start of the dentry, and its length.
    pub const D_INAME: u32 = 36;
    pub const DNAME_INLINE_LEN: usize = 36;

    // struct inode; `i_data`, the address_space, is inside it.
    pub const I_OP: u32 = 0x10;
    pub const I_MAPPING: u32 = 0x18;
    pub const I_INO: u32 = 0x1c;
    pub const I_SIZE: u32 = 0x58;

    // struct address_space and the radix_tree_root inside it.
    pub const A_HOST: u32 = 0x00;
    pub const A_RNODE: u32 = 0x0c;
    pub const A_OPS: u32 = 0x4c;

    // struct radix_tree_node, RADIX_TREE_MAP_SHIFT 6.
    pub const N_HEIGHT: u32 = 0x00;
    pub const N_SLOTS: u32 = 0x10;
    pub const MAP_SHIFT: u32 = 6;
    pub const INDIRECT: u32 = 1;
    pub const EXCEPTIONAL: u32 = 2;

    // struct page, 36 bytes in this build.
    pub const PAGE_STRUCT: u32 = 36;
    pub const PG_FLAGS: u32 = 0;
    pub const PG_MAPPING: u32 = 4;
    pub const PG_INDEX: u32 = 8;
    pub const PG_UPTODATE: u32 = 1 << 3;
}

/// Why the page cache gave no copy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Miss {
    /// RAM does not hold the kernel the layout belongs to.
    Kernel,
    /// No live tmpfs file of that name, or not yet.
    Absent,
    /// More than one live tmpfs file of that name.
    Ambiguous,
    /// A page is being filled or migrated at this instant; ask again later.
    Busy,
    /// A page is in swap, not in RAM.
    Swapped,
    /// A pointer, height or back-link the layout does not allow.
    Corrupt,
}

impl Miss {
    pub fn word(self) -> &'static str {
        match self {
            Miss::Kernel => "kernel",
            Miss::Absent => "absent",
            Miss::Ambiguous => "ambiguous",
            Miss::Busy => "busy",
            Miss::Swapped => "swapped",
            Miss::Corrupt => "corrupt",
        }
    }
}

/// One file as the walk found it.
#[derive(Debug, PartialEq, Eq)]
pub(super) struct Walked {
    pub bytes: usize,
    pub inode: u32,
    /// Frame of every page of the file; 0 for a hole, which reads as zeros.
    pub frames: Vec<u32>,
}

impl Walked {
    /// The file's bytes, from the frames found by the walk.
    pub fn copy(&self, ram: &[u8]) -> Option<Vec<u8>> {
        let mut bytes = vec![0u8; self.frames.len() * PAGE];
        for (chunk, &frame) in bytes.chunks_exact_mut(PAGE).zip(&self.frames) {
            if frame != 0 {
                chunk.copy_from_slice(page(ram, frame)?);
            }
        }
        bytes.truncate(self.bytes);
        Some(bytes)
    }

    pub fn resident(&self) -> usize {
        self.frames.iter().filter(|&&frame| frame != 0).count()
    }
}

/// A file whose dentry, inode and address_space hang together.
#[derive(Clone, Copy)]
struct File {
    dentry: u32,
    inode: u32,
    mapping: u32,
    bytes: usize,
}

/// Guest RAM seen through kernel virtual addresses.
struct Kernel<'a> {
    ram: &'a [u8],
}

impl<'a> Kernel<'a> {
    fn new(ram: &'a [u8]) -> Result<Self, Miss> {
        let kernel = Self { ram };
        match kernel.bytes(oem::BANNER_AT, oem::BANNER_LEN) {
            Some(banner) if banner.starts_with(oem::BANNER_START) && banner.ends_with(oem::BANNER_END) => Ok(kernel),
            _ => Err(Miss::Kernel),
        }
    }

    fn bytes(&self, kva: u32, len: usize) -> Option<&'a [u8]> {
        let at = kva.checked_sub(oem::LOWMEM)? as usize;
        self.ram.get(at..at.checked_add(len)?)
    }

    fn word(&self, kva: u32) -> Option<u32> {
        if kva % 4 != 0 {
            return None;
        }
        word(self.bytes(kva, 4)?, 0)
    }

    /// The word `offset` bytes into the structure at `base`.
    fn field(&self, base: u32, offset: u32) -> Option<u32> {
        self.word(base.checked_add(offset)?)
    }

    /// The live tmpfs file whose dentry has its inline name at `name_at`, if
    /// every link checks out: the name points at itself, the dentry is hashed,
    /// its parent is the root of a filesystem, the inode is a shmem inode and
    /// its address_space points back at it.
    fn file(&self, name_at: u32, name: &str) -> Option<File> {
        let text = name.as_bytes();
        let inline = self.bytes(name_at, text.len() + 1)?;
        if &inline[..text.len()] != text || inline[text.len()] != 0 {
            return None;
        }
        let back = |distance: u32| self.word(name_at.checked_sub(distance)?);
        if back(oem::D_NAME)? != name_at || back(oem::D_NAME_LEN)? as usize != text.len() {
            return None;
        }
        let parent = back(oem::D_PARENT)?;
        if back(oem::D_HASH_PPREV)? == 0 || parent == 0 {
            return None;
        }
        // The parent's own d_parent: a filesystem root is its own parent.
        if self.field(parent, oem::D_INAME - oem::D_PARENT)? != parent {
            return None;
        }
        let inode = back(oem::D_INODE)?;
        if inode == 0 || self.field(inode, oem::I_OP)? != oem::SHMEM_INODE_OPERATIONS {
            return None;
        }
        let mapping = self.field(inode, oem::I_MAPPING)?;
        if self.field(mapping, oem::A_HOST)? != inode || self.field(mapping, oem::A_OPS)? != oem::SHMEM_AOPS {
            return None;
        }
        let size = u64::from(self.field(inode, oem::I_SIZE)?)
            | u64::from(self.field(inode, oem::I_SIZE + 4)?) << 32;
        // Larger than guest RAM cannot be a resident map.
        let bytes = usize::try_from(size).ok().filter(|&bytes| bytes <= self.ram.len())?;
        Some(File { dentry: name_at, inode, mapping, bytes })
    }

    /// Every live tmpfs file called `name`. One pass over RAM, comparing the
    /// first word of the name at every word: d_iname is word-aligned.
    fn find(&self, name: &str) -> Vec<File> {
        let text = name.as_bytes();
        if text.len() < 3 || text.len() >= oem::DNAME_INLINE_LEN {
            return Vec::new();
        }
        let mut head = [0u8; 4];
        head[..3].copy_from_slice(&text[..3]);
        head[3] = text.get(3).copied().unwrap_or(0);
        let head = u32::from_le_bytes(head);
        let mut found = Vec::new();
        for (index, chunk) in self.ram.chunks_exact(4).enumerate() {
            if u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]) != head {
                continue;
            }
            let name_at = oem::LOWMEM + (index * 4) as u32;
            if let Some(file) = self.file(name_at, name) {
                found.push(file);
            }
        }
        found
    }

    /// The radix-tree entry at `index`: 0 if there is none.
    fn entry(&self, root: u32, index: u32) -> Result<u32, Miss> {
        if root & oem::INDIRECT == 0 {
            // No node: at most one page, at index 0, held in the root itself.
            return Ok(if index == 0 { root } else { 0 });
        }
        let mut node = root & !oem::INDIRECT;
        let mut height = self.field(node, oem::N_HEIGHT).ok_or(Miss::Corrupt)?;
        if !(1..=6).contains(&height) {
            return Err(Miss::Corrupt);
        }
        let mut shift = (height - 1) * oem::MAP_SHIFT;
        if u64::from(index) >> (shift + oem::MAP_SHIFT) != 0 {
            return Ok(0);
        }
        loop {
            let slot = oem::N_SLOTS + 4 * ((index >> shift) & 63);
            let entry = self.field(node, slot).ok_or(Miss::Corrupt)?;
            height -= 1;
            if height == 0 || entry == 0 {
                return Ok(entry);
            }
            if self.field(entry, oem::N_HEIGHT) != Some(height) {
                return Err(Miss::Corrupt);
            }
            node = entry;
            shift -= oem::MAP_SHIFT;
        }
    }

    /// The frame of every page of `file`, checking each `struct page` against
    /// the address_space and index it is found under.
    fn walk(&self, file: File) -> Result<Walked, Miss> {
        let mem_map = self.word(oem::MEM_MAP).ok_or(Miss::Corrupt)?;
        let root = self.field(file.mapping, oem::A_RNODE).ok_or(Miss::Corrupt)?;
        let pages = file.bytes.div_ceil(PAGE);
        let mut frames = vec![0u32; pages];
        for (index, frame) in frames.iter_mut().enumerate() {
            let index = index as u32;
            let entry = self.entry(root, index)?;
            if entry == 0 {
                continue;
            }
            if entry & oem::EXCEPTIONAL != 0 {
                return Err(Miss::Swapped);
            }
            if entry & oem::INDIRECT != 0 {
                // The kernel's "retry" mark: the tree is being reshaped.
                return Err(Miss::Busy);
            }
            let offset = entry.checked_sub(mem_map).ok_or(Miss::Corrupt)?;
            if offset % oem::PAGE_STRUCT != 0 {
                return Err(Miss::Corrupt);
            }
            let number = FIRST_FRAME as u32 + offset / oem::PAGE_STRUCT;
            if page(self.ram, number).is_none()
                || self.field(entry, oem::PG_MAPPING) != Some(file.mapping)
                || self.field(entry, oem::PG_INDEX) != Some(index)
            {
                return Err(Miss::Corrupt);
            }
            // A page that is not up to date is being zeroed or is the target of
            // a migration whose copy has not happened yet.
            let flags = self.field(entry, oem::PG_FLAGS).ok_or(Miss::Corrupt)?;
            if flags & oem::PG_UPTODATE == 0 {
                return Err(Miss::Busy);
            }
            *frame = number;
        }
        let inode = self.field(file.inode, oem::I_INO).ok_or(Miss::Corrupt)?;
        Ok(Walked { bytes: file.bytes, inode, frames })
    }
}

/// The maps as the guest kernel's page cache holds them. Remembers where each
/// file's dentry was, checks that again before every use, and looks through
/// RAM again only when the check fails.
#[derive(Default)]
pub(super) struct PageCache {
    dentries: Vec<(String, u32)>,
}

impl PageCache {
    /// Where the pages of `name` are right now.
    pub fn walk(&mut self, ram: &[u8], name: &str) -> Result<Walked, Miss> {
        let kernel = Kernel::new(ram)?;
        let known = self.dentries.iter().position(|(known, _)| known == name);
        let cached = known.and_then(|at| kernel.file(self.dentries[at].1, name));
        let file = match cached {
            Some(file) => file,
            None => {
                let found = kernel.find(name);
                let file = match found.as_slice() {
                    [] => return Err(Miss::Absent),
                    [file] => *file,
                    _ => return Err(Miss::Ambiguous),
                };
                match known {
                    Some(at) => self.dentries[at].1 = file.dentry,
                    None => self.dentries.push((name.to_string(), file.dentry)),
                }
                file
            }
        };
        kernel.walk(file)
    }

    /// Copy of `name` as the guest sees it right now.
    pub fn read(&mut self, ram: &[u8], name: &str) -> Result<Vec<u8>, Miss> {
        self.walk(ram, name)?.copy(ram).ok_or(Miss::Corrupt)
    }
}

/// First bytes of the helper's anchor page.
const MAGIC: &[u8; 16] = b"S50MAPX-ANCHOR-1";
/// Offset of the first region record: the header and four table frames.
const RECORDS: usize = 0x38;

/// One shared-memory file: its size and the guest frames that hold it.
pub(super) struct Region {
    pub name: String,
    pub bytes: usize,
    pub inode: u32,
    pub frames: Vec<u32>,
}

/// The table the guest helper `/mapx` published: it maps each file, locks
/// its pages, and writes their frames into a locked table whose first page
/// starts with [`MAGIC`].
pub(super) struct GuestMaps {
    /// RAM offset of the anchor page.
    pub anchor: usize,
    /// Even, and bumped every time the helper rewrites the table.
    pub generation: u32,
    pub regions: Vec<Region>,
}

impl GuestMaps {
    /// Parse the table whose first page is at RAM offset `anchor`. `None`
    /// unless it is complete and consistent: a stale copy of the page, a
    /// table caught while the helper rewrites it, or foreign bytes all fail.
    pub fn at(ram: &[u8], anchor: usize) -> Option<Self> {
        let first = ram.get(anchor..anchor + PAGE)?;
        if &first[..16] != MAGIC || anchor % PAGE != 0 {
            return None;
        }
        let generation = word(first, 0x10)?;
        let own = word(first, 0x14)? as usize;
        let pages = word(first, 0x18)? as usize;
        let used = word(first, 0x1c)? as usize;
        if generation & 1 != 0 || own != FIRST_FRAME + anchor / PAGE || !(1..=4).contains(&pages) {
            return None;
        }
        let mut table = Vec::with_capacity(pages * PAGE);
        for i in 0..pages {
            table.extend_from_slice(page(ram, word(first, 0x28 + 4 * i)?)?);
        }
        if used < RECORDS || used > table.len() || &table[..PAGE] != first {
            return None;
        }
        let sum = table[..used]
            .iter()
            .enumerate()
            .filter(|(i, _)| !(0x10..0x14).contains(i) && !(0x20..0x24).contains(i))
            .fold(0u32, |sum, (_, &byte)| sum.wrapping_add(byte.into()));
        if sum != word(first, 0x20)? {
            return None;
        }
        let mut regions = Vec::new();
        let mut at = RECORDS;
        for _ in 0..word(first, 0x24)? {
            let name = table.get(at..at + 32)?;
            let name = &name[..name.iter().position(|&b| b == 0).unwrap_or(32)];
            let bytes = word(&table, at + 32)? as usize;
            let count = word(&table, at + 36)? as usize;
            let inode = word(&table, at + 40)?;
            at += 44;
            if count != bytes.div_ceil(PAGE) || at + 4 * count > used {
                return None;
            }
            let frames: Option<Vec<u32>> = (0..count).map(|i| word(&table, at + 4 * i)).collect();
            let frames = frames?;
            // Every frame must be RAM; the helper locks them, so none is absent.
            if frames.iter().any(|&frame| page(ram, frame).is_none()) {
                return None;
            }
            at += 4 * count;
            regions.push(Region {
                name: String::from_utf8_lossy(name).into_owned(),
                bytes,
                inode,
                frames,
            });
        }
        Some(Self { anchor, generation, regions })
    }

    /// Look for the anchor at every page of guest RAM. 131,072 comparisons of
    /// sixteen bytes: well under a millisecond.
    pub fn locate(ram: &[u8]) -> Option<Self> {
        (0..ram.len() / PAGE)
            .map(|index| index * PAGE)
            .filter(|&at| &ram[at..at + 16] == MAGIC)
            .find_map(|at| Self::at(ram, at))
    }

    /// The table in `slot`, parsed again if the helper has rewritten it or
    /// looked for if there is none yet.
    pub fn refresh<'a>(slot: &'a mut Option<Self>, ram: &[u8]) -> Option<&'a Self> {
        if !slot.as_ref().is_some_and(|maps| maps.current(ram)) {
            *slot = Self::locate(ram);
        }
        slot.as_ref()
    }

    /// The table is still the one that was parsed.
    pub fn current(&self, ram: &[u8]) -> bool {
        ram.get(self.anchor..self.anchor + 0x14)
            .is_some_and(|head| &head[..16] == MAGIC && word(head, 0x10) == Some(self.generation))
    }

    pub fn region(&self, name: &str) -> Option<&Region> {
        self.regions.iter().find(|region| region.name == name)
    }

    /// Copy of one region as the guest sees it right now.
    pub fn read(&self, ram: &[u8], name: &str) -> Option<Vec<u8>> {
        let region = self.region(name)?;
        let mut bytes = Vec::with_capacity(region.frames.len() * PAGE);
        for &frame in &region.frames {
            bytes.extend_from_slice(page(ram, frame)?);
        }
        bytes.truncate(region.bytes);
        Some(bytes)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A guest RAM of sixteen pages with a table at page 3 that describes one
    /// 5,000-byte region held in pages 9 and 6, in that order.
    fn guest() -> Vec<u8> {
        let mut ram = vec![0u8; 16 * PAGE];
        ram[9 * PAGE..10 * PAGE].fill(0xaa);
        ram[6 * PAGE..7 * PAGE].fill(0xbb);
        let mut table = vec![0u8; PAGE];
        table[..16].copy_from_slice(MAGIC);
        let mut put = |at: usize, value: u32| table[at..at + 4].copy_from_slice(&value.to_le_bytes());
        put(0x10, 2);
        put(0x14, (FIRST_FRAME + 3) as u32);
        put(0x18, 1);
        put(0x1c, (RECORDS + 44 + 8) as u32);
        put(0x24, 1);
        put(0x28, (FIRST_FRAME + 3) as u32);
        put(RECORDS + 32, 5000);
        put(RECORDS + 36, 2);
        put(RECORDS + 40, 77);
        put(RECORDS + 44, (FIRST_FRAME + 9) as u32);
        put(RECORDS + 48, (FIRST_FRAME + 6) as u32);
        table[RECORDS..RECORDS + 7].copy_from_slice(b"GridMap");
        ram[3 * PAGE..4 * PAGE].copy_from_slice(&table);
        seal(&mut ram);
        ram
    }

    /// Recompute the checksum of the table at page 3.
    fn seal(ram: &mut [u8]) {
        let table = &mut ram[3 * PAGE..4 * PAGE];
        table[0x20..0x24].fill(0);
        let sum = table.iter().map(|&b| u32::from(b)).sum::<u32>()
            - table[0x10..0x14].iter().map(|&b| u32::from(b)).sum::<u32>();
        table[0x20..0x24].copy_from_slice(&sum.to_le_bytes());
    }

    #[test]
    fn table_is_found_and_regions_follow_their_frames() {
        let mut ram = guest();
        let maps = GuestMaps::locate(&ram).unwrap();
        assert_eq!((maps.anchor, maps.generation, maps.regions.len()), (3 * PAGE, 2, 1));
        assert_eq!((maps.regions[0].bytes, maps.regions[0].inode), (5000, 77));
        let bytes = maps.read(&ram, "GridMap").unwrap();
        assert_eq!(bytes.len(), 5000);
        assert!(bytes[..PAGE].iter().all(|&b| b == 0xaa) && bytes[PAGE..].iter().all(|&b| b == 0xbb));
        assert!(maps.read(&ram, "Other").is_none());
        // The guest writes; the next read sees it without any new lookup.
        ram[6 * PAGE] = 1;
        assert_eq!(maps.read(&ram, "GridMap").unwrap()[PAGE], 1);
        assert!(maps.current(&ram));
    }

    #[test]
    fn stale_copies_and_half_written_tables_are_rejected() {
        let ram = guest();
        // The same bytes at another page: the frame of the page is not its own.
        let mut copy = ram.clone();
        copy.copy_within(3 * PAGE..4 * PAGE, 12 * PAGE);
        copy[3 * PAGE] = 0;
        assert!(GuestMaps::locate(&copy).is_none());
        // Odd generation: the helper is rewriting the table.
        let mut busy = ram.clone();
        busy[3 * PAGE + 0x10] = 3;
        assert!(GuestMaps::locate(&busy).is_none());
        // A frame outside RAM, with the checksum adjusted to match.
        let mut wild = ram.clone();
        wild[3 * PAGE + RECORDS + 44 + 2] += 1;
        seal(&mut wild);
        assert!(GuestMaps::locate(&wild).is_none());
        // Sealing alone changes nothing: the untouched table still parses.
        let mut same = ram.clone();
        seal(&mut same);
        assert!(GuestMaps::locate(&same).is_some());
        // A changed byte without the checksum.
        let mut torn = ram.clone();
        torn[3 * PAGE + RECORDS + 1] ^= 1;
        assert!(GuestMaps::locate(&torn).is_none());
        // A newer generation invalidates a parsed table.
        let maps = GuestMaps::locate(&ram).unwrap();
        let mut newer = ram;
        newer[3 * PAGE + 0x10] = 4;
        assert!(!maps.current(&newer));
    }

    /// A 16 MiB guest RAM laid out as the OEM kernel lays out its page cache:
    /// banner, `mem_map`, dentries in a tmpfs root, shmem inodes, radix trees.
    struct Fake {
        ram: Vec<u8>,
        next: u32,
        root: u32,
    }

    /// Kernel address of `mem_map[0]` in the fake.
    const MEM_MAP_AT: u32 = oem::LOWMEM + 0x0090_0000;

    impl Fake {
        fn new() -> Self {
            let mut fake = Self { ram: vec![0; 16 << 20], next: oem::LOWMEM + 0x0010_0000, root: 0 };
            let at = (oem::BANNER_AT - oem::LOWMEM) as usize;
            let end = at + oem::BANNER_LEN;
            fake.ram[at..at + oem::BANNER_START.len()].copy_from_slice(oem::BANNER_START);
            fake.ram[end - oem::BANNER_END.len()..end].copy_from_slice(oem::BANNER_END);
            fake.put(oem::MEM_MAP, MEM_MAP_AT);
            fake.root = fake.dentry("/", 0);
            fake.put(fake.root + 16, fake.root);
            fake
        }

        fn put(&mut self, kva: u32, value: u32) {
            let at = (kva - oem::LOWMEM) as usize;
            self.ram[at..at + 4].copy_from_slice(&value.to_le_bytes());
        }

        fn get(&self, kva: u32) -> u32 {
            word(&self.ram, (kva - oem::LOWMEM) as usize).unwrap()
        }

        fn alloc(&mut self, bytes: u32) -> u32 {
            let at = self.next;
            self.next += bytes.next_multiple_of(64);
            at
        }

        /// A hashed dentry named `name` under the tmpfs root; returns the
        /// start of the dentry.
        fn dentry(&mut self, name: &str, inode: u32) -> u32 {
            let dentry = self.alloc(128);
            let name_at = dentry + oem::D_INAME;
            let at = (name_at - oem::LOWMEM) as usize;
            self.ram[at..at + name.len()].copy_from_slice(name.as_bytes());
            self.put(name_at - oem::D_NAME, name_at);
            self.put(name_at - oem::D_NAME_LEN, name.len() as u32);
            self.put(name_at - oem::D_HASH_PPREV, oem::LOWMEM + 0x40);
            self.put(name_at - oem::D_PARENT, self.root);
            self.put(name_at - oem::D_INODE, inode);
            dentry
        }

        fn page_struct(frame: u32) -> u32 {
            MEM_MAP_AT + oem::PAGE_STRUCT * (frame - FIRST_FRAME as u32)
        }

        /// A tmpfs file of `bytes` bytes whose page `index` is in `frame`,
        /// each frame filled with its own number's low byte. Returns the
        /// dentry and the address_space.
        fn file(&mut self, name: &str, ino: u32, bytes: u64, pages: &[(u32, u32)]) -> (u32, u32) {
            let inode = self.alloc(0x200);
            let mapping = inode + 0xd0;
            self.put(inode + oem::I_OP, oem::SHMEM_INODE_OPERATIONS);
            self.put(inode + oem::I_MAPPING, mapping);
            self.put(inode + oem::I_INO, ino);
            self.put(inode + oem::I_SIZE, bytes as u32);
            self.put(inode + oem::I_SIZE + 4, (bytes >> 32) as u32);
            self.put(mapping + oem::A_HOST, inode);
            self.put(mapping + oem::A_OPS, oem::SHMEM_AOPS);
            let mut entries = Vec::new();
            for &(index, frame) in pages {
                let page = Self::page_struct(frame);
                self.put(page + oem::PG_FLAGS, oem::PG_UPTODATE | 0x38_0028);
                self.put(page + oem::PG_MAPPING, mapping);
                self.put(page + oem::PG_INDEX, index);
                let at = (frame as usize - FIRST_FRAME) * PAGE;
                self.ram[at..at + PAGE].fill(frame as u8);
                entries.push((index, page));
            }
            let root = match entries.as_slice() {
                [] => 0,
                [(0, page)] => *page,
                _ => {
                    let top = entries.iter().map(|&(index, _)| index).max().unwrap();
                    let mut height = 1;
                    while u64::from(top) >> (6 * height) != 0 {
                        height += 1;
                    }
                    self.node(height, &entries) | oem::INDIRECT
                }
            };
            self.put(mapping + oem::A_RNODE, root);
            (self.dentry(name, inode), mapping)
        }

        fn node(&mut self, height: u32, entries: &[(u32, u32)]) -> u32 {
            let node = self.alloc(oem::N_SLOTS + 64 * 4 + 24);
            self.put(node + oem::N_HEIGHT, height);
            let shift = (height - 1) * 6;
            for slot in 0..64 {
                let below: Vec<(u32, u32)> =
                    entries.iter().copied().filter(|&(index, _)| (index >> shift) & 63 == slot).collect();
                if below.is_empty() {
                    continue;
                }
                let value = if height == 1 { below[0].1 } else { self.node(height - 1, &below) };
                self.put(node + oem::N_SLOTS + 4 * slot, value);
            }
            node
        }
    }

    /// First frame the tests put file data in: clear of the fake's
    /// structures (1 MiB on), banner, `mem_map` pointer and `mem_map` array.
    const BASE: u32 = FIRST_FRAME as u32 + 0xa00;

    #[test]
    fn page_cache_walk_follows_the_tree_to_each_frame() {
        let mut fake = Fake::new();
        // 70 pages: a tree two levels high. Page 2 was never touched.
        let pages: Vec<(u32, u32)> =
            (0..70).filter(|&index| index != 2).map(|index| (index, BASE + 3 * index)).collect();
        fake.file("SharedMapInfo", 5319, 70 * PAGE as u64 - 100, &pages);
        // A one-page file held in the root itself.
        fake.file("PersistInfo", 5318, 368, &[(0, BASE + 0x200)]);
        let mut cache = PageCache::default();
        let walked = cache.walk(&fake.ram, "SharedMapInfo").unwrap();
        assert_eq!((walked.bytes, walked.inode, walked.frames.len()), (70 * PAGE - 100, 5319, 70));
        assert_eq!(walked.frames[0], BASE);
        assert_eq!(walked.frames[2], 0);
        assert_eq!(walked.frames[69], BASE + 3 * 69);
        assert_eq!(walked.resident(), 69);
        let bytes = cache.read(&fake.ram, "SharedMapInfo").unwrap();
        assert_eq!(bytes.len(), 70 * PAGE - 100);
        assert!(bytes[..PAGE].iter().all(|&b| b == 0x00));
        assert!(bytes[2 * PAGE..3 * PAGE].iter().all(|&b| b == 0), "a hole reads as zeros");
        assert!(bytes[3 * PAGE..4 * PAGE].iter().all(|&b| b == 9));
        let small = cache.read(&fake.ram, "PersistInfo").unwrap();
        assert_eq!(small.len(), 368);
        assert!(small.iter().all(|&b| b == 0x00));
        assert_eq!(cache.walk(&fake.ram, "PersistInfo").unwrap().frames, [BASE + 0x200]);
        assert_eq!(cache.walk(&fake.ram, "GridMap"), Err(Miss::Absent));
    }

    #[test]
    fn page_cache_walk_sees_migration_and_moved_dentries() {
        let mut fake = Fake::new();
        let (dentry, mapping) = fake.file("GridMap", 5317, 3 * PAGE as u64, &[(0, BASE + 0x10), (1, BASE + 0x11)]);
        let mut cache = PageCache::default();
        assert_eq!(cache.walk(&fake.ram, "GridMap").unwrap().frames, [BASE + 0x10, BASE + 0x11, 0]);
        // The kernel migrates page 1 to frame 0x30: the slot now points at
        // the struct page of the new frame.
        let new = Fake::page_struct(BASE + 0x30);
        fake.put(new + oem::PG_FLAGS, oem::PG_UPTODATE);
        fake.put(new + oem::PG_MAPPING, mapping);
        fake.put(new + oem::PG_INDEX, 1);
        let root = fake.get(mapping + oem::A_RNODE) & !oem::INDIRECT;
        fake.put(root + oem::N_SLOTS + 4, new);
        assert_eq!(cache.walk(&fake.ram, "GridMap").unwrap().frames, [BASE + 0x10, BASE + 0x30, 0]);
        // The file is deleted and made again: the old dentry is dropped from
        // the hash, a new one appears elsewhere and the cache finds it.
        fake.put(dentry + oem::D_INAME - oem::D_HASH_PPREV, 0);
        fake.file("GridMap", 5400, PAGE as u64, &[(0, BASE + 0x50)]);
        let walked = cache.walk(&fake.ram, "GridMap").unwrap();
        assert_eq!((walked.inode, walked.frames.as_slice()), (5400, &[BASE + 0x50][..]));
    }

    #[test]
    fn page_cache_walk_refuses_what_it_cannot_trust() {
        let mut fake = Fake::new();
        let (_, mapping) = fake.file("GridMap", 5317, 2 * PAGE as u64, &[(0, BASE + 0x10), (1, BASE + 0x11)]);
        let root = fake.get(mapping + oem::A_RNODE) & !oem::INDIRECT;
        let fresh = || PageCache::default();
        assert!(fresh().walk(&fake.ram, "GridMap").is_ok());

        // A page still being zeroed, or the target of an unfinished migration.
        let page = Fake::page_struct(BASE + 0x11);
        fake.put(page + oem::PG_FLAGS, 0);
        assert_eq!(fresh().walk(&fake.ram, "GridMap"), Err(Miss::Busy));
        fake.put(page + oem::PG_FLAGS, oem::PG_UPTODATE);
        // A struct page that belongs to another file or index.
        fake.put(page + oem::PG_INDEX, 7);
        assert_eq!(fresh().walk(&fake.ram, "GridMap"), Err(Miss::Corrupt));
        fake.put(page + oem::PG_INDEX, 1);
        // A swap entry instead of a page.
        fake.put(root + oem::N_SLOTS + 4, 0x1234_0002);
        assert_eq!(fresh().walk(&fake.ram, "GridMap"), Err(Miss::Swapped));
        // A pointer into the middle of a struct page.
        fake.put(root + oem::N_SLOTS + 4, page + 4);
        assert_eq!(fresh().walk(&fake.ram, "GridMap"), Err(Miss::Corrupt));
        fake.put(root + oem::N_SLOTS + 4, page);
        assert!(fresh().walk(&fake.ram, "GridMap").is_ok());

        // Two live files of the same name: no guessing.
        fake.file("GridMap", 9999, PAGE as u64, &[(0, BASE + 0x20)]);
        assert_eq!(fresh().walk(&fake.ram, "GridMap"), Err(Miss::Ambiguous));

        // Another kernel: nothing is read.
        let at = (oem::BANNER_AT - oem::LOWMEM) as usize + 18;
        fake.ram[at] = b'5';
        assert_eq!(fresh().walk(&fake.ram, "GridMap"), Err(Miss::Kernel));
    }

    /// On a full RAM dump of a run with the helper (`S50_RAM_DUMP_FILE`, 512
    /// MiB): the walk must give the helper's frames for every map.
    #[test]
    #[ignore = "needs a guest RAM dump"]
    fn page_cache_walk_matches_the_helper_on_a_ram_dump() {
        let path = std::env::var_os("S50_RAM_DUMP_FILE").expect("S50_RAM_DUMP_FILE");
        let ram = std::fs::read(path).unwrap();
        let table = GuestMaps::locate(&ram).expect("helper table");
        let mut cache = PageCache::default();
        for name in NAMES {
            let region = table.region(name).unwrap();
            let walked = cache.walk(&ram, name).unwrap();
            assert_eq!((walked.bytes, walked.inode), (region.bytes, region.inode), "{name}");
            assert_eq!(walked.frames, region.frames, "{name}");
            assert_eq!(cache.read(&ram, name).unwrap(), table.read(&ram, name).unwrap(), "{name}");
            eprintln!("{name}: {} bytes, inode {}, {} frames agree", region.bytes, region.inode, region.frames.len());
        }
    }

    #[test]
    fn page_cache_walk_ignores_dentries_that_do_not_hang_together() {
        let mut fake = Fake::new();
        let (dentry, _) = fake.file("GridMap", 5317, PAGE as u64, &[(0, BASE + 0x10)]);
        let name_at = dentry + oem::D_INAME;
        let check = |fake: &Fake| PageCache::default().walk(&fake.ram, "GridMap").map(|w| w.inode);
        assert_eq!(check(&fake), Ok(5317));
        // The name pointer must point at the inline name itself.
        fake.put(name_at - oem::D_NAME, name_at + 4);
        assert_eq!(check(&fake), Err(Miss::Absent));
        fake.put(name_at - oem::D_NAME, name_at);
        // The parent must be the root of its filesystem.
        let parent = fake.alloc(128);
        fake.put(name_at - oem::D_PARENT, parent);
        assert_eq!(check(&fake), Err(Miss::Absent));
        fake.put(name_at - oem::D_PARENT, fake.root);
        // A negative dentry (the file was deleted while open elsewhere).
        let inode = fake.get(name_at - oem::D_INODE);
        fake.put(name_at - oem::D_INODE, 0);
        assert_eq!(check(&fake), Err(Miss::Absent));
        fake.put(name_at - oem::D_INODE, inode);
        // An inode that is not a shmem inode.
        fake.put(inode + oem::I_OP, 0xc000_1000);
        assert_eq!(check(&fake), Err(Miss::Absent));
        fake.put(inode + oem::I_OP, oem::SHMEM_INODE_OPERATIONS);
        assert_eq!(check(&fake), Ok(5317));
    }
}
