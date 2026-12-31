// SPDX-License-Identifier: Apache-2.0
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
    assert_eq!(
        (maps.anchor, maps.generation, maps.regions.len()),
        (3 * PAGE, 2, 1)
    );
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
const MEM_MAP_AT: u32 = maker_kernel::LOWMEM + 0x0090_0000;

impl Fake {
    fn new() -> Self {
        let mut fake = Self {
            ram: vec![0; 16 << 20],
            next: maker_kernel::LOWMEM + 0x0010_0000,
            root: 0,
        };
        let at = (maker_kernel::BANNER_AT - maker_kernel::LOWMEM) as usize;
        let end = at + maker_kernel::BANNER_LEN;
        fake.ram[at..at + maker_kernel::BANNER_START.len()]
            .copy_from_slice(maker_kernel::BANNER_START);
        fake.ram[end - maker_kernel::BANNER_END.len()..end]
            .copy_from_slice(maker_kernel::BANNER_END);
        fake.put(maker_kernel::MEM_MAP, MEM_MAP_AT);
        fake.root = fake.dentry("/", 0);
        fake.put(fake.root + 16, fake.root);
        fake
    }

    fn put(&mut self, kva: u32, value: u32) {
        let at = (kva - maker_kernel::LOWMEM) as usize;
        self.ram[at..at + 4].copy_from_slice(&value.to_le_bytes());
    }

    fn get(&self, kva: u32) -> u32 {
        word(&self.ram, (kva - maker_kernel::LOWMEM) as usize).unwrap()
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
        let name_at = dentry + maker_kernel::D_INAME;
        let at = (name_at - maker_kernel::LOWMEM) as usize;
        self.ram[at..at + name.len()].copy_from_slice(name.as_bytes());
        self.put(name_at - maker_kernel::D_NAME, name_at);
        self.put(name_at - maker_kernel::D_NAME_LEN, name.len() as u32);
        self.put(
            name_at - maker_kernel::D_HASH_PPREV,
            maker_kernel::LOWMEM + 0x40,
        );
        self.put(name_at - maker_kernel::D_PARENT, self.root);
        self.put(name_at - maker_kernel::D_INODE, inode);
        dentry
    }

    fn page_struct(frame: u32) -> u32 {
        MEM_MAP_AT + maker_kernel::PAGE_STRUCT * (frame - FIRST_FRAME as u32)
    }

    /// A tmpfs file of `bytes` bytes whose page `index` is in `frame`,
    /// each frame filled with its own number's low byte. Returns the
    /// dentry and the address_space.
    fn file(&mut self, name: &str, ino: u32, bytes: u64, pages: &[(u32, u32)]) -> (u32, u32) {
        let inode = self.alloc(0x200);
        let mapping = inode + 0xd0;
        self.put(
            inode + maker_kernel::I_OP,
            maker_kernel::SHMEM_INODE_OPERATIONS,
        );
        self.put(inode + maker_kernel::I_MAPPING, mapping);
        self.put(inode + maker_kernel::I_INO, ino);
        self.put(inode + maker_kernel::I_SIZE, bytes as u32);
        self.put(inode + maker_kernel::I_SIZE + 4, (bytes >> 32) as u32);
        self.put(mapping + maker_kernel::A_HOST, inode);
        self.put(mapping + maker_kernel::A_OPS, maker_kernel::SHMEM_AOPS);
        let mut entries = Vec::new();
        for &(index, frame) in pages {
            let page = Self::page_struct(frame);
            self.put(
                page + maker_kernel::PG_FLAGS,
                maker_kernel::PG_UPTODATE | 0x38_0028,
            );
            self.put(page + maker_kernel::PG_MAPPING, mapping);
            self.put(page + maker_kernel::PG_INDEX, index);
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
                self.node(height, &entries) | maker_kernel::INDIRECT
            }
        };
        self.put(mapping + maker_kernel::A_RNODE, root);
        (self.dentry(name, inode), mapping)
    }

    fn node(&mut self, height: u32, entries: &[(u32, u32)]) -> u32 {
        let node = self.alloc(maker_kernel::N_SLOTS + 64 * 4 + 24);
        self.put(node + maker_kernel::N_HEIGHT, height);
        let shift = (height - 1) * 6;
        for slot in 0..64 {
            let below: Vec<(u32, u32)> = entries
                .iter()
                .copied()
                .filter(|&(index, _)| (index >> shift) & 63 == slot)
                .collect();
            if below.is_empty() {
                continue;
            }
            let value = if height == 1 {
                below[0].1
            } else {
                self.node(height - 1, &below)
            };
            self.put(node + maker_kernel::N_SLOTS + 4 * slot, value);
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
    let pages: Vec<(u32, u32)> = (0..70)
        .filter(|&index| index != 2)
        .map(|index| (index, BASE + 3 * index))
        .collect();
    fake.file("SharedMapInfo", 5319, 70 * PAGE as u64 - 100, &pages);
    // A one-page file held in the root itself.
    fake.file("PersistInfo", 5318, 368, &[(0, BASE + 0x200)]);
    let mut cache = PageCache::default();
    let walked = cache.walk(&fake.ram, "SharedMapInfo").unwrap();
    assert_eq!(
        (walked.bytes, walked.inode, walked.frames.len()),
        (70 * PAGE - 100, 5319, 70)
    );
    assert_eq!(walked.frames[0], BASE);
    assert_eq!(walked.frames[2], 0);
    assert_eq!(walked.frames[69], BASE + 3 * 69);
    assert_eq!(walked.resident(), 69);
    let bytes = cache.read(&fake.ram, "SharedMapInfo").unwrap();
    assert_eq!(bytes.len(), 70 * PAGE - 100);
    assert!(bytes[..PAGE].iter().all(|&b| b == 0x00));
    assert!(
        bytes[2 * PAGE..3 * PAGE].iter().all(|&b| b == 0),
        "a hole reads as zeros"
    );
    assert!(bytes[3 * PAGE..4 * PAGE].iter().all(|&b| b == 9));
    let small = cache.read(&fake.ram, "PersistInfo").unwrap();
    assert_eq!(small.len(), 368);
    assert!(small.iter().all(|&b| b == 0x00));
    assert_eq!(
        cache.walk(&fake.ram, "PersistInfo").unwrap().frames,
        [BASE + 0x200]
    );
    assert_eq!(cache.walk(&fake.ram, "GridMap"), Err(Miss::Absent));
}

#[test]
fn page_cache_walk_sees_migration_and_moved_dentries() {
    let mut fake = Fake::new();
    let (dentry, mapping) = fake.file(
        "GridMap",
        5317,
        3 * PAGE as u64,
        &[(0, BASE + 0x10), (1, BASE + 0x11)],
    );
    let mut cache = PageCache::default();
    assert_eq!(
        cache.walk(&fake.ram, "GridMap").unwrap().frames,
        [BASE + 0x10, BASE + 0x11, 0]
    );
    // The kernel migrates page 1 to frame 0x30: the slot now points at
    // the struct page of the new frame.
    let new = Fake::page_struct(BASE + 0x30);
    fake.put(new + maker_kernel::PG_FLAGS, maker_kernel::PG_UPTODATE);
    fake.put(new + maker_kernel::PG_MAPPING, mapping);
    fake.put(new + maker_kernel::PG_INDEX, 1);
    let root = fake.get(mapping + maker_kernel::A_RNODE) & !maker_kernel::INDIRECT;
    fake.put(root + maker_kernel::N_SLOTS + 4, new);
    assert_eq!(
        cache.walk(&fake.ram, "GridMap").unwrap().frames,
        [BASE + 0x10, BASE + 0x30, 0]
    );
    // The file is deleted and made again: the old dentry is dropped from
    // the hash, a new one appears elsewhere and the cache finds it.
    fake.put(
        dentry + maker_kernel::D_INAME - maker_kernel::D_HASH_PPREV,
        0,
    );
    fake.file("GridMap", 5400, PAGE as u64, &[(0, BASE + 0x50)]);
    let walked = cache.walk(&fake.ram, "GridMap").unwrap();
    assert_eq!(
        (walked.inode, walked.frames.as_slice()),
        (5400, &[BASE + 0x50][..])
    );
}

#[test]
fn page_cache_walk_refuses_what_it_cannot_trust() {
    let mut fake = Fake::new();
    let (_, mapping) = fake.file(
        "GridMap",
        5317,
        2 * PAGE as u64,
        &[(0, BASE + 0x10), (1, BASE + 0x11)],
    );
    let root = fake.get(mapping + maker_kernel::A_RNODE) & !maker_kernel::INDIRECT;
    let fresh = || PageCache::default();
    assert!(fresh().walk(&fake.ram, "GridMap").is_ok());

    // A page still being zeroed, or the target of an unfinished migration.
    let page = Fake::page_struct(BASE + 0x11);
    fake.put(page + maker_kernel::PG_FLAGS, 0);
    assert_eq!(fresh().walk(&fake.ram, "GridMap"), Err(Miss::Busy));
    fake.put(page + maker_kernel::PG_FLAGS, maker_kernel::PG_UPTODATE);
    // A struct page that belongs to another file or index.
    fake.put(page + maker_kernel::PG_INDEX, 7);
    assert_eq!(fresh().walk(&fake.ram, "GridMap"), Err(Miss::Corrupt));
    fake.put(page + maker_kernel::PG_INDEX, 1);
    // A swap entry instead of a page.
    fake.put(root + maker_kernel::N_SLOTS + 4, 0x1234_0002);
    assert_eq!(fresh().walk(&fake.ram, "GridMap"), Err(Miss::Swapped));
    // A pointer into the middle of a struct page.
    fake.put(root + maker_kernel::N_SLOTS + 4, page + 4);
    assert_eq!(fresh().walk(&fake.ram, "GridMap"), Err(Miss::Corrupt));
    fake.put(root + maker_kernel::N_SLOTS + 4, page);
    assert!(fresh().walk(&fake.ram, "GridMap").is_ok());

    // Two live files of the same name: no guessing.
    fake.file("GridMap", 9999, PAGE as u64, &[(0, BASE + 0x20)]);
    assert_eq!(fresh().walk(&fake.ram, "GridMap"), Err(Miss::Ambiguous));

    // Another kernel: nothing is read.
    let at = (maker_kernel::BANNER_AT - maker_kernel::LOWMEM) as usize + 18;
    fake.ram[at] = b'5';
    assert_eq!(fresh().walk(&fake.ram, "GridMap"), Err(Miss::Kernel));
}

/// On a full RAM dump of a run with the helper (`SWEEPERSIM_RAM_DUMP_FILE`, 512
/// MiB): the walk must give the helper's frames for every map.
#[test]
#[ignore = "needs a guest RAM dump"]
fn page_cache_walk_matches_the_helper_on_a_ram_dump() {
    let path = std::env::var_os("SWEEPERSIM_RAM_DUMP_FILE").expect("SWEEPERSIM_RAM_DUMP_FILE");
    let ram = std::fs::read(path).unwrap();
    let table = GuestMaps::locate(&ram).expect("helper table");
    let mut cache = PageCache::default();
    for name in NAMES {
        let region = table.region(name).unwrap();
        let walked = cache.walk(&ram, name).unwrap();
        assert_eq!(
            (walked.bytes, walked.inode),
            (region.bytes, region.inode),
            "{name}"
        );
        assert_eq!(walked.frames, region.frames, "{name}");
        assert_eq!(
            cache.read(&ram, name).unwrap(),
            table.read(&ram, name).unwrap(),
            "{name}"
        );
        eprintln!(
            "{name}: {} bytes, inode {}, {} frames agree",
            region.bytes,
            region.inode,
            region.frames.len()
        );
    }
}

#[test]
fn page_cache_walk_ignores_dentries_that_do_not_hang_together() {
    let mut fake = Fake::new();
    let (dentry, _) = fake.file("GridMap", 5317, PAGE as u64, &[(0, BASE + 0x10)]);
    let name_at = dentry + maker_kernel::D_INAME;
    let check = |fake: &Fake| {
        PageCache::default()
            .walk(&fake.ram, "GridMap")
            .map(|w| w.inode)
    };
    assert_eq!(check(&fake), Ok(5317));
    // The name pointer must point at the inline name itself.
    fake.put(name_at - maker_kernel::D_NAME, name_at + 4);
    assert_eq!(check(&fake), Err(Miss::Absent));
    fake.put(name_at - maker_kernel::D_NAME, name_at);
    // The parent must be the root of its filesystem.
    let parent = fake.alloc(128);
    fake.put(name_at - maker_kernel::D_PARENT, parent);
    assert_eq!(check(&fake), Err(Miss::Absent));
    fake.put(name_at - maker_kernel::D_PARENT, fake.root);
    // A negative dentry (the file was deleted while open elsewhere).
    let inode = fake.get(name_at - maker_kernel::D_INODE);
    fake.put(name_at - maker_kernel::D_INODE, 0);
    assert_eq!(check(&fake), Err(Miss::Absent));
    fake.put(name_at - maker_kernel::D_INODE, inode);
    // An inode that is not a shmem inode.
    fake.put(inode + maker_kernel::I_OP, 0xc000_1000);
    assert_eq!(check(&fake), Err(Miss::Absent));
    fake.put(
        inode + maker_kernel::I_OP,
        maker_kernel::SHMEM_INODE_OPERATIONS,
    );
    assert_eq!(check(&fake), Ok(5317));
}
