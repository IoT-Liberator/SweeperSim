// SPDX-License-Identifier: MIT OR Apache-2.0
//! Images of generated disks, written and read back, and the fields a reader
//! of its own would not miss if both ends agreed on a wrong one.

use std::fs::File;
use std::io::{BufReader, BufWriter, Cursor, Write};
use std::path::PathBuf;
use std::process::Command;
use sweepersim_mutated_input::{Fuzz, Overlay};
use sweepersim_rockchip_nand::{read, write, Geometry, Report};

/// 16 FTL blocks of 4 pages on 40 superblocks.
const SMALL: Geometry = Geometry {
    pages: 4,
    superblocks: 40,
    reserve: 8,
};
const RAW_PAGE: usize = 2048 + 64;

/// Bytes that differ from page to page, with every seventh page all zero.
fn content(geometry: Geometry) -> Vec<u8> {
    let mut disk = vec![0; geometry.logical_bytes() as usize];
    let mut state = 0x9e37_79b9_7f4a_7c15_u64;
    for (n, page) in disk.chunks_mut(4096).enumerate() {
        for word in page.chunks_mut(8).filter(|_| n % 7 != 3) {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            word.copy_from_slice(&state.to_le_bytes());
        }
    }
    disk
}

fn image(geometry: Geometry, disk: &[u8]) -> Vec<u8> {
    let mut raw = Vec::new();
    write(geometry, disk, &mut raw).unwrap();
    raw
}

fn back(geometry: Geometry, raw: &[u8]) -> std::io::Result<(Vec<u8>, Report)> {
    let mut disk = Vec::new();
    let report = read(geometry, Cursor::new(raw), &mut disk)?;
    Ok((disk, report))
}

/// Data and the layer's 16 spare bytes of FTL page `page` of FTL block `block`.
fn ftl_page(geometry: Geometry, raw: &[u8], block: u32, page: u32) -> (Vec<u8>, Vec<u8>) {
    let (mut data, mut spare) = (Vec::new(), Vec::new());
    for half in 0..2 {
        let row = (2 * block + half) * geometry.pages + page;
        let bytes = &raw[row as usize * RAW_PAGE..][..RAW_PAGE];
        data.extend_from_slice(&bytes[..2048]);
        spare.extend_from_slice(&bytes[2050..2058]);
    }
    (data, spare)
}

/// The inverse of `ftl_page`.
fn put(geometry: Geometry, raw: &mut [u8], block: u32, page: u32, data: &[u8], spare: &[u8]) {
    for half in 0..2 {
        let row = (2 * block + half as u32) * geometry.pages + page;
        let bytes = &mut raw[row as usize * RAW_PAGE..][..RAW_PAGE];
        bytes[..2048].copy_from_slice(&data[half * 2048..][..2048]);
        bytes[2050..2058].copy_from_slice(&spare[half * 8..][..8]);
    }
}

/// The format's hash, a third time, for pages the tests make themselves.
fn hash(data: &[u8]) -> u32 {
    data.iter().fold(0x47c6_a7e6, |h: u32, &b| {
        h ^ (h << 5).wrapping_add(h >> 2).wrapping_add(b.into())
    })
}

fn word(bytes: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap())
}

fn half(bytes: &[u8], at: usize) -> u16 {
    u16::from_le_bytes(bytes[at..at + 2].try_into().unwrap())
}

#[test]
fn the_formats_known_hashes() {
    let ramp: Vec<u8> = (0..4096).map(|i| i as u8).collect();
    assert_eq!(hash(b""), 0x47c6_a7e6);
    assert_eq!(hash(b"abc"), 0xf9d4_04e7);
    assert_eq!(hash(&[0; 4096]), 0xc2cb_f01d);
    assert_eq!(hash(&[0xff; 4096]), 0xc832_093c);
    assert_eq!(hash(&ramp), 0x7ce4_8075);
}

#[test]
fn a_small_disk_reads_back() {
    let disk = content(SMALL);
    assert_eq!(disk.len(), 16 * 4 * 4096);
    let raw = image(SMALL, &disk);
    assert_eq!(raw.len() as u64, SMALL.raw_bytes());
    let (read, report) = back(SMALL, &raw).unwrap();
    assert!(read == disk);
    assert_eq!(report.sectors, 16 * 4 * 8);
    assert_eq!(report.serial, 2);
    assert_eq!(report.written_open_superblocks, []);
    assert_eq!(report.wrong_counts, []);
    assert_eq!(report.free_superblocks, 2);
}

#[test]
fn a_later_map_page_and_a_later_system_block_win() {
    let disk = content(SMALL);
    let mut raw = image(SMALL, &disk);
    // The map block follows the system info block, the first of the last 24 superblocks.
    let (mut map, mut spare) = ftl_page(SMALL, &raw, 33, 0);
    map[..4].fill(0xff);
    spare[12..].copy_from_slice(&hash(&map).to_le_bytes());
    put(SMALL, &mut raw, 33, 1, &map, &spare);
    let (read, report) = back(SMALL, &raw).unwrap();
    assert!(read[..4096].iter().all(|&b| b == 0), "unmapped reads zero");
    assert!(read[4096..] == disk[4096..]);
    assert_eq!(report.wrong_counts, [6]);

    // A newer system block, here in a free one, that names a smaller disk.
    let (mut info, mut spare) = ftl_page(SMALL, &raw, 32, 0);
    info[8..10].copy_from_slice(&8u16.to_le_bytes());
    spare[2..4].copy_from_slice(&40u16.to_le_bytes());
    spare[4..8].copy_from_slice(&9u32.to_le_bytes());
    spare[12..].copy_from_slice(&hash(&info).to_le_bytes());
    put(SMALL, &mut raw, 40, 0, &info, &spare);
    // And a torn page after it, which the walk back passes over.
    info[100] ^= 1;
    put(SMALL, &mut raw, 40, 1, &info, &spare);
    let (read, report) = back(SMALL, &raw).unwrap();
    assert_eq!((report.serial, report.sectors), (9, 8 * 4 * 8));
    assert_eq!(read.len(), disk.len() / 2);
}

#[test]
fn a_map_page_with_a_wrong_hash_is_passed_over() {
    let disk = content(SMALL);
    let mut raw = image(SMALL, &disk);
    let (mut map, spare) = ftl_page(SMALL, &raw, 33, 0);
    map[0] ^= 1;
    put(SMALL, &mut raw, 33, 1, &map, &spare);
    assert!(back(SMALL, &raw).unwrap().0 == disk);
}

#[test]
fn an_image_of_the_wrong_length_is_refused() {
    let disk = content(SMALL);
    assert!(write(SMALL, &disk[1..], std::io::sink()).is_err());
    let longer = [&disk[..], &[0]].concat();
    assert!(write(SMALL, &longer[..], std::io::sink()).is_err());
}

/// A file under the test directory, removed before and after.
struct Scratch(PathBuf);

impl Scratch {
    fn new(name: &str) -> Self {
        let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(name);
        std::fs::remove_file(&path).ok();
        Self(path)
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        std::fs::remove_file(&self.0).ok();
    }
}

#[test]
fn the_real_chip_holds_447488_sectors_where_the_format_says() {
    let geometry = Geometry::RK3308_256MIB;
    let disk = content(geometry);
    assert_eq!(disk.len(), 447_488 * 512);
    let file = Scratch::new("real.nand");
    let mut out = BufWriter::new(File::create_new(&file.0).unwrap());
    write(geometry, &disk[..], &mut out).unwrap();
    out.flush().unwrap();
    drop(out);

    let mut read_back = Vec::with_capacity(disk.len());
    let input = BufReader::new(File::open(&file.0).unwrap());
    let report = read(geometry, input, &mut read_back).unwrap();
    assert!(read_back == disk);
    assert_eq!(report.sectors, 447_488);
    assert_eq!(report.serial, 2);
    assert_eq!(
        report.bad_blocks,
        [0, 1, 2, 3, 4, 5, 6, 7, 1021, 1022, 1023]
    );
    assert_eq!(report.free_superblocks, 45);
    assert_eq!(report.wrong_counts, []);
    assert_eq!(report.extended, [(0, 0x4654_4c53), (8, 0x4254_4345)]);

    let raw = std::fs::read(&file.0).unwrap();
    assert_eq!(raw.len(), 276_824_064);
    // The boot area and the two open superblocks are erased.
    let ftl_block = 2 * 64 * RAW_PAGE;
    assert!(raw[..6 * 2 * ftl_block].iter().all(|&b| b == 0xff));
    // Logical page 1 is page 0 of plane 1 of superblock 6.
    let (data, spare) = ftl_page(geometry, &raw, 13, 0);
    assert!(data == disk[4096..8192]);
    assert_eq!((half(&spare, 0), half(&spare, 2)), (0xf095, 6));
    assert_eq!((word(&spare, 4), word(&spare, 8)), (1, 1));
    assert_eq!(word(&spare, 12), 0xffff_ffff);

    let (info, spare) = ftl_page(geometry, &raw, 976, 0);
    assert_eq!((half(&spare, 0), half(&spare, 2)), (0xf0a4, 976));
    assert_eq!((word(&spare, 4), word(&spare, 12)), (2, hash(&info)));
    assert_eq!(&info[..4], b"SLTF");
    assert_eq!((half(&info, 8), info[10]), (874, 1));
    assert_eq!(
        (half(&info, 14), half(&info, 18), half(&info, 22)),
        (4, 5, 0xffff)
    );
    assert_eq!((word(&info, 36), word(&info, 40)), (55_936, 3));
    let count = |s: usize| half(&info, 48 + 2 * s);
    assert_eq!([3, 4, 442, 443, 487].map(count), [0xffff, 128, 128, 0, 0]);

    let (map, spare) = ftl_page(geometry, &raw, 977, 54);
    assert_eq!((half(&spare, 0), half(&spare, 8)), (0xf0c2, 54));
    // Logical page 55935, the last: superblock 442, plane 1, page 63.
    assert_eq!(word(&map, 4 * (55_935 % 1024)), 885 * 1024 + 63);
    assert_eq!(word(&map, 4 * (55_936 % 1024)), 0xffff_ffff);

    for (block, version, partner) in [(1021, 1, 1022), (1022, 0, 1021)] {
        let (bits, spare) = ftl_page(geometry, &raw, block, 0);
        assert_eq!(half(&spare, 0), 0xf0d1);
        assert_eq!((word(&spare, 4), half(&spare, 8)), (version, partner));
        assert_eq!((half(&spare, 10), half(&spare, 12)), (11, 24));
        assert_eq!((bits[0], bits[127]), (0xff, 0xe0));
    }
    let (bits, spare) = ftl_page(geometry, &raw, 1023, 0);
    assert_eq!(half(&spare, 0), 0xf0e0);
    assert!(bits.iter().all(|&b| b == 0));
}

#[test]
fn the_command_writes_a_new_file_only() {
    let logical = Scratch::new("command.img");
    let raw = Scratch::new("command.nand");
    let run = || {
        Command::new(env!("CARGO_BIN_EXE_nand-image"))
            .args([&logical.0, &raw.0])
            .output()
            .unwrap()
    };
    std::fs::write(&logical.0, [0; 512]).unwrap();
    assert!(!run().status.success(), "wrong size");
    assert!(!raw.0.exists());

    let bytes = Geometry::RK3308_256MIB.logical_bytes();
    File::create(&logical.0).unwrap().set_len(bytes).unwrap();
    std::fs::write(&raw.0, b"kept").unwrap();
    assert!(!run().status.success(), "file exists");
    assert_eq!(std::fs::read(&raw.0).unwrap(), b"kept");

    std::fs::remove_file(&raw.0).unwrap();
    let out = run();
    assert!(out.status.success(), "{out:?}");
    assert!(String::from_utf8_lossy(&out.stdout).contains("447488 sectors"));
}

/// Put a user page, as the driver writes one, into slot `slot` of the open
/// superblock `superblock`: the two planes take turns.
fn append(raw: &mut [u8], superblock: u32, slot: u32, logical: u32, sequence: u32, byte: u8) {
    let mut spare = [0xff; 16];
    spare[..2].copy_from_slice(&0xf095u16.to_le_bytes());
    spare[2..4].copy_from_slice(&(superblock as u16).to_le_bytes());
    spare[4..8].copy_from_slice(&sequence.to_le_bytes());
    spare[8..12].copy_from_slice(&logical.to_le_bytes());
    let block = 2 * superblock + slot % 2;
    put(SMALL, raw, block, slot / 2, &[byte; 4096], &spare);
}

/// Leave the second half of an FTL page erased: power went between the two.
fn tear(raw: &mut [u8], block: u32, page: u32) {
    let row = (2 * block + 1) * SMALL.pages + page;
    raw[row as usize * RAW_PAGE..][..RAW_PAGE].fill(0xff);
}

#[test]
fn a_chip_stopped_in_use_reads_with_what_was_written_since() {
    let mut disk = content(SMALL);
    let mut raw = image(SMALL, &disk);
    // Superblock 4 is the open one; the system info and the map are as made.
    append(&mut raw, 4, 0, 0, 64, 0xa1);
    append(&mut raw, 4, 1, 5, 65, 0xa2);
    append(&mut raw, 4, 2, 0, 66, 0xa3);
    // An older copy than the one the map names.
    append(&mut raw, 4, 3, 9, 1, 0xa4);
    append(&mut raw, 4, 4, 7, 67, 0xa5);
    tear(&mut raw, 8, 2);
    // The map was being saved: its next page is torn too.
    let (map, spare) = ftl_page(SMALL, &raw, 33, 0);
    put(SMALL, &mut raw, 33, 1, &[0; 4096], &spare);
    tear(&mut raw, 33, 1);
    assert!(map != [0; 4096]);

    let (read, report) = back(SMALL, &raw).unwrap();
    disk[..4096].fill(0xa3);
    disk[5 * 4096..][..4096].fill(0xa2);
    assert!(read == disk);
    assert_eq!(report.written_open_superblocks, [4]);
}

#[test]
fn a_file_without_the_layout_is_refused() {
    let why = |raw: &[u8]| back(SMALL, raw).unwrap_err().to_string();
    let zeros = vec![0; SMALL.raw_bytes() as usize];
    assert_eq!(why(&zeros), "no bad block table");
    let mut raw = image(SMALL, &content(SMALL));
    tear(&mut raw, 32, 0);
    assert_eq!(why(&raw), "no system info");
}

#[test]
fn a_changed_chip_is_refused_or_read() {
    // Few enough superblocks for the whole chip to be copied for every input.
    let small = Geometry {
        pages: 4,
        superblocks: 30,
        reserve: 4,
    };
    let mut raw = image(small, &content(small));
    // Of every programmed page: the start of its data and its spare bytes. A
    // stored hash of zero is not checked, so changed data is still looked at.
    let mut spans = Vec::new();
    for (row, page) in raw.chunks_mut(RAW_PAGE).enumerate() {
        if page.iter().any(|&byte| byte != 0xff) {
            page[2048 + 14..2048 + 18].fill(0);
            spans.extend([(row * RAW_PAGE, 24), (row * RAW_PAGE + 2048, 20)]);
        }
    }
    let overlay = Overlay::new(spans);
    Fuzz::new("NAND image")
        .keep_length()
        .inputs(1000)
        .run(&[&overlay.taken(&raw)], |input| {
            let mut chip = raw.clone();
            overlay.laid(&raw, input, |at, bytes| {
                chip[at..at + bytes.len()].copy_from_slice(bytes)
            });
            let _ = read(small, Cursor::new(&chip), std::io::sink());
        });
    // A file that ends early.
    Fuzz::new("cut NAND image")
        .inputs(200)
        .run(&[&[0; 8]], |input| {
            let mut length = [0; 8];
            length[..input.len().min(8)].copy_from_slice(&input[..input.len().min(8)]);
            let length = (u64::from_le_bytes(length) % (raw.len() as u64 + 1)) as usize;
            let _ = read(small, Cursor::new(&raw[..length]), std::io::sink());
        });
}
