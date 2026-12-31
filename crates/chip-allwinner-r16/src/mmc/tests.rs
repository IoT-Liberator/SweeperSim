// SPDX-License-Identifier: MIT OR Apache-2.0
use super::*;
use crate::testing::TempDir;

const RAM: u32 = 0x4000_0000;

struct Memory(Vec<u8>);

impl Memory {
    fn span(&self, address: u32, len: usize) -> Option<std::ops::Range<usize>> {
        let at = address.checked_sub(RAM)? as usize;
        (at + len <= self.0.len()).then_some(at..at + len)
    }
}

impl GuestMemory for Memory {
    fn read(&mut self, address: u32, into: &mut [u8]) -> bool {
        self.span(address, into.len())
            .map(|r| into.copy_from_slice(&self.0[r]))
            .is_some()
    }
    fn write(&mut self, address: u32, from: &[u8]) -> bool {
        self.span(address, from.len())
            .map(|r| self.0[r].copy_from_slice(from))
            .is_some()
    }
}

struct Bench {
    mmc: Mmc,
    memory: Memory,
    _dir: TempDir,
}

const BUFFER: u32 = RAM + 0x1000;
const RESPONSE: u32 = RESPONSE_EXPECTED;

impl Bench {
    /// A card of 64 sectors; sector n holds the byte n.
    fn new() -> Self {
        let dir = TempDir::new();
        let image = dir.file(
            "card",
            &(0..64 * SECTOR)
                .map(|i| (i / SECTOR) as u8)
                .collect::<Vec<_>>(),
        );
        let mmc = Mmc::new(Disk::open(&image, true).unwrap());
        Self {
            mmc,
            memory: Memory(vec![0; 1 << 17]),
            _dir: dir,
        }
    }

    fn set(&mut self, offset: u32, value: u32) {
        self.mmc.write(BASE + offset, value, &mut self.memory);
    }

    fn get(&mut self, offset: u32) -> u32 {
        self.mmc.read(BASE + offset)
    }

    fn command(&mut self, index: u32, argument: u32, flags: u32) -> u32 {
        self.set(RINTR, !0);
        self.set(CARG, argument);
        self.set(CMDR, START | flags | index);
        assert_eq!(self.get(CMDR) & START, 0);
        self.get(RINTR)
    }

    /// Identify and select the card, as a driver's probe does.
    fn select(&mut self) {
        self.command(0, 0, 0);
        assert_ne!(
            self.command(8, 0x1aa, RESPONSE) & RESPONSE_TIMEOUT,
            0,
            "no SD card"
        );
        assert_ne!(
            self.command(55, 0, RESPONSE) & RESPONSE_TIMEOUT,
            0,
            "no SD card"
        );
        assert_eq!(self.command(1, 0x40ff_8000, RESPONSE) & RESPONSE_TIMEOUT, 0);
        assert_eq!(self.get(RESP0), 0xc0ff_8080);
        self.command(2, 0, RESPONSE | LONG_RESPONSE);
        assert_eq!(self.get(RESP0 + 12) >> 24, 0xfe);
        self.command(3, 1 << 16, RESPONSE);
        self.command(9, 1 << 16, RESPONSE | LONG_RESPONSE);
        assert_eq!(self.get(RESP0 + 12) >> 30, 3);
        self.command(7, 1 << 16, RESPONSE);
        self.command(13, 1 << 16, RESPONSE);
        assert_eq!(self.get(RESP0) >> 9 & 0xf, 4, "transfer state");
    }

    /// One data command through a chain of descriptors, each `piece` bytes.
    fn transfer(
        &mut self,
        index: u32,
        argument: u32,
        length: usize,
        piece: usize,
        write: bool,
    ) -> u32 {
        let table = RAM + 0x100;
        let pieces = length.div_ceil(piece);
        for i in 0..pieces {
            let last = i + 1 == pieces;
            let config =
                DESCRIPTOR_OWNED | DESCRIPTOR_CHAINED | if last { DESCRIPTOR_LAST } else { 1 << 1 };
            let words = [
                config,
                piece.min(length - i * piece) as u32,
                BUFFER + (i * piece) as u32,
                table + 16 * (i as u32 + 1),
            ];
            let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
            assert!(self.memory.write(table + 16 * i as u32, &bytes));
        }
        self.set(GCTRL, INTERRUPT_ENABLE | DMA_ENABLE);
        self.set(BLKSZ, 512);
        self.set(BCNTR, length as u32);
        self.set(DLBA, table);
        self.set(DMAC, 1 << 7 | 1 << 1);
        self.set(IDST, !0);
        self.command(
            index,
            argument,
            RESPONSE | DATA_EXPECTED | if write { WRITE } else { 0 } | AUTO_STOP,
        )
    }
}

#[test]
fn a_probe_reads_the_register_block_and_the_size_of_the_image() {
    let mut b = Bench::new();
    b.select();
    b.transfer(8, 0, 512, 512, false);
    let at = (BUFFER - RAM) as usize;
    assert_eq!(b.memory.0[at + 192], 6);
    assert_eq!(b.memory.0[at + 212..at + 216], 64u32.to_le_bytes());
    // A switch is visible in the next read.
    b.command(6, 3 << 24 | 183 << 16 | 2 << 8, RESPONSE);
    b.transfer(8, 0, 512, 512, false);
    assert_eq!(b.memory.0[at + 183], 2);
}

#[test]
fn blocks_move_by_dma_through_several_descriptors_and_raise_the_interrupt() {
    let mut b = Bench::new();
    b.select();
    b.set(IMASK, DATA_OVER | AUTO_COMMAND_DONE);
    let status = b.transfer(18, 3, 4 * SECTOR, 700, false);
    assert_eq!(
        status & (DATA_OVER | AUTO_COMMAND_DONE | DATA_TIMEOUT),
        DATA_OVER | AUTO_COMMAND_DONE
    );
    assert!(b.mmc.irq());
    assert_eq!(
        b.get(IDST) & (IDMA_RECEIVE | IDMA_NORMAL),
        IDMA_RECEIVE | IDMA_NORMAL
    );
    assert_ne!(b.get(GCTRL) & MEMORY_ACCESS_DONE, 0);
    let at = (BUFFER - RAM) as usize;
    let firsts: Vec<u8> = (0..4).map(|i| b.memory.0[at + i * SECTOR]).collect();
    assert_eq!(firsts, [3, 4, 5, 6]);
    assert_eq!(
        b.memory.0[0x100 + 3] & 0x80,
        0,
        "the descriptor went back to the driver"
    );
    b.set(RINTR, !0);
    assert!(!b.mmc.irq());

    b.memory.0[at..at + 2 * SECTOR].fill(0x5a);
    b.transfer(25, 10, 2 * SECTOR, 2 * SECTOR, true);
    assert_eq!(b.get(IDST) & IDMA_TRANSMIT, IDMA_TRANSMIT);
    b.memory.0[at..at + 2 * SECTOR].fill(0);
    b.transfer(17, 11, SECTOR, SECTOR, false);
    assert_eq!(b.memory.0[at..at + SECTOR], [0x5a; SECTOR]);
}

#[test]
fn boot_partitions_read_as_zeros_and_keep_nothing() {
    let mut b = Bench::new();
    b.select();
    b.command(6, 3 << 24 | 179 << 16 | 1 << 8, RESPONSE);
    let at = (BUFFER - RAM) as usize;
    b.memory.0[at..at + SECTOR].fill(7);
    b.transfer(24, 0, SECTOR, SECTOR, true);
    b.transfer(17, 0, SECTOR, SECTOR, false);
    assert_eq!(b.memory.0[at..at + SECTOR], [0; SECTOR]);
    b.command(6, 3 << 24 | 179 << 16, RESPONSE);
    b.transfer(17, 5, SECTOR, SECTOR, false);
    assert_eq!(b.memory.0[at], 5);
}

#[test]
fn an_access_past_the_card_or_outside_ram_is_an_error_not_a_crash() {
    let mut b = Bench::new();
    b.select();
    assert_ne!(
        b.transfer(18, 63, 4 * SECTOR, 4 * SECTOR, false) & DATA_TIMEOUT,
        0
    );
    b.set(DLBA, 0x10);
    b.set(BCNTR, 512);
    assert_ne!(b.command(17, 0, RESPONSE | DATA_EXPECTED) & DATA_TIMEOUT, 0);
    assert_ne!(b.get(IDST) & IDMA_BUS_ERROR, 0);
}

#[test]
fn data_also_moves_through_the_fifo() {
    let mut b = Bench::new();
    b.select();
    b.set(GCTRL, ACCESS_BY_AHB);
    b.set(BLKSZ, 512);
    b.set(BCNTR, 512);
    b.command(24, 9, RESPONSE | DATA_EXPECTED | WRITE);
    for i in 0..128 {
        b.set(FIFO_HIGH, i);
    }
    assert_ne!(b.get(RINTR) & DATA_OVER, 0);
    b.command(17, 9, RESPONSE | DATA_EXPECTED);
    for i in 0..128 {
        assert_eq!(b.get(STAS) & 4, 0);
        assert_eq!(b.get(FIFO), i);
    }
    assert_ne!(b.get(STAS) & 4, 0);
}

#[test]
fn a_descriptor_the_driver_did_not_hand_over_is_not_served() {
    let mut b = Bench::new();
    b.select();
    b.set(GCTRL, DMA_ENABLE);
    let table = RAM + 0x100;
    let words = [DESCRIPTOR_LAST, 512, BUFFER, 0];
    let bytes: Vec<u8> = words.iter().flat_map(|w: &u32| w.to_le_bytes()).collect();
    assert!(b.memory.write(table, &bytes));
    b.set(BLKSZ, 512);
    b.set(BCNTR, 512);
    b.set(DLBA, table);
    b.command(17, 5, RESPONSE | DATA_EXPECTED);
    assert_eq!(b.memory.0[(BUFFER - RAM) as usize], 0);
    assert_ne!(b.get(IDST) & IDMA_UNAVAILABLE, 0);
}
