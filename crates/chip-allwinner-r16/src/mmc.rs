// SPDX-License-Identifier: MIT OR Apache-2.0
//! SD/MMC controller 2 of the R16 (sun8i) with its internal DMA, and the eMMC
//! card soldered to it.
//!
//! Written from the register interface the mainline `sunxi-mmc` driver
//! documents and the JEDEC eMMC command set. A command, with its whole data
//! phase, completes at the store that starts it: the card has no timing of its
//! own, so what the guest sees depends on virtual time alone.
//!
//! Limits: no SDIO, no boot mode, no HS200 or double data rate, no erase or
//! trim (the card does not claim them), no replay-protected partition. The two
//! boot partitions read as zeros and drop writes.

use crate::disk::{Disk, SECTOR};
use std::collections::VecDeque;

/// Controller 2, the one the eMMC is wired to.
pub const BASE: u32 = 0x01c1_1000;
/// GIC interrupt of controller 2 (shared peripheral interrupt 62).
pub const IRQ: usize = 94;

const GCTRL: u32 = 0x00;
const BLKSZ: u32 = 0x10;
const BCNTR: u32 = 0x14;
const CMDR: u32 = 0x18;
const CARG: u32 = 0x1c;
const RESP0: u32 = 0x20;
const IMASK: u32 = 0x30;
const MISTA: u32 = 0x34;
const RINTR: u32 = 0x38;
const STAS: u32 = 0x3c;
const CBCR: u32 = 0x48;
const BBCR: u32 = 0x4c;
const DMAC: u32 = 0x80;
const DLBA: u32 = 0x84;
const IDST: u32 = 0x88;
const IDIE: u32 = 0x8c;
const CHDA: u32 = 0x90;
const CBDA: u32 = 0x94;
const FIFO: u32 = 0x100;
const FIFO_HIGH: u32 = 0x200;

const RESET_BITS: u32 = 0x7;
const INTERRUPT_ENABLE: u32 = 1 << 4;
const DMA_ENABLE: u32 = 1 << 5;
/// Set when the DMA's accesses to memory are over; the vendor driver waits
/// for it after every transfer.
const MEMORY_ACCESS_DONE: u32 = 1 << 29;
const ACCESS_BY_AHB: u32 = 1 << 31;

const RESPONSE_EXPECTED: u32 = 1 << 6;
const LONG_RESPONSE: u32 = 1 << 7;
const DATA_EXPECTED: u32 = 1 << 9;
const WRITE: u32 = 1 << 10;
const AUTO_STOP: u32 = 1 << 12;
const CLOCK_ONLY: u32 = 1 << 21;
const START: u32 = 1 << 31;

const COMMAND_DONE: u32 = 1 << 2;
const DATA_OVER: u32 = 1 << 3;
const RESPONSE_TIMEOUT: u32 = 1 << 8;
const DATA_TIMEOUT: u32 = 1 << 9;
const AUTO_COMMAND_DONE: u32 = 1 << 14;

const IDMA_TRANSMIT: u32 = 1 << 0;
const IDMA_RECEIVE: u32 = 1 << 1;
const IDMA_BUS_ERROR: u32 = 1 << 2;
const IDMA_UNAVAILABLE: u32 = 1 << 4;
const IDMA_NORMAL: u32 = 1 << 8;
const IDMA_ABNORMAL: u32 = 1 << 9;

const DESCRIPTOR_LAST: u32 = 1 << 2;
const DESCRIPTOR_CHAINED: u32 = 1 << 4;
const DESCRIPTOR_RING_END: u32 = 1 << 5;
const DESCRIPTOR_OWNED: u32 = 1 << 31;
/// Bytes a descriptor of size 0 stands for.
const DESCRIPTOR_MAX: usize = 1 << 16;
const MAX_DESCRIPTORS: usize = 4096;
/// The largest data phase served, far above what a driver asks for at once.
const MAX_TRANSFER: usize = 32 << 20;

/// Guest physical memory, as the controller's DMA reaches it.
pub trait GuestMemory {
    /// `false` when the range is not RAM.
    fn read(&mut self, address: u32, into: &mut [u8]) -> bool;
    fn write(&mut self, address: u32, from: &[u8]) -> bool;
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum State {
    Idle = 0,
    Ready = 1,
    Identification = 2,
    StandBy = 3,
    Transfer = 4,
}

enum Response {
    None,
    Short(u32),
    /// Bits 127..96 first.
    Long([u32; 4]),
}

/// Where the data phase of a command reads from or writes to.
enum Data {
    Sectors(u64),
    /// The selected partition is a boot partition.
    Zeros,
    Register(Vec<u8>),
    BusTest,
}

struct Card {
    disk: Disk,
    state: State,
    rca: u16,
    ext_csd: Box<[u8; SECTOR]>,
    bus_test: Vec<u8>,
}

impl Card {
    fn new(disk: Disk) -> Self {
        let mut ext_csd = Box::new([0u8; SECTOR]);
        let sectors = u32::try_from(disk.sectors()).unwrap_or(u32::MAX);
        ext_csd[192] = 6; // revision 1.6: eMMC 4.5
        ext_csd[194] = 2; // CSD structure 1.2
        ext_csd[196] = 3; // high speed, 26 and 52 MHz, single data rate
        ext_csd[212..216].copy_from_slice(&sectors.to_le_bytes());
        ext_csd[217] = 0x11;
        ext_csd[221] = 1;
        ext_csd[222] = 1;
        ext_csd[224] = 1; // 512 KiB erase groups
        ext_csd[226] = 32; // boot partitions of 4 MiB
        ext_csd[241] = 10;
        ext_csd[248] = 10;
        ext_csd[504] = 1;
        Self {
            disk,
            state: State::Idle,
            rca: 0,
            ext_csd,
            bus_test: Vec::new(),
        }
    }

    fn status(&self) -> u32 {
        (self.state as u32) << 9 | 1 << 8 // ready for data
    }

    /// Product data of no real part: nothing here identifies a device.
    fn cid(&self) -> [u32; 4] {
        let mut cid = 0u128;
        cid |= 0xfe << 120; // manufacturer
        cid |= 1 << 112; // soldered
        for (i, byte) in b"SWPSIM".iter().enumerate() {
            cid |= u128::from(*byte) << (96 - 8 * i);
        }
        cid |= 1 << 48; // product revision
        cid |= 1 << 16; // serial number
        cid |= 0x1c << 8; // made in January 2009
        cid |= 1;
        words(cid)
    }

    fn csd(&self) -> [u32; 4] {
        let mut csd = 0u128;
        csd |= 3 << 126; // version in EXT_CSD
        csd |= 4 << 122; // specification 4.x
        csd |= 0x0e << 112; // TAAC
        csd |= 0x32 << 96; // 25 MHz
        csd |= 0x0d5 << 84; // command classes, without erase and protection
        csd |= 9 << 80; // 512-byte read blocks
        csd |= 0xfff << 62; // the size is in EXT_CSD
        csd |= 7 << 47;
        csd |= 31 << 42;
        csd |= 31 << 37;
        csd |= 2 << 26;
        csd |= 9 << 22;
        csd |= 1;
        words(csd)
    }

    fn sectors(&self, argument: u32) -> Data {
        match self.ext_csd[179] & 7 {
            0 => Data::Sectors(argument.into()),
            _ => Data::Zeros,
        }
    }

    fn command(&mut self, index: u32, argument: u32) -> (Response, Option<Data>) {
        use State::*;
        let selected = (argument >> 16) as u16 == self.rca && self.rca != 0;
        let status = Response::Short(self.status());
        match (index, self.state) {
            (0, _) => {
                self.state = Idle;
                self.rca = 0;
                self.ext_csd[179] = 0;
                self.ext_csd[183] = 0;
                self.ext_csd[185] = 0;
                (Response::None, None)
            }
            // Ready, sector addressing, 1.8 and 3.3 V.
            (1, Idle | Ready) => {
                self.state = Ready;
                (Response::Short(0xc0ff_8080), None)
            }
            (2, Ready) => {
                self.state = Identification;
                (Response::Long(self.cid()), None)
            }
            (3, Identification) => {
                self.rca = (argument >> 16) as u16;
                self.state = StandBy;
                (status, None)
            }
            (9, StandBy) if selected => (Response::Long(self.csd()), None),
            (10, StandBy) if selected => (Response::Long(self.cid()), None),
            (7, StandBy) if selected => {
                self.state = Transfer;
                (status, None)
            }
            (7, Transfer) if !selected => {
                self.state = StandBy;
                (Response::None, None)
            }
            (6, Transfer) => {
                let (access, at, value) = (
                    argument >> 24 & 3,
                    (argument >> 16 & 0xff) as usize,
                    (argument >> 8) as u8,
                );
                if at < 192 {
                    match access {
                        1 => self.ext_csd[at] |= value,
                        2 => self.ext_csd[at] &= !value,
                        3 => self.ext_csd[at] = value,
                        _ => {}
                    }
                }
                (status, None)
            }
            (8, Transfer) => (status, Some(Data::Register(self.ext_csd.to_vec()))),
            (12 | 16 | 23, Transfer) => (status, None),
            (13, StandBy | Transfer) if selected => (status, None),
            (17 | 18 | 24 | 25, Transfer) => (status, Some(self.sectors(argument))),
            (19 | 14, Transfer) => (status, Some(Data::BusTest)),
            // Everything else, the SD and SDIO probes among it, gets no answer.
            _ => (Response::None, None),
        }
    }

    fn read(&mut self, data: &Data, into: &mut [u8]) -> bool {
        into.fill(0);
        match data {
            Data::Sectors(sector) => match self.disk.read(*sector, into) {
                Ok(()) => true,
                Err(error) => {
                    eprintln!("eMMC: read failed: {error}");
                    false
                }
            },
            Data::Zeros => true,
            Data::Register(bytes) => {
                let n = bytes.len().min(into.len());
                into[..n].copy_from_slice(&bytes[..n]);
                true
            }
            // The card answers with the pattern it was sent, inverted.
            Data::BusTest => {
                for (to, from) in into.iter_mut().zip(&self.bus_test) {
                    *to = !from;
                }
                true
            }
        }
    }

    fn write(&mut self, data: &Data, from: &[u8]) -> bool {
        match data {
            Data::Sectors(sector) => match self.disk.write(*sector, from) {
                Ok(()) => true,
                Err(error) => {
                    eprintln!("eMMC: write failed: {error}");
                    false
                }
            },
            Data::BusTest => {
                self.bus_test = from.to_vec();
                true
            }
            Data::Zeros | Data::Register(_) => true,
        }
    }
}

fn words(value: u128) -> [u32; 4] {
    [96, 64, 32, 0].map(|shift| (value >> shift) as u32)
}

/// A write that waits for its bytes through the FIFO.
struct Collect {
    data: Data,
    length: usize,
    bytes: Vec<u8>,
    auto_stop: bool,
}

pub struct Mmc {
    card: Card,
    /// Registers as last written; the live ones are kept apart.
    reg: [u32; 64],
    response: [u32; 4],
    rintr: u32,
    idst: u32,
    fifo: VecDeque<u32>,
    collect: Option<Collect>,
}

impl Mmc {
    pub fn new(disk: Disk) -> Self {
        Self {
            card: Card::new(disk),
            reg: [0; 64],
            response: [0; 4],
            rintr: 0,
            idst: 0,
            fifo: VecDeque::new(),
            collect: None,
        }
    }

    pub fn handles(address: u32) -> bool {
        (BASE..BASE + 0x1000).contains(&address)
    }

    /// Level of the controller's interrupt line.
    pub fn irq(&self) -> bool {
        let controller =
            self.stored(GCTRL) & INTERRUPT_ENABLE != 0 && self.rintr & self.stored(IMASK) != 0;
        controller || self.idst & self.stored(IDIE) != 0
    }

    fn stored(&self, offset: u32) -> u32 {
        self.reg.get(offset as usize / 4).copied().unwrap_or(0)
    }

    pub fn read(&mut self, address: u32) -> u32 {
        match address - BASE {
            offset @ (RESP0..0x30) => self.response[((offset - RESP0) / 4) as usize],
            MISTA => self.rintr & self.stored(IMASK),
            RINTR => self.rintr,
            IDST => self.idst,
            STAS => {
                let level = self.fifo.len().min(0x1fff) as u32;
                let empty = u32::from(level == 0) << 2;
                empty | level << 17
            }
            FIFO | FIFO_HIGH => self.fifo.pop_front().unwrap_or(0),
            offset => self.stored(offset),
        }
    }

    pub fn write(&mut self, address: u32, value: u32, memory: &mut dyn GuestMemory) {
        match address - BASE {
            RINTR => self.rintr &= !value,
            IDST => self.idst &= !value,
            GCTRL => {
                if value & 2 != 0 {
                    self.fifo.clear();
                }
                if value & 1 != 0 {
                    self.collect = None;
                    self.rintr = 0;
                }
                // Resets finish at once.
                self.reg[0] = value & !RESET_BITS;
            }
            DMAC => self.reg[DMAC as usize / 4] = value & !1,
            FIFO | FIFO_HIGH => self.push(value),
            CMDR => {
                self.reg[CMDR as usize / 4] = value & !START;
                if value & START != 0 && value & CLOCK_ONLY == 0 {
                    self.start(value, memory);
                }
            }
            offset => {
                if let Some(register) = self.reg.get_mut(offset as usize / 4) {
                    *register = value;
                }
            }
        }
    }

    fn start(&mut self, command: u32, memory: &mut dyn GuestMemory) {
        self.reg[GCTRL as usize / 4] &= !MEMORY_ACCESS_DONE;
        let (response, data) = self.card.command(command & 0x3f, self.stored(CARG));
        self.collect = None;
        self.response = match response {
            Response::Short(value) => [value, 0, 0, 0],
            // RESP3 holds the most significant word.
            Response::Long([a, b, c, d]) => [d, c, b, a],
            Response::None => [0; 4],
        };
        let expected = command & (RESPONSE_EXPECTED | LONG_RESPONSE);
        if expected != 0 && matches!(response, Response::None) {
            self.rintr |= RESPONSE_TIMEOUT | COMMAND_DONE;
            return;
        }
        self.rintr |= COMMAND_DONE;
        if command & DATA_EXPECTED == 0 {
            return;
        }
        let length = self.stored(BCNTR) as usize;
        let block = self.stored(BLKSZ) as usize;
        let Some(data) = data.filter(|_| length != 0 && block != 0 && length <= MAX_TRANSFER)
        else {
            self.rintr |= DATA_TIMEOUT;
            return;
        };
        let write = command & WRITE != 0;
        let auto_stop = command & AUTO_STOP != 0;
        let by_fifo =
            self.stored(GCTRL) & (ACCESS_BY_AHB) != 0 || self.stored(GCTRL) & DMA_ENABLE == 0;
        self.fifo.clear();
        if by_fifo {
            if write {
                self.collect = Some(Collect {
                    data,
                    length,
                    bytes: Vec::with_capacity(length),
                    auto_stop,
                });
                return;
            }
            let mut bytes = vec![0; length];
            if !self.card.read(&data, &mut bytes) {
                self.rintr |= DATA_TIMEOUT;
                return;
            }
            self.fifo.extend(bytes.chunks(4).map(|c| {
                let mut word = [0; 4];
                word[..c.len()].copy_from_slice(c);
                u32::from_le_bytes(word)
            }));
        } else if !self.dma(&data, write, length, memory) {
            return;
        }
        self.finish(length, auto_stop);
    }

    fn finish(&mut self, length: usize, auto_stop: bool) {
        self.rintr |= DATA_OVER | if auto_stop { AUTO_COMMAND_DONE } else { 0 };
        self.reg[CBCR as usize / 4] = length as u32;
        self.reg[BBCR as usize / 4] = length as u32;
    }

    fn push(&mut self, value: u32) {
        let Some(collect) = self.collect.as_mut() else {
            return;
        };
        collect.bytes.extend_from_slice(&value.to_le_bytes());
        if collect.bytes.len() < collect.length {
            return;
        }
        let collect = self.collect.take().expect("just used");
        if self
            .card
            .write(&collect.data, &collect.bytes[..collect.length])
        {
            self.finish(collect.length, collect.auto_stop);
        } else {
            self.rintr |= DATA_TIMEOUT;
        }
    }

    /// The descriptor list: `(address, length)` of each buffer. Ownership
    /// goes back to the driver.
    fn descriptors(
        &mut self,
        length: usize,
        memory: &mut dyn GuestMemory,
    ) -> Option<Vec<(u32, usize)>> {
        let mut at = self.stored(DLBA);
        let mut buffers = Vec::new();
        let mut covered = 0;
        while covered < length && buffers.len() < MAX_DESCRIPTORS {
            let mut raw = [0u8; 16];
            if !memory.read(at, &mut raw) {
                return None;
            }
            let word = |i: usize| {
                u32::from_le_bytes(raw[i * 4..i * 4 + 4].try_into().expect("four bytes"))
            };
            let (config, size, buffer, next) = (word(0), word(1) as usize, word(2), word(3));
            if config & DESCRIPTOR_OWNED == 0 {
                self.idst |= IDMA_UNAVAILABLE;
                return None;
            }
            let size = match size & (DESCRIPTOR_MAX - 1) {
                0 => DESCRIPTOR_MAX,
                n => n,
            }
            .min(length - covered);
            buffers.push((buffer, size));
            covered += size;
            self.reg[CHDA as usize / 4] = at;
            self.reg[CBDA as usize / 4] = buffer;
            if !memory.write(at, &(config & !DESCRIPTOR_OWNED).to_le_bytes()) {
                return None;
            }
            if config & DESCRIPTOR_LAST != 0 {
                break;
            }
            at = if config & DESCRIPTOR_CHAINED != 0 {
                next
            } else if config & DESCRIPTOR_RING_END != 0 {
                self.stored(DLBA)
            } else {
                at.wrapping_add(16)
            };
        }
        (covered == length).then_some(buffers)
    }

    fn dma(
        &mut self,
        data: &Data,
        write: bool,
        length: usize,
        memory: &mut dyn GuestMemory,
    ) -> bool {
        let mut bytes = vec![0; length];
        let moved = (|| {
            let buffers = self.descriptors(length, memory)?;
            if !write && !self.card.read(data, &mut bytes) {
                return None;
            }
            let mut done = 0;
            for (address, size) in buffers {
                let part = &mut bytes[done..done + size];
                let ok = if write {
                    memory.read(address, part)
                } else {
                    memory.write(address, part)
                };
                ok.then_some(())?;
                done += size;
            }
            (!write || self.card.write(data, &bytes)).then_some(())
        })();
        match moved {
            Some(()) => {
                self.idst |= IDMA_NORMAL | if write { IDMA_TRANSMIT } else { IDMA_RECEIVE };
                self.reg[GCTRL as usize / 4] |= MEMORY_ACCESS_DONE;
                true
            }
            None => {
                self.idst |= IDMA_ABNORMAL | IDMA_BUS_ERROR;
                self.rintr |= DATA_TIMEOUT;
                false
            }
        }
    }
}

#[cfg(test)]
mod tests;
