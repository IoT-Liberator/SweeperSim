// SPDX-License-Identifier: Apache-2.0
//! The map the K10+'s network program holds, read from the processor's memory
//! while the guest goes on writing it. All of that memory is the guest's: every
//! address and size in it is checked, and the work on it is bounded.
//!
//! It is that program's copy of the mapping program's map, cut to what is
//! known: stop the network program and the grid stays as it was, though the
//! robot goes on mapping. The mapping program's own grids have another form.
//!
//! The network program keeps its grid in a record that begins at an 8-byte boundary:
//! the cell size (f32, 0.05 m), width and height (i32), x and y of the outer
//! corner of the first cell (f32, m), four unused bytes, then the addresses
//! (64 bits each) at which the cells begin, end, and their room ends. The cells
//! are width x height bytes, row by row from the lowest y: 0 free, 100 wall,
//! 255 unknown. The addresses are the program's own: the guest's page tables
//! (4 KiB pages, three levels) say which memory is behind them. The cells may
//! lie in a 2 MiB or 1 GiB block; a record in one is not found, as the search
//! climbs from a record's page through tables of pages only.

use super::pose;
use crate::{
    host::{MapGrid, MapRead, MAP_EMPTY, MAP_NONE, MAP_OK, MAP_UNPLACED},
    observe::readouts::Readouts,
    robot_classes::MapRequest,
    tick,
};
use std::{
    collections::{HashMap, HashSet},
    ops::Deref,
    sync::{
        atomic::{AtomicU64, Ordering::Relaxed},
        mpsc::{sync_channel, SyncSender},
        Arc,
    },
    time::Duration,
};
use sweepersim_error::{Context, Error};

/// The processor's memory, from address 0, in words another program may be
/// writing.
pub(super) type Ram = [AtomicU64];

pub(super) const PAGE: u64 = 4096;
/// The bits of a page table's entry that give an address, and those that say it
/// leads to a table or a page.
const ADDRESS: u64 = 0x0000_ffff_ffff_f000;
const LEADS_ON: u64 = 3;
/// What an entry above the last level says that is itself a block of memory.
const BLOCK: u64 = 1;
pub(super) const CELL_M: f64 = 0.05;
/// The words of a record, and the widest and largest grid taken for one.
const RECORD_WORDS: usize = 6;
const SIDES: std::ops::RangeInclusive<u64> = 8..=2000;
const MOST_CELLS: u64 = 1 << 20;
/// Records followed in one search, and entries followed to one page.
const RECORDS: usize = 64;
const PARENTS: usize = 16;
/// Between the two reads that must agree.
pub(super) const SETTLE: Duration = Duration::from_millis(2);
/// Reads that show no change before the grid is searched for again: the one
/// held may be a left-over.
const UNCHANGED: u32 = 20;
/// Reads left out after a search that found nothing.
const PAUSE: u32 = 4;
/// The longest time between two reads of the pose, in which the robot drives
/// some 5 cm; the grid is read only as often as asked.
const POSE_TICKS: u64 = tick::PER_SECOND / 5;

/// Where a record is: the page of its program's top table, and its address in
/// that program.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
struct Place {
    table: u64,
    address: u64,
}

#[derive(PartialEq)]
struct Record {
    width: u64,
    height: u64,
    origin: [f32; 2],
    cells: u64,
}

impl Record {
    fn parse(words: [u64; RECORD_WORDS]) -> Option<Self> {
        let [first, second, third, begin, end, room] = words;
        let (width, height) = (first >> 32, second & 0xffff_ffff);
        let origin = [
            f32::from_bits((second >> 32) as u32),
            f32::from_bits(third as u32),
        ];
        let sized = first as u32 == (CELL_M as f32).to_bits()
            && SIDES.contains(&width)
            && SIDES.contains(&height)
            && width * height <= MOST_CELLS;
        let placed = origin.iter().all(|v| v.is_finite() && v.abs() < 100.0);
        let held = (1..1 << 39).contains(&begin)
            && end.checked_sub(begin) == Some(width * height)
            && room >= end;
        (sized && placed && held).then_some(Self {
            width,
            height,
            origin,
            cells: begin,
        })
    }
}

/// The word at the physical address `at`.
fn word(ram: &Ram, at: u64) -> Option<u64> {
    ram.get(usize::try_from(at / 8).ok()?)
        .map(|word| word.load(Relaxed))
}

/// The physical address behind `address` of the program whose top table is in
/// page `table`.
fn translate(ram: &Ram, table: u64, address: u64) -> Option<u64> {
    let mut at = table.checked_mul(PAGE)?;
    for shift in [30, 21, 12] {
        let entry = word(ram, at + (address >> shift & 511) * 8)?;
        if shift > 12 && entry & LEADS_ON == BLOCK {
            let within = (1 << shift) - 1;
            return Some((entry & ADDRESS & !within) + (address & within));
        }
        if entry & LEADS_ON != LEADS_ON {
            return None;
        }
        at = entry & ADDRESS;
    }
    Some(at + address % PAGE)
}

/// `length` bytes from `from`, which is a multiple of 8 or not.
fn copy(ram: &Ram, table: u64, from: u64, length: u64) -> Option<Vec<u8>> {
    let mut bytes = Vec::with_capacity(length as usize);
    let end = from.checked_add(length)?;
    let mut address = from;
    while address < end {
        let at = translate(ram, table, address)?;
        let here = (PAGE - address % PAGE).min(end - address);
        let words =
            ram.get(usize::try_from(at / 8).ok()?..usize::try_from((at + here).div_ceil(8)).ok()?)?;
        let held = words
            .iter()
            .flat_map(|word| word.load(Relaxed).to_le_bytes());
        bytes.extend(held.skip((at % 8) as usize).take(here as usize));
        address += here;
    }
    Some(bytes)
}

/// The record at `place` and its cells.
fn once(ram: &Ram, place: Place) -> Option<(Record, Vec<u8>)> {
    let bytes = copy(ram, place.table, place.address, RECORD_WORDS as u64 * 8)?;
    let words =
        std::array::from_fn(|i| u64::from_le_bytes(std::array::from_fn(|j| bytes[i * 8 + j])));
    let record = Record::parse(words)?;
    let cells = copy(ram, place.table, record.cells, record.width * record.height)?;
    Some((record, cells))
}

/// A grid read twice alike. A buffer with neither a wall nor an unknown cell
/// is one still to be filled.
struct Snapshot {
    record: Record,
    cells: Vec<u8>,
}

impl Snapshot {
    fn of(ram: &Ram, place: Place) -> Option<Self> {
        let (record, cells) = once(ram, place)?;
        if !cells.iter().any(|&cell| cell == 100 || cell == 255) {
            return None;
        }
        std::thread::sleep(SETTLE);
        let (again, cells_again) = once(ram, place)?;
        (again == record && cells_again == cells).then_some(Self { record, cells })
    }

    /// Its walls, then its known cells: more of them is more of a map.
    fn known(&self) -> (usize, usize) {
        let walls = self.cells.iter().filter(|&&cell| cell == 100).count();
        (
            walls,
            self.cells.iter().filter(|&&cell| cell != 255).count(),
        )
    }

    fn grid(&self) -> Option<MapGrid> {
        let origin = self.record.origin.map(f64::from);
        MapGrid::of_known(
            origin,
            CELL_M,
            self.record.width as usize,
            &self.cells,
            |cell| match cell {
                255 => 0,
                100 => 1,
                0 => 2,
                _ => 3,
            },
        )
    }
}

/// For each of `pages`, the physical addresses of the table entries that lead
/// to it.
fn parents(ram: &Ram, pages: impl Iterator<Item = u64>) -> HashMap<u64, Vec<u64>> {
    let mut parents: HashMap<u64, Vec<u64>> = pages.map(|page| (page, Vec::new())).collect();
    if parents.is_empty() {
        return parents;
    }
    for (index, word) in ram.iter().enumerate() {
        let entry = word.load(Relaxed);
        if entry & LEADS_ON == LEADS_ON {
            if let Some(held) = parents
                .get_mut(&((entry & ADDRESS) / PAGE))
                .filter(|held| held.len() < PARENTS)
            {
                held.push(index as u64 * 8);
            }
        }
    }
    parents
}

/// Where records stand: found in memory, then climbed up the page tables from
/// their page to their program's top table.
fn places(ram: &Ram) -> HashSet<Place> {
    let start = (CELL_M as f32).to_bits();
    let records: Vec<u64> = ram
        .windows(2)
        .enumerate()
        .filter(|(_, pair)| pair[0].load(Relaxed) as u32 == start)
        .filter(|(_, pair)| {
            let (width, height) = (
                pair[0].load(Relaxed) >> 32,
                pair[1].load(Relaxed) & 0xffff_ffff,
            );
            SIDES.contains(&width) && SIDES.contains(&height)
        })
        .map(|(index, _)| index as u64 * 8)
        .take(RECORDS)
        .collect();
    let pages = |entries: &HashMap<u64, Vec<u64>>| {
        entries
            .values()
            .flatten()
            .map(|at| at / PAGE)
            .collect::<HashSet<_>>()
    };
    let lowest = parents(ram, records.iter().map(|at| at / PAGE));
    let middle = parents(ram, pages(&lowest).into_iter());
    let top = parents(ram, pages(&middle).into_iter());
    // Which of a table's 512 entries it is.
    let index = |entry: u64| entry % PAGE / 8;
    let above = |held: &'_ HashMap<u64, Vec<u64>>, at: u64| {
        held.get(&(at / PAGE)).cloned().unwrap_or_default()
    };
    let mut places = HashSet::new();
    for &record in &records {
        for third in above(&lowest, record) {
            for second in above(&middle, third) {
                for first in above(&top, second) {
                    let address = index(first) << 30
                        | index(second) << 21
                        | index(third) << 12
                        | record % PAGE;
                    places.insert(Place {
                        table: first / PAGE,
                        address,
                    });
                }
            }
        }
    }
    places
}

/// Finds the grid again and again: first where it was last, else anywhere.
#[derive(Default)]
pub(super) struct Finder {
    place: Option<Place>,
    /// The cells last read, and how many reads have shown them.
    cells: Vec<u8>,
    unchanged: u32,
    /// Reads still to be left out.
    pause: u32,
}

impl Finder {
    /// The box of known cells of the grid as it is now; `Some(None)` while no
    /// cell is known. `None` when no grid can be trusted: keep the last one.
    pub(super) fn read(&mut self, ram: &Ram) -> Option<Option<MapGrid>> {
        if self.unchanged >= UNCHANGED {
            (self.place, self.unchanged) = (None, 0);
        }
        let held = self.place.and_then(|place| Snapshot::of(ram, place));
        let snapshot = match held {
            Some(snapshot) => snapshot,
            None if self.pause > 0 => {
                self.pause -= 1;
                return None;
            }
            None => {
                let found = places(ram)
                    .into_iter()
                    .filter_map(|place| Some((place, Snapshot::of(ram, place)?)))
                    .max_by_key(|(place, snapshot)| (snapshot.known(), place.address));
                let Some((place, snapshot)) = found else {
                    self.pause = PAUSE;
                    return None;
                };
                // A grid with no known cell may be one that is never used.
                if snapshot.known() == (0, 0) {
                    (self.place, self.pause) = (None, PAUSE);
                } else {
                    self.place = Some(place);
                }
                snapshot
            }
        };
        self.unchanged = if snapshot.cells == self.cells {
            self.unchanged + 1
        } else {
            0
        };
        let grid = snapshot.grid();
        self.cells = snapshot.cells;
        Some(grid)
    }
}

/// What the reads so far have told.
struct Reader {
    grid: Finder,
    pose: pose::Finder,
    track: pose::Track,
    status: u32,
    /// Whether a pose is held to be the program's.
    placed: bool,
}

impl Default for Reader {
    fn default() -> Self {
        let status = MAP_NONE;
        Self {
            grid: Default::default(),
            pose: Default::default(),
            track: Default::default(),
            status,
            placed: false,
        }
    }
}

impl Reader {
    /// What memory tells at `due`; the grid only where it is due too.
    fn read(&mut self, ram: &Ram, due: Due) -> Option<MapRead> {
        let grid = due.grid.then(|| self.grid.read(ram)).flatten();
        if let Some(grid) = &grid {
            self.status = if grid.is_some() { MAP_OK } else { MAP_EMPTY };
        }
        let (mut pose, mut path, mut restarted) = (None, None, false);
        match self.pose.read(ram) {
            Some(Some(believed)) => {
                self.placed = true;
                let step = self.track.take(believed, due.truth);
                restarted = step.restarted;
                if let Some((believed, way)) = step.moved {
                    (pose, path) = (Some((true, believed)), Some(way));
                }
            }
            Some(None) if self.placed => {
                (self.placed, self.track, restarted) = (false, Default::default(), true);
                pose = Some((false, [0.0; 3]));
            }
            _ => {}
        }
        if grid.is_none() && pose.is_none() && !restarted {
            return None;
        }
        let why = if self.placed { "" } else { MAP_UNPLACED };
        Some(MapRead {
            grid: grid.flatten(),
            truth: path.as_ref().map(|_| [due.truth[0], due.truth[1]]),
            pose,
            path,
            restarted,
            ..MapRead::state(due.ns, self.status, why)
        })
    }
}

/// A read to be made: the run's time, where the robot truly is then, and
/// whether the grid is wanted with the pose.
#[derive(Clone, Copy)]
struct Due {
    ns: u64,
    truth: pose::Pose,
    grid: bool,
}

/// Has the grid and the pose read on a thread of its own, every so often while
/// an app asks for the robot's map, and posts what it finds: neither the guest
/// nor the body waits.
pub(super) struct Reading {
    request: MapRequest,
    /// The period asked for, and when the next read of the grid and of the
    /// pose are due, in ticks.
    every: Option<u64>,
    next: u64,
    next_pose: u64,
    due: SyncSender<Due>,
}

impl Reading {
    pub(super) fn start(
        ram: impl Deref<Target = Ram> + Send + 'static,
        request: MapRequest,
        readouts: Arc<Readouts>,
    ) -> Result<Self, Error> {
        let (due, reads) = sync_channel(1);
        // Another run's map and fit are not this one's.
        readouts.posted.map(&MapRead {
            restarted: true,
            ..MapRead::state(0, MAP_NONE, MAP_UNPLACED)
        });
        let thread = std::thread::Builder::new().name("k10-map".into());
        let spawned = thread.spawn(move || {
            let mut reader = Reader::default();
            for due in reads {
                if let Some(read) = reader.read(&ram, due) {
                    readouts.posted.map(&read);
                }
            }
        });
        spawned.context("the map's reader")?;
        Ok(Self {
            request,
            every: None,
            next: 0,
            next_pose: 0,
            due,
        })
    }

    /// The run stands at tick `now`, `ns` on its clock, and the robot truly at
    /// `truth`.
    pub(super) fn at(&mut self, now: u64, ns: u64, truth: pose::Pose) {
        if let Some(period) = self.request.take() {
            self.every = period.map(|seconds| ((seconds * tick::PER_SECOND as f64) as u64).max(1));
            (self.next, self.next_pose) = (now, now);
        }
        let Some(every) = self.every.filter(|_| now >= self.next_pose) else {
            return;
        };
        let grid = now >= self.next;
        // A read still under way stands for this one, but not for the grid.
        let sent = self.due.try_send(Due { ns, truth, grid }).is_ok();
        self.next_pose = now + every.min(POSE_TICKS);
        if grid && sent {
            self.next = now + every;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::host::MapHead;

    /// The first page of the program's top table.
    const TOP: u64 = 1;
    const RECORD: u64 = 0x5_0001_0ff0;
    const CELLS: u64 = 0x5_0100_0800;

    /// Memory with one program's page tables; its pages are handed out from the
    /// top, so that neighbours of the program are not neighbours here.
    struct Guest {
        ram: Vec<AtomicU64>,
        free: u64,
    }

    impl Guest {
        fn new() -> Self {
            let pages = 1024;
            Self {
                ram: (0..pages * PAGE / 8).map(|_| AtomicU64::new(0)).collect(),
                free: pages - 1,
            }
        }

        fn page(&mut self) -> u64 {
            self.free -= 1;
            self.free + 1
        }

        fn word(&self, at: u64) -> u64 {
            self.ram[(at / 8) as usize].load(Relaxed)
        }

        fn set_word(&self, at: u64, word: u64) {
            self.ram[(at / 8) as usize].store(word, Relaxed);
        }

        /// The table entry of the page of `address`, its tables made as needed.
        fn entry(&mut self, address: u64) -> u64 {
            let mut table = TOP * PAGE;
            for shift in [30, 21] {
                let at = table + (address >> shift & 511) * 8;
                if self.word(at) == 0 {
                    let next = self.page();
                    self.set_word(at, next * PAGE | 3);
                }
                table = self.word(at) & !(PAGE - 1);
            }
            table + (address >> 12 & 511) * 8
        }

        /// The memory behind `address`, a page taken for it at first use.
        fn physical(&mut self, address: u64) -> u64 {
            let entry = self.entry(address);
            if self.word(entry) == 0 {
                let page = self.page();
                self.set_word(entry, page * PAGE | 3);
            }
            (self.word(entry) & !(PAGE - 1)) + address % PAGE
        }

        fn write(&mut self, address: u64, bytes: &[u8]) {
            for (i, &byte) in bytes.iter().enumerate() {
                let at = self.physical(address + i as u64);
                let shift = at % 8 * 8;
                self.set_word(
                    at,
                    self.word(at) & !(0xff << shift) | u64::from(byte) << shift,
                );
            }
        }

        /// A record at `record` of cells at `cells`, `width` wide.
        fn grid(&mut self, record: u64, cells_at: u64, width: u32, origin: [f32; 2], cells: &[u8]) {
            let height = cells.len() as u32 / width;
            let mut bytes = Vec::new();
            bytes.extend(0.05f32.to_le_bytes());
            bytes.extend(width.to_le_bytes());
            bytes.extend(height.to_le_bytes());
            bytes.extend(origin[0].to_le_bytes());
            bytes.extend(origin[1].to_le_bytes());
            bytes.extend([0; 4]);
            for address in [
                cells_at,
                cells_at + cells.len() as u64,
                cells_at + cells.len() as u64,
            ] {
                bytes.extend(address.to_le_bytes());
            }
            self.write(record, &bytes);
            self.write(cells_at, cells);
        }
    }

    /// 90 x 100 cells, over three pages: unknown but for a room with a wall on
    /// its left and floor to the right of it.
    fn room() -> Vec<u8> {
        let mut cells = vec![255; 90 * 100];
        for y in 10..90 {
            cells[y * 90 + 20] = 100;
            cells[y * 90 + 21..y * 90 + 60].fill(0);
        }
        cells[10 * 90 + 59] = 50;
        cells
    }

    fn classes(grid: &MapGrid) -> Vec<u8> {
        grid.cells.chunks_exact(2).map(|cell| cell[0]).collect()
    }

    fn found(guest: &Guest, finder: &mut Finder) -> MapGrid {
        finder
            .read(&guest.ram)
            .expect("a grid")
            .expect("known cells")
    }

    #[test]
    fn a_grid_over_scattered_pages_is_read_the_right_way_up() {
        let mut guest = Guest::new();
        guest.grid(RECORD, CELLS, 90, [-2.0, -1.0], &room());
        let grid = found(&guest, &mut Finder::default());
        assert_eq!((grid.width, grid.height, grid.cell), (40, 80, 0.05));
        assert!((grid.left + 1.0).abs() < 1e-6 && (grid.bottom + 0.5).abs() < 1e-6);
        let cells = classes(&grid);
        // The wall is on the left; the odd value stands in the lowest row.
        assert_eq!(&cells[..2], [1, 2]);
        assert_eq!((cells[39], cells[79]), (3, 2));
    }

    #[test]
    fn a_buffer_of_zeros_and_a_record_nothing_maps_are_not_the_map() {
        let mut guest = Guest::new();
        guest.grid(
            0x6_0000_0000,
            0x6_0100_0000,
            100,
            [0.0; 2],
            &vec![0; 100 * 100],
        );
        // A left-over copy of a record in a page no table points at.
        let lost = guest.page() * PAGE;
        guest.set_word(lost, u64::from(0.05f32.to_bits()) | 90 << 32);
        guest.set_word(lost + 8, 100);
        let mut finder = Finder::default();
        assert!(finder.read(&guest.ram).is_none());
        guest.grid(RECORD, CELLS, 90, [0.0; 2], &room());
        // The search that found nothing is not repeated at once.
        let left_out = (0..)
            .take_while(|_| finder.read(&guest.ram).is_none())
            .count();
        assert_eq!(left_out, PAUSE as usize);
    }

    #[test]
    fn a_grid_with_no_known_cell_is_empty() {
        let mut guest = Guest::new();
        guest.grid(RECORD, CELLS, 90, [0.0; 2], &[255; 900]);
        assert!(matches!(Finder::default().read(&guest.ram), Some(None)));
    }

    #[test]
    fn a_half_written_grid_is_not_taken_and_a_moved_one_is_followed() {
        let mut guest = Guest::new();
        guest.grid(RECORD, CELLS, 90, [0.0; 2], &room());
        let mut finder = Finder::default();
        found(&guest, &mut finder);
        // The width is new, the cells are the old ones.
        let first = guest.physical(RECORD);
        guest.set_word(first, u64::from(0.05f32.to_bits()) | 91 << 32);
        assert!(finder.read(&guest.ram).is_none());
        // The record again, its cells elsewhere.
        guest.grid(RECORD, CELLS + 0x10_0000, 90, [0.0; 2], &room());
        assert_eq!(found(&guest, &mut finder).width, 40);
        // The same address, another page behind it.
        let (entry, page) = (guest.entry(RECORD), guest.page());
        let old = guest.word(entry) & !(PAGE - 1);
        for at in (0..PAGE).step_by(8) {
            guest.set_word(page * PAGE + at, guest.word(old + at));
            guest.set_word(old + at, 0);
        }
        guest.set_word(entry, page * PAGE | 3);
        assert_eq!(found(&guest, &mut finder).width, 40);
    }

    /// The first 2 MiB of the memory mapped as one block, then as the start of
    /// a block of 1 GiB.
    #[test]
    fn cells_in_a_block_are_followed() {
        for (shift, cells_at) in [(21, 0x5_0200_0000u64), (30, 0x7_0000_0000)] {
            let mut guest = Guest::new();
            let mut table = TOP * PAGE;
            if shift == 21 {
                guest.entry(cells_at);
                table = guest.word(table + (cells_at >> 30 & 511) * 8) & !(PAGE - 1);
            }
            guest.set_word(table + (cells_at >> shift & 511) * 8, BLOCK);
            // Memory the guest's pages are not handed out from.
            let held = 0x10_0000;
            guest.grid(RECORD, CELLS, 90, [0.0; 2], &room());
            for (at, eight) in (held..).step_by(8).zip(room().chunks(8)) {
                guest.set_word(
                    at,
                    u64::from_le_bytes(std::array::from_fn(|i| eight.get(i).copied().unwrap_or(0))),
                );
            }
            let record = guest.physical(RECORD);
            for (i, address) in [
                cells_at + held,
                cells_at + held + 9000,
                cells_at + held + 9000,
            ]
            .iter()
            .enumerate()
            {
                guest.set_word(record + 24 + i as u64 * 8, *address);
            }
            assert_eq!(
                found(&guest, &mut Finder::default()).width,
                40,
                "block of 1 << {shift}"
            );
        }
    }

    #[test]
    fn the_map_is_posted_only_while_it_is_asked_for() {
        let mut guest = Guest::new();
        guest.grid(RECORD, CELLS, 90, [0.0; 2], &room());
        let readouts = Arc::new(Readouts::default());
        readouts.posted.keep();
        let request = MapRequest::default();
        let mut reading = Reading::start(guest.ram, request.clone(), readouts.clone()).unwrap();
        let mut block = vec![0; 1 << 16];
        let mut posted = || {
            let taken = readouts.posted.read_map(0, &mut block).unwrap();
            let (head, ..) = MapHead::split(&block[..taken.count]).unwrap();
            assert!(head.why.starts_with(b"unplaced\0"));
            (head.status, head.width, head.pose_valid, head.fitted)
        };
        reading.at(0, 0, [0.0; 3]);
        std::thread::sleep(Duration::from_millis(20));
        assert_eq!(posted(), (MAP_NONE, 0, 0, 0));
        request.ask(Some(2.0));
        reading.at(1, 1, [0.0; 3]);
        let started = std::time::Instant::now();
        while posted().0 != MAP_OK {
            assert!(started.elapsed() < Duration::from_secs(10));
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(posted(), (MAP_OK, 40, 0, 0));
        assert_eq!(reading.next, 1 + 2 * tick::PER_SECOND);
        request.ask(None);
        reading.at(reading.next, 3, [0.0; 3]);
        assert_eq!(reading.every, None);
    }

    /// The robot drives along x, its map's frame the scene's shifted.
    #[test]
    fn a_pose_in_memory_lays_the_map_over_the_scene() {
        let mut guest = Guest::new();
        guest.grid(RECORD, CELLS, 90, [0.0; 2], &room());
        let readouts = Readouts::default();
        readouts.posted.keep();
        let mut reader = Reader::default();
        let mut block = vec![0; 1 << 16];
        let mut read = |guest: &mut Guest, step: u32, described: bool| {
            let believed = [step as f32 * 0.1, 0.0, 0.0];
            let mut bytes = Vec::new();
            for word in [
                40f32.to_bits(),
                40f32.to_bits(),
                800 * u32::from(described),
                800,
            ] {
                bytes.extend(word.to_le_bytes());
            }
            bytes.extend(believed.into_iter().flat_map(f32::to_le_bytes));
            guest.write(0x5_0200_004c, &bytes);
            let truth = [1.0 + f64::from(believed[0]), 2.0, 0.0];
            let ns = u64::from(step) * 500_000_000;
            if let Some(read) = reader.read(
                &guest.ram,
                Due {
                    ns,
                    truth,
                    grid: true,
                },
            ) {
                readouts.posted.map(&read);
            }
            let taken = readouts.posted.read_map(0, &mut block).unwrap();
            MapHead::split(&block[..taken.count]).unwrap().0
        };
        for step in 0..12 {
            read(&mut guest, step, true);
        }
        let head = read(&mut guest, 12, true);
        assert_eq!(
            (head.status, head.width, head.pose_valid, head.fitted),
            (MAP_OK, 40, 1, 1)
        );
        assert!(
            (head.tx - 1.0).abs() < 1e-6 && (head.ty - 2.0).abs() < 1e-6 && head.angle.abs() < 1e-6,
            "{head:?}"
        );
        assert!(head.why.starts_with(b"\0"));
        // The description is gone: no pose, and no fit of it left.
        let head = read(&mut guest, 13, false);
        assert_eq!(
            (head.width, head.pose_valid, head.pairs, head.fitted),
            (40, 0, 0, 0)
        );
        assert!(head.why.starts_with(b"unplaced\0"));
    }

    #[test]
    fn memory_without_a_grid_or_with_nonsense_gives_none() {
        let guest = Guest::new();
        let mut finder = Finder::default();
        assert!(finder.read(&guest.ram).is_none());
        assert!(finder.read(&guest.ram[..0]).is_none());
        // Records whose sizes and addresses lead nowhere, and table entries
        // that point anywhere, also back at themselves.
        let mut state = 1u64;
        for (i, word) in guest.ram.iter().enumerate() {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1);
            word.store(
                match i % 8 {
                    0 => u64::from(0.05f32.to_bits()) | 2000 << 32,
                    1 => 2000,
                    3 | 4 => u64::MAX - state % 3,
                    _ => (state >> 40) % 1100 * PAGE | 3,
                },
                Relaxed,
            );
        }
        assert!(finder.read(&guest.ram).is_none());
    }
}
