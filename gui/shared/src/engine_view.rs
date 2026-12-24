// SPDX-License-Identifier: Apache-2.0
use crate::strings as s;
use crate::{background::Pending, ffi::*, HZ};
use std::collections::VecDeque;
use std::io::{Read, Seek, SeekFrom};
use std::path::Path;
use std::ptr::null_mut;

pub struct View {
    ptr: usize,
    batch: Vec<Physics>,
    pub motion: Physics,
    pub stats: Stats,
    pub truth: Truth,
    pub soft: Vec<[f32; 10]>,
    pub triangles: usize,
    pub grid: Vec<u8>,
    pub route: Vec<[f32; 2]>,
    pub map: Map,
    pub rooms: Rooms,
    pub room_cells: Vec<u8>,
    pub room_labels: Vec<RoomLabel>,
    pub electrical: Electrical,
    offset: u64,
    /// The next piece of the recording, being read.
    reading: Option<Pending<std::io::Result<Vec<u8>>>>,
    pub marks: [VecDeque<Mark>; 2],
    ranges: [Span; 2],
}
impl Drop for View {
    fn drop(&mut self) {
        unsafe { view_free(self.ptr) }
    }
}
impl View {
    pub fn new(soft: bool) -> Self {
        Self {
            ptr: unsafe { view_create() },
            batch: vec![Physics::default(); 4096],
            stats: Stats {
                size: size_of::<Stats>() as u32,
                ..Default::default()
            },
            truth: Default::default(),
            motion: Default::default(),
            soft: vec![[0.; 10]; if soft { 32768 } else { 0 }],
            triangles: 0,
            grid: Vec::new(),
            route: Vec::new(),
            map: Map::default(),
            rooms: Rooms::default(),
            room_cells: Vec::new(),
            room_labels: Vec::new(),
            offset: 0,
            reading: None,
            electrical: Electrical {
                size: size_of::<Electrical>() as u32,
                ..Default::default()
            },
            marks: Default::default(),
            ranges: Default::default(),
        }
    }
    pub(crate) fn accepted(&self, command: u32) -> crate::Result<bool> {
        match unsafe { view_clean_command(self.ptr, command) } {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(s::fault_invalid_cleaning_command()),
        }
    }
    pub fn cursor(&self, tick: u64) -> Physics {
        let mut p = Physics {
            size: 232,
            ..Default::default()
        };
        unsafe {
            view_cursor(self.ptr, tick, &mut p);
        }
        p
    }
    pub fn history(&self, start: u64, end: u64, n: usize) -> Vec<Physics> {
        let mut rows = vec![Physics::default(); n.clamp(1, 48000)];
        rows[0].size = 232;
        let count =
            unsafe { view_history(self.ptr, start, end, rows.as_mut_ptr(), rows.len() as u32) };
        rows.truncate(count.max(0) as usize);
        rows
    }
    pub fn poll(&mut self, bench: bool, r: &Live) {
        if !bench && r.run == 0 {
            return;
        }
        let mut lost = 0;
        self.batch[0].size = 232;
        let n = unsafe {
            physics(
                bench as u32,
                if bench { self.motion.run } else { r.run },
                self.motion.sequence,
                self.batch.as_mut_ptr(),
                self.batch.len() as u32,
                &mut lost,
            )
        };
        if n > 0 && (bench || self.batch[0].run == r.run) {
            unsafe {
                view_push(self.ptr, self.batch.as_ptr(), n as u32, lost);
                view_stats(self.ptr, &mut self.stats);
            }
            self.motion = self.cursor(u64::MAX);
            if !self.soft.is_empty() {
                let n = unsafe {
                    soft(
                        self.motion.run,
                        self.motion.epoch,
                        self.soft.as_mut_ptr().cast(),
                        self.soft.len() as u32,
                    )
                };
                if n >= 0 {
                    self.triangles = (n as usize).min(self.soft.len())
                }
            }
        }
        let mut t = Truth {
            size: 144,
            ..Default::default()
        };
        if !bench
            && unsafe { truth(&mut t) } == 0
            && t.abi == 1
            && t.sequence > 0
            && t.run == r.run
            && t.epoch == r.epoch
        {
            unsafe {
                view_observe_3d(
                    self.ptr,
                    t.ticks as f64 / HZ,
                    t.x,
                    t.y,
                    t.yaw,
                    t.floor_z + t.z,
                    t.roll,
                    t.pitch,
                );
            }
            self.truth = t;
        } else if bench {
            unsafe {
                view_observe_3d(self.ptr, r.ticks as f64 / HZ, r.x, r.y, r.yaw, 0., 0., 0.);
            }
        }
    }
    pub fn line(&mut self, line: &str, is_map: bool) {
        let n = line.len() as u32;
        unsafe {
            view_clock_line(self.ptr, line.as_ptr(), n);
        }
        if !is_map || unsafe { view_map_line(self.ptr, line.as_ptr(), n) } != 0 {
            return;
        }
        let mut info = Map {
            size: size_of::<Map>() as u32,
            ..Default::default()
        };
        if unsafe { view_map(self.ptr, &mut info) } != 0 {
            return;
        }
        if info.revision != self.map.revision {
            self.grid.resize((info.width * info.height) as usize, 0);
            unsafe {
                view_cells(self.ptr, self.grid.as_mut_ptr(), self.grid.len() as u32);
            }
        }
        if self.map.points != info.points || line.starts_with("ROBOT_MAP_PATH ") {
            self.route.resize(info.points as usize, [0.; 2]);
            unsafe {
                view_route(self.ptr, self.route.as_mut_ptr().cast(), info.points);
            }
        }
        self.map = info;
        self.read_rooms();
    }
    /// The robot's rooms, read again when their revision changed.
    fn read_rooms(&mut self) {
        let size = size_of::<Rooms>() as u32;
        let mut info = Rooms {
            size,
            ..Default::default()
        };
        let null = std::ptr::null_mut();
        if unsafe { view_map_rooms(self.ptr, &mut info, null_mut(), 0, null, 0) } != 0
            || info.revision == self.rooms.revision
        {
            return;
        }
        let cells = if info.count == 0 {
            0
        } else {
            (info.width * info.height) as usize
        };
        self.room_cells.resize(cells, 0);
        self.room_labels
            .resize(info.count as usize, RoomLabel::default());
        unsafe {
            view_map_rooms(
                self.ptr,
                &mut info,
                self.room_cells.as_mut_ptr(),
                cells as u32,
                self.room_labels.as_mut_ptr(),
                info.count,
            );
        }
        self.rooms = info;
    }
    /// The room of the grid's cell `(x, y)`, 0 if none.
    pub fn room(&self, x: u32, y: u32) -> u8 {
        let r = &self.rooms;
        if x < r.x || y < r.y || x - r.x >= r.width || y - r.y >= r.height {
            return 0;
        }
        self.room_cells
            .get(((y - r.y) * r.width + x - r.x) as usize)
            .copied()
            .unwrap_or(0)
    }
    pub fn coverage(&mut self, tick: u64) {
        for side in 0..2 {
            let mut s = Span {
                size: size_of::<Span>() as u32,
                ..Default::default()
            };
            if unsafe { view_sweeps(self.ptr, tick, side as u32, 0, null_mut(), 0, &mut s) } < 0 {
                continue;
            }
            let old = self.ranges[side];
            let layer = &mut self.marks[side];
            if old.revision != s.revision || s.first > old.end || s.end < old.end {
                layer.clear();
            } else if s.first > old.first {
                layer.drain(0..((s.first - old.first) as usize).min(layer.len()));
            }
            let start = s.first + layer.len() as u64;
            if s.end > start {
                let mut rows = vec![Mark::default(); (s.end - start) as usize];
                rows[0].size = size_of::<Mark>() as u32;
                let n = unsafe {
                    view_sweeps(
                        self.ptr,
                        tick,
                        side as u32,
                        start,
                        rows.as_mut_ptr(),
                        rows.len() as u32,
                        &mut s,
                    )
                };
                if n > 0 {
                    layer.extend(rows.into_iter().take(n as usize));
                }
            }
            self.ranges[side] = s;
        }
    }
    pub fn clear_coverage(&mut self) {
        unsafe {
            view_clear_coverage(self.ptr);
        }
    }
    pub(crate) fn finish_power(&mut self, path: &Path) -> std::io::Result<()> {
        while self.electrical.available & 8 == 0 {
            let before = self.offset;
            self.add_power(&recorded(path, self.offset)?)?;
            if self.offset == before {
                return Err(std::io::Error::other(s::fault_incomplete_power_stream()));
            }
        }
        if self.electrical.available & 15 != 15 {
            return Err(std::io::Error::other(s::fault_missing_electrical_channels()));
        }
        Ok(())
    }
    /// Follow the recording without waiting for it: take the piece that was
    /// read, else ask for the next one.
    pub(crate) fn read_power(&mut self, path: &Path) -> std::io::Result<()> {
        if self.electrical.available & 8 != 0 {
            return Ok(());
        }
        match &self.reading {
            Some(reading) => {
                if let Some(chunk) = reading.take() {
                    self.reading = None;
                    self.add_power(&chunk?)?;
                }
            }
            None => {
                let (path, offset) = (path.to_owned(), self.offset);
                self.reading = Some(Pending::run(move || recorded(&path, offset)));
            }
        }
        Ok(())
    }
    fn add_power(&mut self, chunk: &[u8]) -> std::io::Result<()> {
        if chunk.is_empty() {
            return Ok(());
        }
        if unsafe { view_telemetry(self.ptr, chunk.as_ptr(), chunk.len() as u32) } != 0 {
            return Err(std::io::Error::other(s::fault_invalid_tlm2_stream()));
        }
        self.offset += chunk.len() as u64;
        unsafe {
            view_electrical(self.ptr, &mut self.electrical);
        }
        Ok(())
    }
}

/// The recording's bytes from `offset` on, up to a piece of 512 KiB.
fn recorded(path: &Path, offset: u64) -> std::io::Result<Vec<u8>> {
    let mut file = std::fs::File::open(path)?;
    file.seek(SeekFrom::Start(offset))?;
    let mut chunk = vec![0; 524288];
    let n = file.read(&mut chunk)?;
    chunk.truncate(n);
    Ok(chunk)
}

#[cfg(test)]
mod tests {
    #[test]
    fn accepted_command_state_is_local_and_non_destructive_on_query() {
        let a = super::View::new(false);
        let b = super::View::new(false);
        assert!(a.accepted(1).unwrap());
        assert!(!b.accepted(0).unwrap());
        assert!(a.accepted(0).unwrap());
        assert!(!a.accepted(1).unwrap());
        assert!(a.accepted(3).unwrap());
        assert!(!a.accepted(2).unwrap());
        assert!(a.accepted(4).unwrap());
    }
}

#[cfg(test)]
mod room_tests {
    use super::*;

    #[test]
    fn a_synthetic_division_is_read_and_cleared() {
        let mut view = View::new(false);
        // A 6 x 2 box of floor: three cells of room 1, three of room 2.
        view.line(
            "ROBOT_MAP_GRID t=1 x=500 y=600 w=6 h=2 cell_mm=50 size=1024 walls=0 free=12 rle=iw==",
            true,
        );
        view.line("ROBOT_MAP_ROOMS t=2 x=500 y=600 w=6 h=2 cell_mm=50 size=1024 rooms=2 cells=12 rle=AQICAgECAgI=", true);
        assert_eq!(
            view.room_labels
                .iter()
                .map(|l| (l.id, l.cells))
                .collect::<Vec<_>>(),
            [(1, 6), (2, 6)]
        );
        assert_eq!(
            (
                view.room(500, 600),
                view.room(505, 601),
                view.room(499, 600)
            ),
            (1, 2, 0)
        );
        view.line("ROBOT_MAP_ROOMS t=3 rooms=0", true);
        assert!(view.room_labels.is_empty() && view.room(500, 600) == 0);
    }
}
