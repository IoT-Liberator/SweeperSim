// SPDX-License-Identifier: Apache-2.0
//! Transactional robot-map decoder and rigid alignment. Map positions are mm,
//! scene and fit positions are metres. Poses are matched on the MCU clock.
use std::collections::VecDeque;
use std::mem::size_of;

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct MapInfo {
    abi: u32,
    pub(super) size: u32,
    state: u32,
    flags: u32,
    x: u32,
    y: u32,
    w: u32,
    h: u32,
    points: u32,
    pairs: u32,
    revision: u64,
    x_mm: f64,
    y_mm: f64,
    yaw: f64,
    angle: f64,
    tx: f64,
    ty: f64,
    rms: f64,
    peak: f64,
}
/// The room plane, cropped to its own box; all zero while there are none.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct RoomsInfo {
    abi: u32,
    pub(super) size: u32,
    x: u32,
    y: u32,
    w: u32,
    h: u32,
    pub(super) count: u32,
    reserved: u32,
    revision: u64,
}

/// One room: its number, a cell of it near its middle (column and row of the
/// room box) for a label, and how many cells it has.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct RoomLabel {
    pub id: u32,
    pub column: u32,
    pub row: u32,
    pub cells: u32,
}

#[derive(Default)]
pub(super) struct Map {
    info: MapInfo,
    rooms: RoomsInfo,
    pub room_cells: Vec<u8>,
    pub labels: Vec<RoomLabel>,
    pub cells: Vec<u8>,
    pub route: Vec<[f32; 2]>,
    recent: VecDeque<(f64, f64, f64)>,
    pairs: VecDeque<[f64; 4]>,
    last: Option<f64>,
}

impl Map {
    pub fn info(&self) -> MapInfo {
        MapInfo {
            abi: 1,
            size: size_of::<MapInfo>() as u32,
            points: self.route.len() as u32,
            pairs: self.pairs.len() as u32,
            ..self.info
        }
    }
    pub fn rooms(&self) -> RoomsInfo {
        RoomsInfo {
            abi: 1,
            size: size_of::<RoomsInfo>() as u32,
            count: self.labels.len() as u32,
            ..self.rooms
        }
    }
    fn set_rooms(&mut self, at: [usize; 4], cells: Vec<u8>) {
        let [x, y, w, h] = at.map(|v| v as u32);
        if cells.is_empty() && self.room_cells.is_empty() {
            return;
        }
        self.labels = labels(&cells, w as usize);
        self.room_cells = cells;
        self.rooms = RoomsInfo { x, y, w, h, revision: self.rooms.revision + 1, ..self.rooms };
    }
    pub fn remember(&mut self, t: f64, x: f64, y: f64) {
        if self.recent.back().is_some_and(|p| p.0 > t) {
            self.recent.clear();
            self.forget();
        }
        if self.recent.back().is_some_and(|p| p.0 == t) {
            return;
        }
        self.recent.push_back((t, x, y));
        while self.recent.len() > 4096 || self.recent.front().is_some_and(|p| p.0 < t - 12.) {
            self.recent.pop_front();
        }
    }
    fn forget(&mut self) {
        self.pairs.clear();
        self.last = None;
        self.info.flags &= !4;
        self.info.rms = 0.;
        self.info.peak = 0.;
    }
    fn pair(&mut self, t: f64) {
        if self.last.is_some_and(|last| last >= t) {
            return;
        }
        let at = t - 0.7;
        let i = self.recent.partition_point(|p| p.0 <= at);
        if i == 0 || i == self.recent.len() {
            return;
        }
        let (ta, xa, ya) = self.recent[i - 1];
        let (tb, xb, yb) = self.recent[i];
        if tb - ta > 0.4 || tb <= ta {
            return;
        }
        let f = (at - ta) / (tb - ta);
        if self.pairs.len() == 4096 {
            self.pairs.pop_front();
        }
        self.pairs.push_back([
            self.info.x_mm / 1000.,
            self.info.y_mm / 1000.,
            xa + f * (xb - xa),
            ya + f * (yb - ya),
        ]);
        self.last = Some(t);
        if self.pairs.len() < 5 {
            return;
        }
        let n = self.pairs.len() as f64;
        let [a, b, c, d] = [0, 1, 2, 3].map(|i| self.pairs.iter().map(|p| p[i]).sum::<f64>() / n);
        let (mut dot, mut cross, mut xx, mut xy, mut yy) = (0., 0., 0., 0., 0.);
        for &[x, y, u, v] in &self.pairs {
            let (x, y, u, v) = (x - a, y - b, u - c, v - d);
            dot += x * u + y * v;
            cross += x * v - y * u;
            xx += u * u;
            xy += u * v;
            yy += v * v;
        }
        let m = &mut self.info;
        m.flags &= !4;
        if ((xx + yy + (xx - yy).hypot(2. * xy)) / (2. * n)).sqrt() < 0.25
            || dot.hypot(cross) < 1e-12
        {
            return;
        }
        m.angle = cross.atan2(dot);
        let (s, k) = m.angle.sin_cos();
        m.tx = c - a * k + b * s;
        m.ty = d - a * s - b * k;
        m.rms = 0.;
        m.peak = 0.;
        for &[x, y, u, v] in &self.pairs {
            let r = (x * k - y * s + m.tx - u).hypot(x * s + y * k + m.ty - v);
            m.rms += r * r;
            m.peak = m.peak.max(r);
        }
        m.rms = (m.rms / n).sqrt();
        m.flags |= 4;
    }
    pub fn parse(&mut self, line: &str) -> Option<()> {
        let mut words = line.split_ascii_whitespace();
        let kind = words.next()?;
        let get = |key: &str| {
            words
                .clone()
                .filter_map(|s| s.split_once('='))
                .find(|p| p.0 == key)
                .map(|p| p.1)
        };
        let num = |key: &str| get(key)?.parse::<usize>().ok();
        let val = |key: &str| get(key)?.parse::<f64>().ok().filter(|n| n.is_finite());
        match kind {
            "ROBOT_MAP_STATUS" => {
                let state = match get("state")? {
                    "none" => 1,
                    "empty" => 2,
                    "unreadable" => 3,
                    "ok" => 4,
                    _ => 0,
                };
                if state == 1 || state == 2 {
                    self.forget();
                    self.set_rooms([0; 4], Vec::new());
                    self.cells.clear();
                    self.info.w = 0;
                    self.info.h = 0;
                    self.info.revision += 1;
                    if state == 1 {
                        self.info.flags = 0;
                        self.route.clear();
                    }
                }
                self.info.state = state;
            }
            "ROBOT_MAP_POSE" => match get("valid")? {
                "0" => self.info.flags &= !1,
                "1" => {
                    let (x, y, yaw) = (val("x_mm")?, val("y_mm")?, val("yaw")?);
                    self.info.x_mm = x;
                    self.info.y_mm = y;
                    self.info.yaw = yaw;
                    self.info.flags |= 1;
                    if num("path").unwrap_or(0) >= 5 {
                        if let Some(t) = val("t") {
                            self.pair(t)
                        }
                    }
                }
                _ => return None,
            },
            "ROBOT_MAP_PATH" => {
                let (start, end) = (num("from")?, num("to")?);
                if start > end || end > 1_000_000 {
                    return None;
                }
                let mut pts = Vec::new();
                for pair in get("pts")?.split_terminator(';') {
                    let (x, y) = pair.split_once(',')?;
                    let p = [x.parse::<f32>().ok()?, y.parse::<f32>().ok()?];
                    if !p.iter().all(|v| v.is_finite()) || pts.len() >= end - start {
                        return None;
                    }
                    pts.push(p);
                }
                if pts.len() != end - start {
                    return None;
                }
                if start == 0 {
                    self.info.flags &= !2;
                    if end < self.route.len() {
                        self.forget()
                    }
                } else if start != self.route.len() {
                    self.info.flags |= 2;
                }
                self.route.truncate(start);
                self.route.extend(pts);
            }
            "ROBOT_MAP_ROOMS" => {
                let rooms = num("rooms")?;
                if rooms == 0 {
                    self.set_rooms([0; 4], Vec::new());
                    return Some(());
                }
                let (x, y, w, h) = (num("x")?, num("y")?, num("w")?, num("h")?);
                if !(1..=1024).contains(&w)
                    || !(1..=1024).contains(&h)
                    || x > 1024 - w
                    || y > 1024 - h
                    || num("size")? != 1024
                    || val("cell_mm")? != 50.
                {
                    return None;
                }
                let cells = decode_rooms(get("rle")?, w * h)?;
                if cells.iter().filter(|&&id| id != 0).count() != num("cells")?
                    || labels(&cells, w).len() != rooms
                {
                    return None;
                }
                self.set_rooms([x, y, w, h], cells);
            }
            "ROBOT_MAP_GRID" => {
                let (x, y, w, h) = (num("x")?, num("y")?, num("w")?, num("h")?);
                if !(1..=1024).contains(&w)
                    || !(1..=1024).contains(&h)
                    || x > 1024 - w
                    || y > 1024 - h
                    || num("size")? != 1024
                    || val("cell_mm")? != 50.
                {
                    return None;
                }
                let cells = decode(get("rle")?, w * h, num("walls")?, num("free")?)?;
                self.cells = cells;
                self.info.x = x as u32;
                self.info.y = y as u32;
                self.info.w = w as u32;
                self.info.h = h as u32;
                self.info.revision += 1;
            }
            _ => return None,
        }
        Some(())
    }
}

/// Middle cell of each room, by ascending number: the room's cell nearest to
/// the mean of its cells, so that a label never falls outside its room.
fn labels(cells: &[u8], width: usize) -> Vec<RoomLabel> {
    let mut sums = [(0u64, 0u64, 0u64); 32];
    for (i, &id) in cells.iter().enumerate() {
        let sum = &mut sums[(id & 31) as usize];
        *sum = (sum.0 + (i % width.max(1)) as u64, sum.1 + (i / width.max(1)) as u64, sum.2 + 1);
    }
    let mut best = [(u64::MAX, 0usize); 32];
    for (i, &id) in cells.iter().enumerate() {
        let (sx, sy, n) = sums[(id & 31) as usize];
        // Distances scaled by n, in integers.
        let dx = ((i % width.max(1)) as u64 * n).abs_diff(sx);
        let dy = ((i / width.max(1)) as u64 * n).abs_diff(sy);
        let distance = dx * dx + dy * dy;
        let slot = &mut best[(id & 31) as usize];
        if distance < slot.0 {
            *slot = (distance, i);
        }
    }
    (1..32)
        .filter(|&id| sums[id].2 != 0)
        .map(|id| RoomLabel {
            id: id as u32,
            column: (best[id].1 % width.max(1)) as u32,
            row: (best[id].1 / width.max(1)) as u32,
            cells: sums[id].2 as u32,
        })
        .collect()
}

/// Standard base64 with padding; nil beyond `limit` bytes.
fn base64(encoded: &str, limit: usize) -> Option<Vec<u8>> {
    if encoded.len() % 4 != 0 || encoded.len() > limit.div_ceil(3) * 4 {
        return None;
    }
    let mut out = Vec::new();
    let (mut bits, mut value, mut padding) = (0u32, 0u32, 0u32);
    for c in encoded.bytes() {
        if c == b'=' {
            padding += 1;
            continue;
        }
        if padding != 0 {
            return None;
        }
        let n = match c {
            b'A'..=b'Z' => c - b'A',
            b'a'..=b'z' => c - b'a' + 26,
            b'0'..=b'9' => c - b'0' + 52,
            b'+' => 62,
            b'/' => 63,
            _ => return None,
        };
        value = (value << 6) | n as u32;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push((value >> bits) as u8);
        }
    }
    (padding <= 2 && bits == padding * 2 && value & ((1 << bits) - 1) == 0).then_some(out)
}

fn decode(encoded: &str, len: usize, walls: usize, free: usize) -> Option<Vec<u8>> {
    let mut cells = Vec::with_capacity(len);
    let mut counts = [0usize; 4];
    for run in base64(encoded, len)? {
        let count = (run & 63) as usize + 1;
        let state = run >> 6;
        if cells.len() + count > len {
            return None;
        }
        cells.resize(cells.len() + count, state);
        counts[state as usize] += count;
    }
    (cells.len() == len && counts[1] == walls && counts[2] == free).then_some(cells)
}

fn decode_rooms(encoded: &str, len: usize) -> Option<Vec<u8>> {
    let runs = base64(encoded, 2 * len)?;
    if runs.len() % 2 != 0 {
        return None;
    }
    let mut cells = Vec::with_capacity(len);
    for run in runs.chunks_exact(2) {
        let count = run[1] as usize + 1;
        if run[0] > 31 || cells.len() + count > len {
            return None;
        }
        cells.resize(cells.len() + count, run[0]);
    }
    (cells.len() == len).then_some(cells)
}
