// SPDX-License-Identifier: Apache-2.0
//! Shortest paths on the grid (bucket queue) and room segmentation.
use crate::geom::*;
use crate::map::*;

const NB: usize = 128;
const NONE: u32 = u32::MAX;
pub const MAX_PATH: usize = 2048;

pub struct Planner {
    cost: [u32; CELLS],
    parent: [u8; CELLS],
    stamp: [u16; CELLS],
    next: [u32; CELLS],
    prev: [u32; CELLS],
    head: [u32; NB],
    gen: u16,
    queue: [u32; CELLS],
    pub path: [u32; MAX_PATH],
    pub path_len: usize,
}

const DIRS: [(i32, i32, u32); 8] =
    [(1, 0, 10), (-1, 0, 10), (0, 1, 10), (0, -1, 10), (1, 1, 14), (-1, 1, 14), (1, -1, 14), (-1, -1, 14)];

impl Planner {
    pub fn init(&mut self) {
        self.head = [NONE; NB];
        self.gen = 0;
        self.stamp.fill(0);
        self.path_len = 0;
    }

    fn push(&mut self, c: usize, cost: u32) {
        let b = cost as usize % NB;
        self.next[c] = self.head[b];
        self.prev[c] = NONE;
        if self.head[b] != NONE {
            self.prev[self.head[b] as usize] = c as u32;
        }
        self.head[b] = c as u32;
        self.cost[c] = cost;
    }
    fn unlink(&mut self, c: usize) {
        let b = self.cost[c] as usize % NB;
        let (p, n) = (self.prev[c], self.next[c]);
        if p == NONE {
            self.head[b] = n;
        } else {
            self.next[p as usize] = n;
        }
        if n != NONE {
            self.prev[n as usize] = p;
        }
    }

    /// Whether the last search, if it went everywhere, found a way to `c`.
    pub fn reached(&self, c: usize) -> bool {
        self.stamp[c] == self.gen
    }

    /// Nearest (by travel) cell satisfying `goal`; fills `path` from the start
    /// to it. `optimistic` allows driving through unknown cells.
    pub fn search(
        &mut self,
        m: &Map,
        start: usize,
        optimistic: bool,
        goal: impl Fn(&Map, usize) -> bool,
    ) -> Option<usize> {
        self.gen = self.gen.wrapping_add(1);
        if self.gen == 0 {
            self.stamp.fill(0);
            self.gen = 1;
        }
        self.head = [NONE; NB];
        self.path_len = 0;
        self.stamp[start] = self.gen;
        self.parent[start] = 8;
        self.push(start, 0);
        let mut open = 1u32;
        let mut now = 0u32;
        while open > 0 {
            let c = loop {
                let c = self.head[now as usize % NB];
                if c != NONE {
                    break c as usize;
                }
                now += 1;
            };
            self.unlink(c);
            open -= 1;
            // closed: parent keeps the direction, bit 7 marks it done
            self.parent[c] |= 0x80;
            if goal(m, c) {
                self.build(c);
                return Some(c);
            }
            let (ci, cj) = ((c % N) as i32, (c / N) as i32);
            for (d, &(di, dj, step)) in DIRS.iter().enumerate() {
                let (i, j) = (ci + di, cj + dj);
                if !inside(i, j) {
                    continue;
                }
                let n = idx(i, j);
                if self.stamp[n] == self.gen && self.parent[n] & 0x80 != 0 {
                    continue;
                }
                if m.solid(n) {
                    continue;
                }
                let clr = m.clr[n];
                let mut extra = 0;
                if clr < m.clr_body {
                    // Only to get out of where we already are.
                    if clr < m.clr[c] || m.clr[c] >= m.clr_body {
                        continue;
                    }
                    extra += 60;
                } else if clr < m.clr_body + 7 {
                    extra += (m.clr_body + 7 - clr) as u32 * 2;
                }
                if m.unknown(n) {
                    if !optimistic {
                        continue;
                    }
                    extra += 8;
                }
                let cost = now + step + extra;
                if self.stamp[n] != self.gen {
                    self.stamp[n] = self.gen;
                    self.parent[n] = d as u8;
                    self.push(n, cost);
                    open += 1;
                } else if cost < self.cost[n] {
                    self.unlink(n);
                    self.parent[n] = d as u8;
                    self.push(n, cost);
                }
            }
        }
        None
    }

    fn build(&mut self, goal: usize) {
        // Walk back to the start, keeping the last MAX_PATH steps from there.
        let mut len = 0usize;
        let mut c = goal;
        loop {
            len += 1;
            let d = (self.parent[c] & 0x7f) as usize;
            if d >= 8 {
                break;
            }
            c = (c as i32 - (DIRS[d].0 + DIRS[d].1 * N as i32)) as usize;
        }
        let mut c = goal;
        let mut k = len;
        loop {
            k -= 1;
            if k < MAX_PATH {
                self.path[k] = c as u32;
            }
            let d = (self.parent[c] & 0x7f) as usize;
            if d >= 8 {
                break;
            }
            c = (c as i32 - (DIRS[d].0 + DIRS[d].1 * N as i32)) as usize;
        }
        self.path_len = len.min(MAX_PATH);
    }

    /// Extend the path along the lane row of its end, the way with more to do.
    pub fn extend_along_row(&mut self, m: &Map, wanted: impl Fn(&Map, usize) -> bool) {
        if self.path_len == 0 {
            return;
        }
        let end = self.path[self.path_len - 1] as usize;
        let run = |dir: i32| {
            let (mut c, mut last, mut gap, mut count) = (end as i32, 0, 0, 0);
            for k in 1..200 {
                c += dir;
                let u = c as usize;
                if m.solid(u) || m.clr[u] < m.clr_body || m.unknown(u) {
                    break;
                }
                if wanted(m, u) {
                    last = k;
                    count += 1;
                    gap = 0;
                } else {
                    gap += 1;
                }
                if gap > 10 {
                    break;
                }
            }
            (count, last)
        };
        let (a, b) = (run(1), run(-1));
        let (dir, last) = if a.0 >= b.0 { (1, a.1) } else { (-1, b.1) };
        for k in 1..=last {
            if self.path_len >= MAX_PATH {
                break;
            }
            self.path[self.path_len] = (end as i32 + dir * k) as u32;
            self.path_len += 1;
        }
    }

    /// Label rooms: cores are areas at least 0.8 m wide, so doorways separate
    /// them; the cores then grow back over the rest of the free floor.
    pub fn segment(&mut self, m: &mut Map) {
        const CORE: u8 = 26;
        let (i0, j0, i1, j1) = m.bounds();
        for j in j0..=j1 {
            for i in i0..=i1 {
                m.room[idx(i, j)] = 0;
            }
        }
        let mut label = 0u8;
        let mut tail = 0usize;
        for j in j0..=j1 {
            for i in i0..=i1 {
                let s = idx(i, j);
                if m.room[s] != 0 || m.clr[s] < CORE || !m.free(s) || label == 250 {
                    continue;
                }
                label += 1;
                let begin = tail;
                let mut head = tail;
                m.room[s] = label;
                self.queue[tail] = s as u32;
                tail += 1;
                while head < tail {
                    let c = self.queue[head] as usize;
                    head += 1;
                    for n in [c + 1, c - 1, c + N, c - N] {
                        if m.room[n] == 0 && m.clr[n] >= CORE && m.free(n) {
                            m.room[n] = label;
                            self.queue[tail] = n as u32;
                            tail += 1;
                        }
                    }
                }
                if tail - begin < 12 {
                    // too small to be a room: leave it to the neighbours
                    for k in begin..tail {
                        m.room[self.queue[k] as usize] = 255;
                    }
                    tail = begin;
                    label -= 1;
                }
            }
        }
        let mut head = 0;
        while head < tail {
            let c = self.queue[head] as usize;
            head += 1;
            for n in [c + 1, c - 1, c + N, c - N] {
                if (m.room[n] == 0 || m.room[n] == 255) && m.free(n) && tail < CELLS {
                    m.room[n] = m.room[c];
                    self.queue[tail] = n as u32;
                    tail += 1;
                }
            }
        }
    }

    pub fn path_point(&self, k: usize) -> (f32, f32) {
        centre(self.path[k] as usize)
    }

    pub fn path_metres(&self) -> f32 {
        let mut d = 0.0;
        for k in 1..self.path_len {
            let (a, b) = (self.path_point(k - 1), self.path_point(k));
            d += hypotf(a.0 - b.0, a.1 - b.1);
        }
        d
    }
}
