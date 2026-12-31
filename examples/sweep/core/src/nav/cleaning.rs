// SPDX-License-Identifier: Apache-2.0
//! The cleaning job: choose a room, follow its walls, sweep its lanes.
use super::*;

impl Ap {
    pub(super) fn lane_wanted(&self, room: u8) -> impl Fn(&Map, usize) -> bool {
        let lane = self.lane;
        move |m: &Map, c: usize| {
            (c / N) % lane == 0
                && m.flags[c] & (COVERED | SKIP) == 0
                && m.clr[c] >= m.clr_body
                && m.free(c)
                && (room == 0 || m.room[c] == room)
                && (m.flags[c + 1] & COVERED == 0 || m.flags[c - 1] & COVERED == 0)
        }
    }

    pub(super) fn ring_wanted(room: u8) -> impl Fn(&Map, usize) -> bool {
        move |m: &Map, c: usize| {
            m.clr[c] >= m.clr_body
                && m.clr[c] <= m.clr_body + 3
                && m.flags[c] & (TRACED | SKIP) == 0
                && m.free(c)
                && (room == 0 || m.room[c] == room)
        }
    }

    pub(super) fn frontier(m: &Map, c: usize) -> bool {
        m.clr[c] >= m.clr_body
            && m.free(c)
            && m.flags[c] & (SKIP | COVERED) == 0
            && [(2, 0), (-2, 0), (0, 2), (0, -2)].iter().any(|&(di, dj)| {
                // Two cells on may be past the edge of the map.
                let (i, j) = ((c % N) as i32 + di, (c / N) as i32 + dj);
                inside(i, j) && m.unknown(idx(i, j)) && m.flags[idx(i, j)] & SKIP == 0
            })
    }

    pub(super) fn count(&self, pred: impl Fn(&Map, usize) -> bool) -> u32 {
        let (i0, j0, i1, j1) = self.map.bounds();
        let mut n = 0;
        for j in j0..=j1 {
            for i in i0..=i1 {
                if pred(&self.map, idx(i, j)) {
                    n += 1;
                }
            }
        }
        n
    }

    /// Floor the map knows the body could stand on, not yet covered, that no
    /// way leads to from here; m².
    pub(super) fn cut_off(&mut self) -> f32 {
        self.map.update_clearance();
        let start = cell_at(self.slam.pose.x, self.slam.pose.y);
        // a search without a goal goes everywhere there is a way to
        self.plan.search(&self.map, start, false, |_, _| false);
        let left = self
            .count(|m, c| m.free(c) && m.clr[c] >= m.clr_body && m.flags[c] & COVERED == 0 && !self.plan.reached(c));
        left as f32 * RES * RES
    }

    /// Drop what contacts and escapes marked; drops stay.
    pub(super) fn forget_marks(&mut self) {
        for f in self.map.flags.iter_mut() {
            *f &= !(NOGO | BUMP);
        }
    }

    /// Say that the job is over, or that floor is out of reach, and go home.
    pub(super) fn end_clean(&mut self) {
        let cut_off = self.cut_off();
        if cut_off > CUT_OFF_M2 {
            self.say("stuck", cut_off);
        } else {
            self.say("cleaning_done", self.slam.travelled);
        }
        self.finished = true;
        self.start_home();
    }

    /// Every 10 ms: a clean that no longer gains floor is over.
    pub(super) fn progress(&mut self) {
        if !(self.state.cleaning() || self.state == State::Select) {
            return;
        }
        self.gain_ms += 10;
        if self.gain_ms < GAIN_MS {
            return;
        }
        self.gain_ms = 0;
        let covered = self.count(|m, c| m.flags[c] & COVERED != 0);
        if covered < self.covered + GAIN_CELLS {
            self.end_clean();
        }
        self.covered = covered;
    }

    /// Pick what to clean next: the room we are in, else the nearest one with
    /// floor left, else unexplored edges, else home.
    pub(super) fn select(&mut self) {
        self.map.update_clearance();
        self.plan.segment(&mut self.map);
        let here = self.map.room[cell_at(self.slam.pose.x, self.slam.pose.y)];
        let mut room = 0;
        if here != 0
            && here != 255
            && self.count(self.lane_wanted(here)) >= 6
            && self.route(false, self.lane_wanted(here))
        {
            room = here;
        } else if self.route(false, self.lane_wanted(0)) {
            room = self.map.room[self.goal];
        } else if self.route(true, self.lane_wanted(0)) {
            room = self.map.room[self.goal];
        }
        if self.goal == usize::MAX {
            if self.route(false, Self::frontier) {
                self.go_keep(State::ToFrontier);
            } else {
                let cut_off = self.cut_off();
                if cut_off > CUT_OFF_M2 && self.forgets < FORGETS {
                    self.forgets += 1;
                    self.forget_marks();
                    if self.cut_off() < cut_off - CUT_OFF_M2 {
                        // the marks were in the way: choose again
                        return;
                    }
                }
                self.end_clean();
            }
            return;
        }
        self.room = room;
        self.say("room", room as f32);
        if self.wall_tries < 40
            && self.count(Self::ring_wanted(room)) > 30
            && self.route(false, Self::ring_wanted(room))
        {
            self.wall_tries += 1;
            self.go_keep(State::ToWall);
        } else {
            self.plan.path_len = 0;
            self.go(State::ToLane);
        }
    }

    pub(super) fn wall(&mut self) {
        let p = self.slam.pose;
        let mut near = (9.0f32, 0.0f32);
        let mut front = 9.0f32;
        for &(x, y, t) in self.slam.live.iter() {
            if t == 0 || self.now - t > 450_000 {
                continue;
            }
            let (rx, ry) = p.inverse(x, y);
            let d = hypotf(rx, ry);
            if d > 0.6 {
                continue;
            }
            if rx > 0.08 && fabsf(ry) < self.body.radius - 0.005 && rx < front {
                front = rx;
            }
            let b = atan2f(ry, rx);
            if b < 0.2 && b > -2.4 && d < near.0 {
                near = (d, b);
            }
        }
        // drops and felt obstacles are walls too, though the lidar sees none
        let (ci, cj) = to_cell(p.x, p.y);
        for j in cj - 8..=cj + 8 {
            for i in ci - 8..=ci + 8 {
                if !inside(i, j) || self.map.flags[idx(i, j)] & (BUMP | CLIFF | NOGO) == 0 {
                    continue;
                }
                let (x, y) = centre(idx(i, j));
                let (rx, ry) = p.inverse(x, y);
                let d = hypotf(rx, ry);
                if rx > 0.08 && fabsf(ry) < self.body.radius - 0.005 && rx < front {
                    front = rx;
                }
                let b = atan2f(ry, rx);
                if b < 0.2 && b > -2.4 && d < near.0 {
                    near = (d, b);
                }
            }
        }
        if front < self.body.front() + 0.06 {
            self.cmd_w = 1.1;
            self.wall_touched = true;
        } else if near.0 < 0.40 {
            self.wall_touched = true;
            let e = near.0 - (self.body.radius + 0.035);
            let a = wrap(near.1 + FRAC_PI_2);
            self.cmd_w = (-5.0 * e + 1.4 * a).clamp(-1.2, 1.2);
            self.cmd_v = 0.16 * (1.0 - 0.6 * fabsf(self.cmd_w).min(1.2) / 1.2);
        } else if self.wall_touched {
            // the wall turned away: go round the corner
            self.cmd_v = 0.11;
            self.cmd_w = -0.55;
        } else {
            self.cmd_v = 0.12;
        }
        self.map.mark_disc(p.x, p.y, self.body.radius + 0.0435, TRACED);
        let walked = self.slam.travelled - self.wall_dist0;
        if walked > 2.5 && p.dist(self.wall_start.x, self.wall_start.y) < 0.3 {
            self.say("wall_loop", walked);
            self.go(State::ToLane);
            return;
        }
        let r = self.map.room[cell_at(p.x, p.y)];
        if self.room != 0 && r != 0 && r != 255 && r != self.room {
            self.wall_out_ms += 10;
        } else {
            self.wall_out_ms = 0;
        }
        if self.wall_out_ms > 6000 || walked > 40.0 || self.now - self.state_t > 240_000_000 {
            self.say("wall_end", walked);
            self.go(State::ToLane);
        }
    }

    pub(super) fn lanes(&mut self) {
        if self.goal == usize::MAX {
            self.map.update_clearance();
            let room = self.room;
            if !self.route(false, self.lane_wanted(room)) {
                self.go(State::Select);
                return;
            }
            self.plan.extend_along_row(&self.map, self.lane_wanted(room));
            self.goal = self.plan.path[self.plan.path_len - 1] as usize;
            self.goal_deadline = self.now + ((self.plan.path_metres() / 0.07 + 15.0) * 1e6) as u64;
        }
        match self.follow() {
            Follow::Running => {
                self.state = if self.path_k > 4 { State::Lanes } else { State::ToLane };
            }
            Follow::Arrived => {
                // whatever the footprint missed here is not worth another visit
                let (x, y) = centre(self.goal);
                self.map.mark_disc(x, y, 0.08, COVERED);
                self.goal = usize::MAX;
            }
            Follow::Blocked => self.blocked(),
        }
    }
}
