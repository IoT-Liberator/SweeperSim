// SPDX-License-Identifier: Apache-2.0
//! Manoeuvres and path following: everything that turns a goal into v and w.
use super::*;

impl Ap {
    pub(super) fn push(&mut self, step: Step, amount: f32) {
        if self.queue_len < self.queue.len() {
            self.queue[self.queue_len] = Manoeuvre { step, amount };
            self.queue_len += 1;
            if self.queue_len == 1 {
                self.m_start = self.slam.pose;
                self.m_t = self.now;
            }
        }
    }

    pub(super) fn pop(&mut self) {
        for i in 1..self.queue_len {
            self.queue[i - 1] = self.queue[i];
        }
        self.queue_len -= 1;
        self.m_start = self.slam.pose;
        self.m_t = self.now;
    }

    pub(super) fn flush(&mut self) {
        self.queue_len = 0;
    }

    pub(super) fn manoeuvre(&mut self) {
        let m = self.queue[0];
        let t = (self.now - self.m_t) as f32 * 1e-6;
        let p = self.slam.pose;
        let done = match m.step {
            Step::Back => {
                // no cliff sensor looks backwards: only short distances
                self.cmd_v = -0.1;
                p.dist(self.m_start.x, self.m_start.y) >= m.amount || t > m.amount / 0.05 + 0.5
            }
            Step::Ahead => {
                self.cmd_v = 0.1;
                p.dist(self.m_start.x, self.m_start.y) >= m.amount || t > m.amount / 0.05 + 0.5
            }
            Step::Turn => {
                let left = wrap(self.m_start.th + m.amount - p.th);
                self.cmd_w = (left * 4.0).clamp(-1.2, 1.2);
                if fabsf(self.cmd_w) < 0.4 {
                    self.cmd_w = 0.4 * left.signum();
                }
                fabsf(left) < 0.06 || t > fabsf(m.amount) + 2.0
            }
            Step::Wait => t > m.amount,
            Step::Retrace => {
                // reverse along the way we came, which was free
                let mut target = None;
                while self.crumb_n > 0 {
                    let c = self.crumbs[(self.crumb_n - 1) % CRUMBS];
                    if p.dist(c.0, c.1) > 0.12 {
                        target = Some(c);
                        break;
                    }
                    self.crumb_n -= 1;
                }
                if let Some(c) = target {
                    let (x, y) = p.inverse(c.0, c.1);
                    let back = atan2f(-y, -x);
                    self.cmd_w = (back * 2.0).clamp(-1.2, 1.2);
                    self.cmd_v = if fabsf(back) < 0.7 { -0.09 } else { 0.0 };
                }
                target.is_none() || p.dist(self.m_start.x, self.m_start.y) >= m.amount || t > m.amount / 0.04 + 2.0
            }
            Step::None => true,
        };
        if done {
            self.pop();
        }
    }

    /// How far the robot can drive straight on before its round outline meets
    /// a fresh return.
    pub(super) fn room_ahead(&self) -> f32 {
        let p = self.slam.pose;
        let mut best = 9.0f32;
        for &(x, y, t) in self.slam.live.iter() {
            if t == 0 || self.now - t > 450_000 {
                continue;
            }
            let (rx, ry) = p.inverse(x, y);
            if rx > 0.08 && fabsf(ry) < self.body.radius - 0.011 {
                let edge = self.body.x + sqrtf(self.body.radius * self.body.radius - ry * ry);
                best = best.min(rx - edge);
            }
        }
        best
    }

    /// Start driving to the nearest cell satisfying `goal`.
    pub(super) fn route(&mut self, optimistic: bool, goal: impl Fn(&Map, usize) -> bool) -> bool {
        self.map.update_clearance();
        let start = cell_at(self.slam.pose.x, self.slam.pose.y);
        let found = self.plan.search(&self.map, start, optimistic, goal);
        match found {
            Some(c) => {
                self.goal = c;
                self.path_k = 0;
                self.goal_deadline = self.now + ((self.plan.path_metres() / 0.07 + 15.0) * 1e6) as u64;
                true
            }
            None => false,
        }
    }

    pub(super) fn follow(&mut self) -> Follow {
        if self.plan.path_len == 0 {
            return Follow::Arrived;
        }
        if self.now > self.goal_deadline {
            return Follow::Blocked;
        }
        let p = self.slam.pose;
        let n = self.plan.path_len;
        let mut best = (p.dist(self.plan.path_point(self.path_k).0, self.plan.path_point(self.path_k).1), self.path_k);
        for k in self.path_k..(self.path_k + 12).min(n) {
            let q = self.plan.path_point(k);
            let d = p.dist(q.0, q.1);
            if d <= best.0 {
                best = (d, k);
            }
        }
        self.path_k = best.1;
        let end = self.plan.path_point(n - 1);
        if self.path_k + 2 >= n && p.dist(end.0, end.1) < 0.08 {
            return Follow::Arrived;
        }
        // lookahead, shorter where the path bends
        let mut look = self.path_k;
        while look + 1 < n {
            let q = self.plan.path_point(look);
            if p.dist(q.0, q.1) > 0.17 {
                break;
            }
            look += 1;
        }
        let q = self.plan.path_point(look);
        let (rx, ry) = p.inverse(q.0, q.1);
        let err = atan2f(ry, rx);
        self.cmd_w = (err * 2.8).clamp(-W_MAX, W_MAX);
        let mut v = if fabsf(err) > 0.75 { 0.0 } else { V_MAX * (1.0 - fabsf(err) * 0.9) };
        if p.dist(end.0, end.1) < 0.2 {
            v = v.min(0.1);
        }
        let ahead = self.room_ahead();
        if ahead < 0.1235 {
            v = v.min(0.09);
        }
        if ahead < 0.04 && v > 0.0 {
            // something in the way: if the path bends, turn first
            if fabsf(err) < 0.3 {
                return Follow::Blocked;
            }
            v = 0.0;
        }
        self.cmd_v = v;
        // has the map since closed the way?
        if (self.now / 1000) % 500 < 10 {
            for k in self.path_k..(self.path_k + 16).min(n) {
                let c = self.plan.path[k] as usize;
                if self.map.solid(c) && p.dist(centre(c).0, centre(c).1) > 0.2 {
                    return Follow::Blocked;
                }
            }
        }
        Follow::Running
    }

    /// A route failed: try again, but not for ever.
    pub(super) fn blocked(&mut self) {
        if self.goal != usize::MAX {
            // the third failure at a place gives it up, whatever failed between
            let (x, y) = centre(self.goal);
            let here = |c: &usize| hypotf(centre(*c).0 - x, centre(*c).1 - y) < 0.25;
            let third = self.failed.iter().filter(|c| here(c)).count() >= 2;
            self.failed[self.failed_n % self.failed.len()] = self.goal;
            self.failed_n += 1;
            if third {
                self.map.mark_disc(x, y, 0.12, SKIP);
                self.failed.iter_mut().filter(|c| here(c)).for_each(|c| *c = 0);
                self.say("skip_target", 0.0);
            }
        }
        // a way that fails again and again from the same spot fails for any goal
        let p = self.slam.pose;
        if p.dist(self.stall_pose.x, self.stall_pose.y) < 0.02 {
            self.stalls += 1;
        } else {
            (self.stalls, self.stall_pose) = (1, p);
        }
        if self.stalls >= STALLS {
            self.stalls = 0;
            self.escape();
            return;
        }
        self.goal = usize::MAX;
        self.plan.path_len = 0;
        self.push(Step::Wait, 0.3);
    }
}
