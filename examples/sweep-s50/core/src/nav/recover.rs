// SPDX-License-Identifier: Apache-2.0
//! Finding the pose: wall direction at start, relocalisation after a move.
use super::*;

impl Ap {
    pub(super) fn scan_robot_frame(&self, out: &mut [(f32, f32)]) -> usize {
        let p = self.slam.pose;
        let mut n = 0;
        for &(x, y, t) in self.slam.live.iter() {
            if t > self.state_t && n < out.len() {
                out[n] = p.inverse(x, y);
                n += 1;
            }
        }
        n
    }

    /// Dominant wall direction, modulo a quarter turn, from the first scan:
    /// the rotation whose x and y histograms are the most peaked.
    pub(super) fn wall_angle(&self) -> f32 {
        let mut best = (0.0f32, 0.0f32);
        for k in 0..180 {
            let a = (k as f32 * 0.5 - 45.0).to_radians();
            let (sa, ca) = (sinf(a), cosf(a));
            let mut hx = [0u16; 256];
            let mut hy = [0u16; 256];
            for &(x, y, t) in self.slam.live.iter() {
                if t == 0 {
                    continue;
                }
                let u = ca * x + sa * y;
                let v = -sa * x + ca * y;
                hx[((u / 0.05) as i32 + 128).clamp(0, 255) as usize] += 1;
                hy[((v / 0.05) as i32 + 128).clamp(0, 255) as usize] += 1;
            }
            let score: f32 = hx.iter().chain(hy.iter()).map(|&n| (n as f32) * (n as f32)).sum();
            if score > best.0 {
                best = (score, a);
            }
        }
        best.1
    }

    pub(super) fn lifted(&mut self) {
        if self.down_ms > 800 {
            self.reloc_tries = 0;
            self.go(State::Relocalize);
        }
    }

    /// Stand still, collect one look around and find it in the map.
    pub(super) fn relocalising(&mut self, in_state: u64) {
        if in_state > 1_200_000 {
            let mut pts = [(0.0f32, 0.0f32); 360];
            let n = self.scan_robot_frame(&mut pts);
            let found = self.slam.relocalize(&self.map, &pts[..n]);
            let back = match self.reloc_from {
                State::Home | State::HomeSearch | State::Face | State::Approach => State::Home,
                State::Survey | State::Undock => State::Select,
                State::Paused | State::Docked | State::Done => self.reloc_from,
                _ => State::Select,
            };
            self.crumb_n = 0;
            match found {
                Some(q) => {
                    self.say("relocalized", q);
                    self.go(back);
                }
                None if self.reloc_tries < 3 => {
                    self.reloc_tries += 1;
                    self.say("reloc_retry", n as f32);
                    self.push(Step::Turn, 1.9);
                    self.go(State::Relocalize);
                }
                None => {
                    // lost for good: map afresh from here, the dock is
                    // to be found by its beacon
                    self.say("lost_new_map", 0.0);
                    self.map.clear();
                    self.home_known = false;
                    self.wall_tries = 0;
                    self.slam.quality = 1.0;
                    self.slam.bad_scans = 0;
                    self.go(State::Survey);
                    self.state_t = self.now - 1_300_000;
                }
            }
        }
    }
}
