// SPDX-License-Identifier: Apache-2.0
//! Going home: drive near the station, turn to it, approach on the beacon.
use super::*;

impl Ap {
    pub(super) fn start_home(&mut self) {
        self.flush();
        self.dock_tries = 0;
        self.home_fails = 0;
        self.go(State::Home);
    }

    pub(super) fn staging(&self) -> (f32, f32) {
        if self.home_known {
            let back = self.body.radius + 0.2735;
            (self.home.x - back * cosf(self.home.th), self.home.y - back * sinf(self.home.th))
        } else {
            (self.home.x, self.home.y)
        }
    }

    pub(super) fn drive_home(&mut self) {
        let (sx, sy) = self.staging();
        if self.goal == usize::MAX {
            let mut ok = false;
            for (radius, optimistic) in [(0.08, false), (0.1, true), (0.3, true), (0.6, true)] {
                if self.route(optimistic, |_, c| hypotf(centre(c).0 - sx, centre(c).1 - sy) < radius) {
                    ok = true;
                    break;
                }
            }
            if !ok {
                self.home_fails += 1;
                if self.home_fails > HOME_TRIES {
                    self.home_fails = 0;
                    self.fail(Failure::Stuck);
                    return;
                }
                // walled in by marks we made: forget them and try again later
                for f in self.map.flags.iter_mut() {
                    *f &= !(NOGO | BUMP);
                }
                self.say("home_unreachable", 0.0);
                self.push(Step::Back, 0.1);
                self.push(Step::Turn, 1.6);
                return;
            }
        }
        match self.follow() {
            Follow::Running => {}
            Follow::Arrived => {
                if self.home_known {
                    self.go(State::Face);
                } else {
                    self.go(State::HomeSearch);
                }
            }
            Follow::Blocked => self.blocked(),
        }
    }

    pub(super) fn approach(&mut self) {
        let p = self.slam.pose;
        let (ax, mut ay) = self.home.inverse(p.x, p.y);
        // after misses try a little to either side
        if self.dock_tries >= 2 {
            ay += if self.dock_tries % 2 == 0 { 0.018 } else { -0.018 };
        }
        let want = self.home.th - atan2f(ay * 3.5, 1.0);
        let [l, r, fl, fr] = self.st.ir.map(f32::from);
        let mut w = 2.0 * wrap(want - p.th);
        if l + r > 0.0 && ax > -0.3 {
            w -= 0.1 * (l - r);
        }
        self.cmd_w = w.clamp(-0.8, 0.8);
        self.cmd_v = if fabsf(wrap(want - p.th)) > 0.5 {
            0.0
        } else if ax > -0.12 {
            0.045
        } else {
            0.08
        };
        let blind = ax > -0.1 && l + r + fl + fr == 0.0 && self.dock_tries >= 3;
        if self.st.bumper != 0 || ax > 0.05 || blind || self.now - self.state_t > 25_000_000 {
            self.dock_tries += 1;
            self.say("dock_miss", self.dock_tries as f32);
            self.cmd_v = 0.0;
            self.push(Step::Back, 0.3);
            if self.dock_tries > 4 {
                self.go(State::HomeSearch);
            } else {
                self.go(State::Home);
            }
        }
    }

    /// No trustworthy dock position: look for the beacon.
    pub(super) fn search_home(&mut self) {
        let [l, r, fl, fr] = self.st.ir.map(f32::from);
        if self.st.bumper != 0 {
            self.push(Step::Back, 0.25);
            self.push(Step::Turn, 0.5);
            return;
        }
        if l + r > 0.0 {
            self.cmd_v = 0.045;
            self.cmd_w = -0.15 * (l - r);
        } else if fl + fr > 0.0 {
            self.cmd_v = 0.06;
            self.cmd_w = if fl > fr { -0.6 } else { 0.6 };
        } else {
            self.cmd_w = 0.7;
        }
        let limit = if self.home_known { 90_000_000 } else { 30_000_000 };
        if self.now - self.state_t > limit || self.dock_tries > 10 {
            if self.home_known && self.dock_tries <= 10 {
                self.dock_tries += 1;
                self.go(State::Home);
            } else {
                self.say("no_dock", 0.0);
                self.go(State::Done);
            }
        }
    }
}
