// SPDX-License-Identifier: Apache-2.0
//! Going home: drive near the station, turn to it, approach on the beacon. A
//! robot that stands backed onto its station turns round in front of it and
//! backs in.
use super::*;

/// How far in front of its seat a robot that backs in turns round, m: close,
/// where the crossing beams are narrow, and its nose still clear of the station.
const TURN_BEFORE_SEAT: f32 = 0.04;
/// How far off the axis' direction it steers while a receiver is in the wrong beam, rad.
const BEAM_LEAN: f32 = 0.2;
/// The receivers left and right of the nose, as bits of what was heard. Bit 1
/// is the third receiver, which is not one of the two at the nose (on a K10+ it
/// looks out on the right side).
const LEFT_RECEIVER: u8 = 0b001;
const RIGHT_RECEIVER: u8 = 0b100;
/// How far from the seat, beyond the body's radius, the drive home aims, m.
const STAGING_GAP: f32 = 0.2735;
/// How much farther out than that a robot that backs in comes up from, m.
const BACK_IN_EXTRA: f32 = 0.3;

impl Ap {
    pub(super) fn start_home(&mut self) {
        self.flush();
        self.dock_tries = 0;
        self.home_fails = 0;
        self.go(State::Home);
    }

    pub(super) fn staging(&self) -> (f32, f32) {
        if self.home_known {
            let gap = self.body.radius + STAGING_GAP;
            // Along the seated heading. Seated with its rear to the station, the
            // robot looks into the room, and it comes up from farther out: see
            // `back_in`. One that drives on comes from behind its seat.
            let ahead = if self.leaves_forward.is_some() { gap + BACK_IN_EXTRA } else { -gap };
            (self.home.x + ahead * cosf(self.home.th), self.home.y + ahead * sinf(self.home.th))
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
                self.forget_marks();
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

    fn missed(&mut self, away: Step) {
        self.dock_tries += 1;
        self.say("dock_miss", self.dock_tries as f32);
        self.cmd_v = 0.0;
        self.push(away, 0.3);
        if self.dock_tries > 4 {
            self.go(State::HomeSearch);
        } else {
            self.go(State::Home);
        }
    }

    /// With the contacts at the rear: up to the station nose first, round on
    /// the spot a little in front of the seat, then straight back until the
    /// station is felt. Nothing looks backwards and the seat is narrow, so the
    /// side is settled on the way up, by the two inner beams. Each lights its
    /// own side of the axis and a little of the other. Far out both front
    /// receivers stand in that shared strip, close up neither does, and where
    /// the strip is as wide as the receivers are apart, one of them leaves it
    /// as soon as the robot is off the axis: steering by that from farther out
    /// brings the robot onto the axis there, and from there it holds its line.
    fn back_in(&mut self, narrowest: f32) {
        let p = self.slam.pose;
        // In the frame of the seated robot the station is behind: -x.
        let (ax, ay) = self.home.inverse(p.x, p.y);
        if self.backing {
            let off = wrap(self.home.th - p.th);
            self.cmd_w = (2.0 * off).clamp(-0.8, 0.8);
            self.cmd_v = if fabsf(off) > 0.5 { 0.0 } else { -0.045 };
            if ax < -0.04 || self.now - self.state_t > 60_000_000 {
                self.missed(Step::Ahead);
            }
            return;
        }
        // The left receiver in the right beam: the robot is right of the axis
        // as the station looks out, which is +y here; and the other way round.
        let [left, right, ..] = self.st.ir;
        let aside = i32::from(right & LEFT_RECEIVER != 0) - i32::from(left & RIGHT_RECEIVER != 0);
        self.beamed |= (left | right) & (LEFT_RECEIVER | RIGHT_RECEIVER) != 0;
        // Without the beams the pose has to do; it is centimetres off.
        let steep = if ax > narrowest { 2.0 } else { 1.0 };
        let lean = if self.beamed { steep * BEAM_LEAN * aside as f32 } else { atan2f(ay * 3.5, 1.0) };
        let off = wrap(self.home.th + PI + lean - p.th);
        self.cmd_w = (2.0 * off).clamp(-0.8, 0.8);
        self.cmd_v = if fabsf(off) > 0.5 { 0.0 } else { 0.045 };
        if self.st.bumper != 0 || self.now - self.state_t > 90_000_000 {
            self.missed(Step::Back);
        } else if aside != 0 && ax < narrowest - 0.1 && ax > TURN_BEFORE_SEAT + 0.1 && self.passes < 3 {
            // Past the narrow place and still beside the axis: once more from farther out.
            self.passes += 1;
            self.cmd_v = 0.0;
            self.push(Step::Back, 0.4);
        } else if ax < TURN_BEFORE_SEAT {
            self.cmd_v = 0.0;
            self.backing = true;
            self.push(Step::Turn, wrap(self.home.th - p.th));
        }
    }

    pub(super) fn approach(&mut self) {
        if let Some(narrowest) = self.leaves_forward {
            return self.back_in(narrowest);
        }
        let p = self.slam.pose;
        let (ax, mut ay) = self.home.inverse(p.x, p.y);
        // after misses try a little to either side
        if self.dock_tries >= 2 {
            ay += if self.dock_tries % 2 == 0 { 0.018 } else { -0.018 };
        }
        let want = self.home.th - atan2f(ay * 3.5, 1.0);
        let [l, r, fl, fr] = self.st.ir.map(|heard| heard.count_ones() as f32);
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
            self.missed(Step::Back);
        }
    }

    /// No trustworthy dock position: look for the beacon.
    pub(super) fn search_home(&mut self) {
        let [l, r, fl, fr] = self.st.ir.map(|heard| heard.count_ones() as f32);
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
