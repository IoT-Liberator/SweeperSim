// SPDX-License-Identifier: Apache-2.0
//! Contact reflexes and health checks: bump, cliff, motor faults, blind lidar,
//! stuck bumper, no progress.
use super::*;
use crate::proto::fault;

/// Why the robot stopped.
#[derive(Clone, Copy, PartialEq, Debug)]
#[repr(u8)]
pub enum Failure {
    /// A motor or its encoder. Latched: Start tries again.
    Motor = 0,
    /// The lidar returns nothing. Ends when it sees again.
    Lidar,
    /// A bumper switch stays closed. Ends when it opens.
    Bumper,
    /// No way to where it has to go. Start tries again.
    Stuck,
}

impl Ap {
    pub(super) fn mark_contact(&mut self, angle: f32, radius: f32, bit: u8) {
        let p = self.slam.pose;
        // `radius` is measured from the outline's centre
        let (x, y) = p.apply(self.body.x, 0.0);
        self.map.mark_disc(x + radius * cosf(p.th + angle), y + radius * sinf(p.th + angle), 0.04, bit);
    }

    /// Stop and stay stopped.
    pub(super) fn fail(&mut self, why: Failure) {
        if self.state != State::Fault {
            self.resume = self.state;
        }
        self.flush();
        let value = match why {
            Failure::Stuck => self.cut_off(),
            _ => f32::from(self.st.faults),
        };
        self.failure = why;
        self.release_ms = 0;
        self.say(
            match why {
                Failure::Motor => "motor_fault",
                Failure::Lidar => "lidar_blind",
                Failure::Bumper => "bumper_stuck",
                Failure::Stuck => "stuck",
            },
            value,
        );
        self.go(State::Fault);
    }

    /// In [`State::Fault`], every 10 ms.
    pub(super) fn safe_stop(&mut self) {
        let over = match self.failure {
            Failure::Motor | Failure::Stuck => false,
            Failure::Lidar => self.now - self.echo_at < 500_000 && self.now - self.echo_since > 1_000_000,
            Failure::Bumper => {
                self.release_ms = if self.st.bumper == 0 { self.release_ms + 10 } else { 0 };
                self.release_ms >= 1000
            }
        };
        if over {
            self.say("recovered", 0.0);
            self.scan_since = 0;
            let r = self.resume;
            self.go(r);
        }
    }

    /// The motor controller latched a fault. A clamped wheel may come free, so
    /// try twice to move away; an open winding will not mend.
    pub(super) fn motor_faults(&mut self) {
        let new = self.st.faults & !self.faults_seen;
        self.faults_seen = self.st.faults;
        if new == 0 || matches!(self.state, State::Idle | State::Docked | State::Done | State::Fault) {
            return;
        }
        if self.now - self.motor_retry_t > 30_000_000 {
            self.motor_retries = 0;
        }
        if new & (fault::OPEN[0] | fault::OPEN[1]) != 0 || self.motor_retries >= 2 {
            self.fail(Failure::Motor);
            return;
        }
        self.motor_retries += 1;
        self.motor_retry_t = self.now;
        self.say("motor_retry", new as f32);
        self.clear = self.clear.wrapping_add(1);
        self.flush();
        self.mark_contact(0.0, self.body.radius + 0.025, BUMP);
        self.push(Step::Back, 0.08);
        self.push(Step::Turn, if self.motor_retries % 2 == 0 { 0.8 } else { -0.8 });
        self.goal = usize::MAX;
        self.plan.path_len = 0;
    }

    /// Every millisecond.
    pub(super) fn contacts(&mut self) {
        let (bumper, cliff) = (self.st.bumper, self.st.cliff);
        let moving = self.state.driving() || matches!(self.state, State::Face | State::Approach);
        // a switch that stays closed for seconds is broken, not touching:
        // nothing would tell us what we drive into
        for i in 0..2 {
            self.bump_ms[i] = if bumper & (1 << i) != 0 { self.bump_ms[i].saturating_add(1) } else { 0 };
            if self.bump_ms[i] >= 4000 && moving {
                self.fail(Failure::Bumper);
                return;
            }
        }
        let new_bump = bumper & !self.bump_prev;
        let new_cliff = cliff & !self.cliff_prev;
        self.bump_prev = bumper;
        self.cliff_prev = cliff;
        if !(self.state.driving() || self.state == State::Face) {
            return;
        }
        let reach = self.body.radius + 0.025;
        if new_cliff != 0 {
            let p = self.slam.pose;
            let (mut left, mut right) = (false, false);
            for bit in 0..self.body.cliff_count {
                if cliff & (1 << bit) != 0 {
                    let (x, y) = self.body.cliff[bit];
                    let (wx, wy) = p.apply(x, y);
                    self.map.mark_disc(wx, wy, 0.06, CLIFF);
                    left |= y > 0.0;
                    right |= y < 0.0;
                }
            }
            self.say("cliff", cliff as f32);
            if matches!(self.state, State::Home | State::ToLane | State::Lanes) {
                self.blocked();
            }
            self.flush();
            self.push(Step::Back, 0.08);
            self.push(Step::Turn, if right && !left { 0.7 } else { -0.7 });
            self.goal = usize::MAX;
            self.plan.path_len = 0;
        } else if new_bump != 0 || (self.flag(flag::CAP_PRESSED) && self.queue_len == 0) {
            match bumper {
                1 => {
                    self.mark_contact(0.45, reach, BUMP);
                    self.mark_contact(0.85, reach, BUMP);
                }
                2 => {
                    self.mark_contact(-0.45, reach, BUMP);
                    self.mark_contact(-0.85, reach, BUMP);
                }
                _ => {
                    self.mark_contact(0.0, reach, BUMP);
                    self.mark_contact(0.25, reach, BUMP);
                    self.mark_contact(-0.25, reach, BUMP);
                }
            }
            // many bumps in one spot: a pocket of legs or something soft
            if self.slam.pose.dist(self.bump_pose.x, self.bump_pose.y) < 0.3 {
                self.bumps_here += 1;
            } else {
                self.bumps_here = 0;
                self.bump_pose = self.slam.pose;
            }
            self.flush();
            if self.bumps_here >= 6 {
                self.bumps_here = 0;
                self.escape();
                return;
            }
            self.push(Step::Back, 0.045);
            if self.state == State::Wall {
                self.push(Step::Turn, if bumper == 1 { 0.25 } else { 0.45 });
            } else {
                if self.goal != usize::MAX && self.state != State::Home {
                    self.blocked();
                }
                self.goal = usize::MAX;
                self.plan.path_len = 0;
            }
        }
    }

    /// Back out the way it came; from the same place a second time, turn the
    /// other way; after that give the place up.
    pub(super) fn escape(&mut self) {
        let p = self.slam.pose;
        if self.escapes == 0 || p.dist(self.escape_pose.x, self.escape_pose.y) > SAME_PLACE_M {
            (self.escapes, self.escape_pose) = (0, p);
        }
        self.escapes += 1;
        if self.escapes > ESCAPE_TRIES {
            self.give_up();
            return;
        }
        self.say("trapped_escape", self.slam.travelled);
        self.flush();
        self.mark_contact(0.0, self.body.radius + 0.065, NOGO);
        if self.goal != usize::MAX {
            let (x, y) = centre(self.goal);
            self.map.mark_disc(x, y, 0.15, SKIP);
        }
        self.push(Step::Retrace, 0.5);
        self.push(Step::Turn, if self.escapes == 1 { 1.2 } else { -2.2 });
        self.goal = usize::MAX;
        self.plan.path_len = 0;
        if self.state == State::Wall || self.state == State::ToWall {
            self.go(State::ToLane);
        }
    }

    /// No escape led away: stop cleaning and go home, or, on the way home
    /// already, stop.
    fn give_up(&mut self) {
        self.escapes = 0;
        if matches!(self.state, State::Home | State::HomeSearch) {
            self.fail(Failure::Stuck);
        } else {
            let cut_off = self.cut_off();
            self.say("stuck", cut_off);
            self.finished = true;
            self.start_home();
        }
    }

    /// Blind lidar and no-progress checks, every 10 ms.
    pub(super) fn health(&mut self) {
        let looking = self.state.driving() || matches!(self.state, State::Survey | State::Face | State::Approach);
        // the turret needs a moment to spin up
        if looking
            && self.scan_since != 0
            && self.now - self.scan_since > 3_000_000
            && self.now - self.echo_at > 1_500_000
        {
            self.fail(Failure::Lidar);
            (self.cmd_v, self.cmd_w) = (0.0, 0.0);
            return;
        }
        let p = self.slam.pose;
        let moving = self.cmd_v != 0.0 || self.cmd_w != 0.0;
        if p.dist(self.escape_pose.x, self.escape_pose.y) > SAME_PLACE_M {
            self.escapes = 0;
        }
        if !self.state.driving() {
            self.trap_t = self.now;
            self.area_t = self.now;
            self.trap_pose = p;
            self.area_pose = p;
            self.trap_cmd_ms = 0;
            return;
        }
        let last = self.crumbs[self.crumb_n.wrapping_sub(1) % CRUMBS];
        if self.cmd_v > 0.0 && (self.crumb_n == 0 || p.dist(last.0, last.1) > 0.05) {
            self.crumbs[self.crumb_n % CRUMBS] = (p.x, p.y);
            self.crumb_n += 1;
        }
        if moving {
            self.trap_cmd_ms += 10;
        }
        if p.dist(self.trap_pose.x, self.trap_pose.y) > 0.08 || fabsf(p.th - self.trap_pose.th) > 0.7 {
            self.trap_pose = p;
            self.trap_t = self.now;
            self.trap_cmd_ms = 0;
        } else if self.now - self.trap_t > 7_000_000 && self.trap_cmd_ms > 4000 {
            self.trap_t = self.now;
            self.trap_cmd_ms = 0;
            self.escape();
        }
        if p.dist(self.area_pose.x, self.area_pose.y) > 0.45 {
            self.area_pose = p;
            self.area_t = self.now;
        } else if self.now - self.area_t > 60_000_000 {
            self.area_t = self.now;
            self.escape();
        }
    }
}
