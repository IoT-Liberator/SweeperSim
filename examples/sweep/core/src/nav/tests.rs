// SPDX-License-Identifier: Apache-2.0
//! Both halves on the desk: the test plays the motor controller's pins.
use super::*;
use crate::{Mcu, McuInput, Wheel};
use std::boxed::Box;
extern crate std;

struct Bench {
    ap: Box<Ap>,
    mcu: Mcu,
    ms: u64,
    pins: McuInput,
    cut: bool,
    duty: [f32; 2],
    said: std::vec::Vec<&'static str>,
}

impl Bench {
    fn new() -> Self {
        Bench {
            ap: Ap::boxed(Body::example(), Pack::example()),
            mcu: Mcu::new(Body::example(), Wheel::example(), Pack::example()),
            ms: 0,
            pins: McuInput::default(),
            cut: false,
            duty: [0.0; 2],
            said: Default::default(),
        }
    }

    /// Run both halves; the lidar sees a wall 1 m away all round.
    fn run(&mut self, ms: u64) {
        for _ in 0..ms {
            self.ms += 1;
            let t = self.ms * 1000;
            self.pins.t_us = t;
            self.pins.dt = 0.001;
            let rays = [Ray { metres: 1.0, angle: (self.ms % 200) as f32 * 0.0314, lens: (0.0, 0.0) }];
            let a = self.ap.step(t, &rays);
            if let (Some(f), false) = (a.tx, self.cut) {
                self.mcu.receive(t, f.bytes());
            }
            let m = self.mcu.step(&self.pins);
            self.duty = m.duty;
            // wheels that follow the motors
            for i in 0..2 {
                if m.duty[i] != 0.0 && self.ms % 4 == 0 {
                    self.pins.pulses[i] += 1;
                }
            }
            if let (Some(f), false) = (m.tx, self.cut) {
                self.ap.receive(t, f.bytes());
            }
            while let Some(event) = self.ap.poll_event() {
                let what = event.what;
                self.said.push(what);
            }
        }
    }

    fn press_start(&mut self) {
        self.pins.keys = 1;
        self.run(200);
        self.pins.keys = 0;
    }
}

#[test]
fn navigation_waits_for_start() {
    let mut b = Bench::new();
    b.run(1000);
    assert!(b.ap.link_up && b.ap.state == State::Idle && b.duty == [0.0; 2]);
}

#[test]
fn a_cut_link_stops_both_halves_and_they_go_on_after_it() {
    let mut b = Bench::new();
    b.run(100);
    b.press_start();
    b.run(3500);
    assert!(b.duty != [0.0; 2], "{:?}", b.said);
    b.cut = true;
    b.run(500);
    assert!(!b.ap.link_up && b.duty == [0.0; 2]);
    b.cut = false;
    b.run(500);
    assert!(b.ap.link_up);
    assert!(b.said.ends_with(&["link_restored"]) || b.said.contains(&"link_restored"));
}

#[test]
fn a_stuck_bumper_ends_in_a_stop_until_it_is_released() {
    let mut b = Bench::new();
    b.run(100);
    b.press_start();
    b.run(3000);
    b.pins.bumper = 1;
    b.run(8000);
    assert_eq!((b.ap.state, b.ap.failure), (State::Fault, Failure::Bumper), "{:?}", b.said);
    assert_eq!(b.duty, [0.0; 2]);
    b.pins.bumper = 0;
    b.run(2000);
    assert_ne!(b.ap.state, State::Fault);
}

#[test]
fn an_interrupted_job_goes_on_once_when_charged() {
    let mut b = Bench::new();
    b.run(100);
    b.ap.state = State::Docked;
    b.ap.state_t = 1;
    b.ap.resume_clean = true;
    b.pins.dock_present = true;
    b.pins.battery_volts = 16.3;
    b.ap.volts = 16.3;
    b.run(61_000);
    assert!(b.said.contains(&"resume") && b.ap.resumed, "{:?}", b.said);
    // the next low battery is for good
    b.ap.state = State::Select;
    b.ap.volts = 13.0;
    b.ap.st.battery_mv = 13_000;
    for _ in 0..400 {
        b.ap.battery();
    }
    while let Some(event) = b.ap.poll_event() {
        let what = event.what;
        b.said.push(what);
    }
    assert!(b.said.contains(&"low_battery") && !b.ap.resume_clean, "{:?}", b.said);
}

#[test]
fn a_robot_that_measures_no_battery_never_heads_home_for_it() {
    let mut b = Bench::new();
    b.run(100);
    b.press_start();
    b.run(10_000);
    assert!(!b.said.contains(&"low_battery"), "{:?}", b.said);
}

#[test]
fn lanes_are_as_far_apart_as_the_body_is_wide_enough_for() {
    for (radius, cells) in [(0.1765, 4), (0.124, 3)] {
        let ap = Ap::boxed(Body { radius, ..Body::example() }, Pack::example());
        assert_eq!(ap.lane, cells, "radius {radius}");
    }
}

/// Body radii from 0.10 to 0.25 m, half a millimetre apart.
fn every_radius() -> impl Iterator<Item = f32> {
    (200..=500).map(|i| i as f32 * 0.0005)
}

fn robot(radius: f32, x: f32) -> Box<Ap> {
    Ap::boxed(Body { radius, x, ..Body::example() }, Pack::example())
}

/// Floor seen free from `(x0, y0)` to `(x1, y1)`.
fn floor(ap: &mut Ap, x0: f32, y0: f32, x1: f32, y1: f32) {
    let ((i0, j0), (i1, j1)) = (to_cell(x0, y0), to_cell(x1, y1));
    for j in j0..=j1 {
        for i in i0..=i1 {
            ap.map.lo[idx(i, j)] = -20;
        }
    }
    (ap.map.min_i, ap.map.min_j) = (ap.map.min_i.min(i0), ap.map.min_j.min(j0));
    (ap.map.max_i, ap.map.max_j) = (ap.map.max_i.max(i1), ap.map.max_j.max(j1));
}

/// A wall one cell thick along `x`, but for `door` metres about `y = 0`.
fn wall_across(ap: &mut Ap, x: f32, door: f32) {
    for j in -40..40 {
        let y = (j as f32 + 0.5) * RES;
        if fabsf(y) > door / 2.0 {
            ap.map.lo[cell_at(x, y)] = 20;
        }
    }
}

#[test]
fn nothing_beyond_the_edge_of_the_map_is_a_frontier() {
    let mut ap = robot(0.17, 0.0);
    ap.map.lo.fill(-20);
    ap.map.clr.fill(u8::MAX);
    // unknown at the left edge: from the right edge it is one row further on
    let last = N as i32 - 2;
    ap.map.lo[idx(0, 101)] = 0;
    assert!(!Ap::frontier(&ap.map, idx(last, 100)));
    assert!(!Ap::frontier(&ap.map, idx(100, last)));
    ap.map.lo[idx(last, 102)] = 0;
    assert!(Ap::frontier(&ap.map, idx(last, 100)));
}

#[test]
fn the_clearance_is_never_less_than_the_body() {
    for radius in every_radius() {
        let mut ap = robot(radius, 0.0);
        floor(&mut ap, -1.0, -1.0, 1.0, 1.0);
        let wall = cell_at(0.0, 0.0);
        ap.map.lo[wall] = 20;
        ap.map.update_clearance();
        let (wx, wy) = centre(wall);
        let (i0, j0, i1, j1) = ap.map.bounds();
        let mut nearest = f32::MAX;
        for j in j0..=j1 {
            for i in i0..=i1 {
                let c = idx(i, j);
                if ap.map.clr[c] >= ap.map.clr_body {
                    nearest = nearest.min(hypotf(centre(c).0 - wx, centre(c).1 - wy));
                }
            }
        }
        assert!(nearest >= radius, "radius {radius}: {nearest}");
        // straight out from a wall there is room to spare
        let straight = ap.map.clr_body.div_ceil(3) as f32 * RES;
        assert!(straight >= radius + 0.005, "radius {radius}: {straight}");
    }
}

/// Drive the planner's way through a doorway, the narrowest it takes, and ask
/// the reflex at every point of it, looking at the walls of the map.
#[test]
fn the_reflex_lets_the_robot_through_wherever_the_planner_sends_it() {
    let mut ap = robot(0.1, 0.0);
    for radius in every_radius() {
        ap.init(Body { radius, ..Body::example() }, Pack::example());
        ap.map.clear();
        let mut door = 0.1;
        let goal = loop {
            floor(&mut ap, -1.0, -1.5, 2.0, 1.5);
            wall_across(&mut ap, 0.5, door);
            ap.slam.pose = Pose { x: 0.0, y: 0.6, th: 0.0 };
            if ap.route(false, |_, c| centre(c).0 > 1.0 && fabsf(centre(c).1) < 0.05) {
                break ap.goal;
            }
            door += RES;
            assert!(door < 1.0, "radius {radius}: no way through");
        };
        ap.now = 1_000_000;
        let mut seen = 0;
        for c in (0..CELLS).filter(|&c| ap.map.lo[c] > 8) {
            if seen < ap.slam.live.len() {
                ap.slam.live[seen] = (centre(c).0, centre(c).1, ap.now);
                seen += 1;
            }
        }
        ap.goal_deadline = u64::MAX;
        for k in 0..ap.plan.path_len - 1 {
            let (from, to) = (ap.plan.path_point(k), ap.plan.path_point((k + 3).min(ap.plan.path_len - 1)));
            ap.slam.pose = Pose { x: from.0, y: from.1, th: atan2f(to.1 - from.1, to.0 - from.0) };
            ap.path_k = k;
            assert!(ap.follow() != Follow::Blocked, "radius {radius}, door {door}, at {from:?} towards {goal}");
        }
    }
}

#[test]
fn a_body_that_sits_ahead_of_or_behind_its_axle_is_kept_where_it_is() {
    for x in [-0.04, 0.03] {
        let mut ap = robot(0.15, x);
        assert!(ap.map.clr_body as f32 * RES / 3.0 >= 0.15 + fabsf(x) + 0.005, "x {x}: {}", ap.map.clr_body);
        // a bump ahead is marked ahead of the outline, not of the axle
        ap.mark_contact(0.0, 0.175, BUMP);
        let marked: std::vec::Vec<f32> =
            (0..CELLS).filter(|&c| ap.map.flags[c] & BUMP != 0).map(|c| centre(c).0).collect();
        let mean = marked.iter().sum::<f32>() / marked.len() as f32;
        assert!(fabsf(mean - (x + 0.175)) < 0.015, "x {x}: {mean}");
        ap.stamp_body();
        let (ahead, behind) = (cell_at(x + 0.13, 0.0), cell_at(x - 0.13, 0.0));
        assert_eq!((ap.map.lo[ahead], ap.map.lo[behind]), (-1, -1), "x {x}");
        assert_eq!(ap.map.lo[cell_at(x + 0.19 * x.signum(), 0.0)], 0, "x {x}");
    }
}

#[test]
fn distances_that_keep_clear_of_the_body_follow_its_size() {
    let mut ap = robot(0.124, 0.0);
    ap.home_known = true;
    assert!((ap.staging().0 + 0.124 + 0.2735).abs() < 1e-3, "{:?}", ap.staging());
    // wall following: the floor about the body counts as traced
    ap.wall();
    assert!(ap.map.flags[cell_at(0.14, 0.0)] & TRACED != 0);
    assert!(ap.map.flags[cell_at(0.19, 0.0)] & TRACED == 0);
    // and it slows as something comes near the outline, not near the lidar
    for (gap, slowed) in [(0.1, true), (0.14, false)] {
        floor(&mut ap, -1.0, -1.0, 2.0, 1.0);
        ap.slam.pose = Pose::default();
        assert!(ap.route(false, |_, c| centre(c).0 > 1.0 && fabsf(centre(c).1) < 0.05));
        ap.now = 1_000_000;
        ap.slam.live[0] = (0.124 + gap, 0.0, ap.now);
        assert!(ap.follow() == Follow::Running);
        assert_eq!(ap.cmd_v <= 0.09, slowed, "{gap} ahead: {}", ap.cmd_v);
    }
}

fn said(ap: &mut Ap) -> std::vec::Vec<&'static str> {
    core::iter::from_fn(|| ap.poll_event().map(|e| e.what)).collect()
}

/// A room about the robot, swept, and a second one behind a wall with `door`
/// metres of doorway.
fn two_rooms(door: f32) -> Box<Ap> {
    let mut ap = robot(0.176, 0.0);
    floor(&mut ap, -1.0, -1.0, 3.0, 1.0);
    wall_across(&mut ap, 1.0, door);
    for x in [-1.05, 3.05] {
        wall_across(&mut ap, x, 0.0);
    }
    for i in -21..62 {
        ap.map.lo[cell_at(i as f32 * RES, -1.05)] = 20;
        ap.map.lo[cell_at(i as f32 * RES, 1.05)] = 20;
    }
    for x in [-0.6, -0.1, 0.4, 0.9] {
        ap.map.mark_disc(x, 0.0, 1.2, COVERED | TRACED);
    }
    ap
}

#[test]
fn a_robot_shut_off_from_floor_it_knows_is_stuck_and_not_done() {
    let mut ap = two_rooms(0.0);
    ap.select();
    let events = said(&mut ap);
    assert!(events.contains(&"stuck") && !events.contains(&"cleaning_done"), "{events:?}");
}

#[test]
fn a_robot_that_has_swept_all_it_can_reach_is_done() {
    let mut ap = two_rooms(0.0);
    for x in [1.6, 2.1, 2.6] {
        ap.map.mark_disc(x, 0.0, 1.2, COVERED | TRACED);
    }
    ap.select();
    let events = said(&mut ap);
    assert!(events.contains(&"cleaning_done") && !events.contains(&"stuck"), "{events:?}");
}

#[test]
fn a_robot_that_finds_no_way_home_stops_and_says_it_is_stuck() {
    let mut ap = two_rooms(0.0);
    ap.home = Pose { x: 2.5, y: 0.0, th: 0.0 };
    ap.home_known = true;
    ap.start_home();
    for _ in 0..100 {
        if ap.state == State::Home {
            ap.drive_home();
            ap.flush();
        }
    }
    assert_eq!((ap.state, ap.failure), (State::Fault, Failure::Stuck));
    let events = said(&mut ap);
    let asked = events.iter().filter(|&&e| e == "home_unreachable").count();
    assert!(events.contains(&"stuck") && asked <= 5, "{asked}: {events:?}");
}

/// Where a round body is at its widest, something just inside its width is
/// still far from it: the way on leads past it.
#[test]
fn something_beside_the_body_does_not_hold_the_robot() {
    let mut ap = robot(0.1765, 0.0);
    floor(&mut ap, -1.0, -1.0, 2.0, 1.0);
    ap.now = 1_000_000;
    ap.slam.pose = Pose { x: 0.025, y: 0.025, th: 0.0 };
    // a thin obstacle 35 to 42 degrees to the right, in the map and in sight
    for (k, (x, y)) in [(0.192, -0.161), (0.193, -0.147), (0.200, -0.139), (0.214, -0.136)].into_iter().enumerate() {
        let (x, y) = ap.slam.pose.apply(x, y);
        ap.map.lo[cell_at(x, y)] = 46;
        ap.slam.live[k] = (x, y, ap.now);
    }
    // the way on bears a little to the left
    for k in 0..12 {
        ap.plan.path[k] = cell_at(0.025 + k as f32 * RES, if k < 4 { 0.025 } else { 0.075 }) as u32;
    }
    (ap.plan.path_len, ap.goal_deadline) = (12, u64::MAX);
    assert!(ap.follow() == Follow::Running && ap.cmd_v > 0.0, "v {}", ap.cmd_v);
}

/// Something in front whichever way the robot looks, that the map never gets to
/// know, and wheels that take it nowhere.
#[test]
fn a_robot_that_cannot_get_anywhere_gives_up_after_a_few_tries() {
    let mut ap = robot(0.176, 0.0);
    floor(&mut ap, -1.5, -1.5, 1.5, 1.5);
    ap.state = State::Select;
    ap.home = Pose { x: 1.0, y: 0.0, th: 0.0 };
    ap.home_known = true;
    let mut events = std::vec::Vec::new();
    for tick in 1..60_000u64 {
        ap.now = tick * 10_000;
        let (x, y) = ap.slam.pose.apply(0.19, 0.0);
        ap.slam.live[0] = (x, y, ap.now);
        (ap.cmd_v, ap.cmd_w) = (0.0, 0.0);
        ap.control();
        ap.slam.pose.th += ap.cmd_w * 0.01;
        events.extend(said(&mut ap));
        if ap.state == State::Fault {
            break;
        }
    }
    let count = |what| events.iter().filter(|&&e| e == what).count();
    assert_eq!((ap.state, ap.failure), (State::Fault, Failure::Stuck), "{events:?}");
    assert!(count("trapped_escape") <= 4 && count("skip_target") <= 10, "{events:?}");
}

/// Two places at opposite ends, each given up on the way to the other, are
/// each given up for good all the same.
#[test]
fn targets_that_fail_in_turn_are_skipped() {
    let mut ap = robot(0.176, 0.0);
    for turn in 0..6 {
        // the robot gets somewhere between the two
        ap.slam.pose.x = turn as f32 * 0.5;
        ap.goal = cell_at(if turn % 2 == 0 { -2.0 } else { 2.0 }, 0.0);
        ap.blocked();
        ap.flush();
    }
    assert_eq!(said(&mut ap), ["skip_target", "skip_target"]);
}

#[test]
fn a_clean_that_gains_no_floor_ends_and_goes_home() {
    let mut ap = robot(0.176, 0.0);
    floor(&mut ap, -3.0, -3.0, 3.0, 3.0);
    ap.state = State::Lanes;
    let minute = |ap: &mut Ap| (0..6_000).for_each(|_| ap.progress());
    // half a square metre of new floor every other minute is a clean at work
    for k in 0..20 {
        if k % 2 == 0 {
            ap.map.mark_disc(-2.5 + k as f32 * 0.25, 0.0, 0.4, COVERED);
        }
        minute(&mut ap);
    }
    assert_eq!(ap.state, State::Lanes);
    (0..20).for_each(|_| minute(&mut ap));
    assert_eq!(ap.state, State::Home);
    assert!(ap.finished);
}

/// Marks of its own about the robot are not the end of the floor.
#[test]
fn a_robot_fenced_in_by_its_own_marks_forgets_them_and_cleans_on() {
    let mut ap = two_rooms(0.8);
    for k in 0..90 {
        let a = k as f32 * 0.07;
        ap.map.mark_disc(0.3 * cosf(a), 0.3 * sinf(a), 0.04, BUMP);
    }
    ap.select();
    ap.select();
    let events = said(&mut ap);
    assert!(events.contains(&"room") && !events.contains(&"stuck"), "{events:?}");
}

#[test]
fn shaking_is_not_taken_for_a_tilted_body() {
    let mut b = Bench::new();
    // 1 m/s² either way, as a body shakes whose wheels slip against an obstacle
    for i in 0..100 {
        let a = if i % 2 == 0 { 1.0 } else { -1.0 };
        b.pins.accel = [a, a, 9.81];
        b.run(10);
    }
    assert!(b.ap.slam.tilt < 0.02, "{}", b.ap.slam.tilt);
    // gravity on one axis, the same every time, is a lean
    b.pins.accel = [1.0, 0.0, 9.76];
    b.run(1000);
    assert!(b.ap.slam.tilt > 0.09, "{}", b.ap.slam.tilt);
}
