// SPDX-License-Identifier: Apache-2.0
//! Both halves on the desk: the test plays the motor controller's pins.
use super::*;
use crate::{Mcu, McuInput, Pack};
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
            mcu: Mcu::new(Body::example(), Pack::example()),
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

#[test]
fn the_planner_keeps_a_body_of_any_size_off_the_walls() {
    for radius in [0.1765, 0.124, 0.16] {
        let ap = Ap::boxed(Body { radius, ..Body::example() }, Pack::example());
        // a chamfer unit is a third of a cell
        let kept = ap.map.clr_body as f32 * RES / 3.0;
        assert!(kept >= radius, "radius {radius}: {kept}");
    }
}

#[test]
fn the_floor_stamped_as_free_stays_under_the_body() {
    let mut ap = Ap::boxed(Body::example(), Pack::example());
    ap.map.stamp_free(0.0, 0.0, 0.124);
    let (i, j) = to_cell(0.0, 0.0);
    assert_eq!((ap.map.lo[idx(i + 2, j)], ap.map.lo[idx(i + 3, j)]), (-1, 0));
}

/// Give up `targets` places, each refused three times from where the robot stands.
fn refuse(ap: &mut Ap, targets: i32) {
    for k in 0..targets {
        for _ in 0..3 {
            ap.goal = cell_at(1.0 + k as f32, 0.0);
            ap.blocked();
        }
    }
}

fn said(ap: &mut Ap) -> std::vec::Vec<&'static str> {
    core::iter::from_fn(|| ap.poll_event().map(|e| e.what)).collect()
}

#[test]
fn a_robot_that_is_refused_every_way_is_stuck_and_not_done() {
    let mut b = Bench::new();
    refuse(&mut b.ap, 3);
    b.ap.select();
    let events = said(&mut b.ap);
    assert!(events.contains(&"stuck") && !events.contains(&"cleaning_done"), "{events:?}");
}

#[test]
fn a_target_given_up_on_the_way_does_not_spoil_the_job() {
    let mut b = Bench::new();
    refuse(&mut b.ap, 1);
    b.ap.select();
    assert!(said(&mut b.ap).contains(&"cleaning_done"));
}
