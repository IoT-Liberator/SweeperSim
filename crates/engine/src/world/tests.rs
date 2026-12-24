// SPDX-License-Identifier: Apache-2.0
use super::*;

/// Both wheels forward at half duty, everything else off.
struct Forward;

impl Outputs for Forward {
    fn wheels(&self) -> [f64; 2] { [0.5; 2] }
    fn wheels_powered(&self) -> bool { true }
    fn cleaning(&self) -> [f64; 3] { [0.; 3] }
    fn fan_powered(&self) -> bool { false }
    fn emitters_lit(&self) -> bool { true }
    fn charger(&self) -> (ChargeLimits, bool) { Default::default() }
}

/// A second of driving without a chip: the body moves and its encoders say so.
#[test]
fn a_world_runs_alone() {
    let mut world = World::new(crate::robot::s50().clone());
    world.start(0, &Forward);
    let (mut now, mut edges) = (0, 0);
    while now < crate::tick::PER_SECOND {
        edges += world.step(now, &Forward).iter().filter(|c| matches!(c, Change::Encoder { .. })).count();
        now = world.next_event();
    }
    let Reply::Snapshot(snap) = world.physics.as_ref().unwrap().send(Request::Snapshot) else { panic!() };
    assert!(snap.pose[0] > 0.05, "{:?}", snap.pose);
    assert!(edges > 10, "{edges}");
}
