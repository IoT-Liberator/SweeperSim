// SPDX-License-Identifier: Apache-2.0
//! Runs repeat bit for bit and stay finite.

use super::*;

#[test]
fn two_runs_are_bit_identical() {
    let trace = || {
        let mut d = Dynamics::new(&s50(), 0.70);
        wall(&mut d);
        (0..2000)
            .map(|i| {
                d.step(schedule(i));
                bits(d.state())
            })
            .collect::<Vec<_>>()
    };
    let (a, b) = (trace(), trace());
    let first = a.iter().zip(&b).position(|(a, b)| a != b);
    assert_eq!(first, None, "runs diverge at step {first:?}");
}

#[test]
fn two_instances_side_by_side_are_bit_identical() {
    // Built in the same order, then stepped in turn.
    let build = || {
        let mut d = Dynamics::new(&s50(), 0.70);
        wall(&mut d);
        d
    };
    let (mut a, mut b) = (build(), build());
    for i in 0..2000 {
        a.step(schedule(i));
        b.step(schedule(i));
        assert_eq!(bits(a.state()), bits(b.state()), "step {i}");
    }
}

/// Every number of a state, bit for bit, NaN payloads included.
fn bits(s: &State) -> Vec<u64> {
    let mut out: Vec<u64> = [s.axle, s.origin, s.attitude, s.velocity, s.angular_velocity]
        .iter()
        .flatten()
        .chain(&s.orientation)
        .chain(&s.suspension)
        .chain([&s.bumper, &s.swivel, &s.caster_load])
        .map(|v| v.to_bits())
        .collect();
    for w in &s.wheels {
        out.extend([w.angle, w.speed, w.load].map(f64::to_bits));
        out.push(u64::from(w.slipping));
    }
    for v in [s.bumper_contact, s.lds_cap] {
        out.push(v.map_or(u64::MAX, f64::to_bits));
        out.push(u64::from(v.is_some()));
    }
    out.push(u64::from(s.touching));
    out
}

/// The host-independent part of the timing measurement below: the
/// schedule runs to the end and leaves a finite state.
#[test]
fn four_thousand_steps_leave_a_finite_state() {
    let mut d = Dynamics::new(&s50(), 0.70);
    for i in 0..4000 {
        d.step(schedule(i % 2000));
    }
    let s = d.state();
    let finite = [s.axle, s.origin, s.attitude, s.velocity, s.angular_velocity]
        .iter()
        .flatten()
        .chain(&s.orientation)
        .chain(&s.suspension)
        .chain([&s.bumper, &s.swivel, &s.caster_load])
        .chain(s.wheels.iter().flat_map(|w| [&w.angle, &w.speed, &w.load]))
        .all(|v| v.is_finite());
    assert!(finite, "{s:?}");
}

/// A wall-clock measurement, not a correctness test: it fails on a loaded
/// machine, so it only runs on request, alone on the processor:
/// `cargo test --release -- --ignored --nocapture four_thousand_steps_time`
#[test]
#[ignore = "wall-clock measurement; run with --ignored --nocapture"]
fn four_thousand_steps_time_measurement() {
    // The best of five runs: the first runs overlap the others.
    let mut times = Vec::new();
    for _ in 0..5 {
        let mut d = Dynamics::new(&s50(), 0.70);
        let start = std::time::Instant::now();
        for i in 0..4000 {
            d.step(schedule(i % 2000));
        }
        times.push(start.elapsed().as_secs_f64());
    }
    let best = times.iter().copied().fold(f64::MAX, f64::min);
    println!(
        "4000 steps in {times:.3?} s, best {:.1} µs per step",
        best * 1e6 / 4000.0
    );
    assert!(best < 0.5, "{times:?}");
}
