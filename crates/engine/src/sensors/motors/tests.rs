// SPDX-License-Identifier: Apache-2.0
use super::*;

/// The fan and both brushes at 60 %.
fn cleaning() -> Drive {
    Drive { cleaning: [0.6; 3], fan_powered: true, ..Default::default() }
}

#[test]
fn a_fan_turns_without_a_chip() {
    let mut f = Feedback::new(crate::description::s50().clone(), 0);
    let drive = Drive { fan_powered: true, cleaning: [0.6, 0.0, 0.0], ..Default::default() };
    for _ in 0..400 {
        f.sample(&drive, &Load::default());
    }
    assert!(f.fan_hz > 0 && f.sense[2] > 0.0);
    let half_turn = crate::tick::PER_SECOND.div_ceil(2 * u64::from(f.fan_hz));
    assert_eq!(f.tach(half_turn), Some(true));
}

#[test]
fn fan_spins_up_then_coasts_with_powered_tach_and_zero_off_current() {
    let mut f = Feedback::default();
    f.sample(&cleaning(), &Load::default());
    let startup = f.fan_hz;
    for _ in 0..400 { f.sample(&cleaning(), &Load::default()); }
    let steady = f.fan_hz;
    assert!(startup > 0 && startup < steady, "startup={startup} steady={steady}");
    f.sample(&Drive { cleaning: [0., 0.6, 0.6], ..cleaning() }, &Load::default());
    assert!(f.fan_hz > 0 && f.fan_hz < steady);
    assert_eq!(f.sense[2], 0.0);
}

#[test]
fn brush_reversal_draws_more_than_steady_running() {
    let mut f = Feedback::default();
    for _ in 0..400 { f.sample(&cleaning(), &Load::default()); }
    let steady = f.sense;
    let reversed = Drive { cleaning: [0.6, -0.6, -0.6], ..cleaning() };
    f.sample(&reversed, &Load::default());
    assert!(f.sense[3] > steady[3] && f.sense[4] > steady[4],
        "reversed={:?} steady={steady:?}", f.sense);
    assert!(f.rotor_speed[1] > 0. && f.rotor_speed[2] > 0.);
    for _ in 0..400 { f.sample(&reversed, &Load::default()); }
    assert!(f.rotor_speed[1] < 0. && f.rotor_speed[2] < 0.);
    for i in 3..5 { assert!((f.sense[i] - steady[i]).abs() < 1.0 / 4096.0); }
    assert_eq!(f.auxiliary, [0.6; 3]);
}

#[test]
fn shaft_energy_obeys_voltage_under_load_and_when_disabled() {
    let mut f = Feedback::default();
    let c = crate::description::s50().motor_feedback.as_ref().unwrap().cleaning.unwrap();
    let energy = |speed: [f64; 3]| (0..3).map(|i| 0.5 * c.inertia[i] * speed[i].powi(2)).sum::<f64>();
    let mut trial = |drive: &Drive, v, contact| {
        for _ in 0..500 {
            let before = energy(f.rotor_speed);
            f.sample(drive, &Load { pack_v: Some(v), brush_contact: contact, ..Default::default() });
            let work = f.load_ma / 1000. * v * crate::physics::dynamics::DT;
            assert!(energy(f.rotor_speed) - before <= work + 1e-12);
        }
        (f.rotor_speed, f.sense, f.load_ma)
    };
    let nominal = trial(&cleaning(), c.reference_v, [1.; 2]);
    let lifted = trial(&cleaning(), c.reference_v, [0.; 2]);
    for i in 1..3 {
        assert!(lifted.0[i] > nominal.0[i]);
        assert!(lifted.1[i+2] < nominal.1[i+2]);
    }
    let low = trial(&cleaning(), c.reference_v * 0.75, [1.; 2]);
    assert!((0..3).all(|i| low.0[i] < nominal.0[i]));
    let no_supply = trial(&cleaning(), 0., [1.; 2]);
    assert_eq!((no_supply.1, no_supply.2), ([0.0; 5], 0.));
    let disabled = trial(&Drive::default(), c.reference_v, [1.; 2]);
    assert_eq!((disabled.1, disabled.2), ([0.0; 5], 0.));
    assert_eq!(f.auxiliary, [0.; 3]);
    assert_eq!(f.fan_hz, 0);
}

#[test]
fn shaft_stall_recovery_and_fan_airflow_use_separate_loads() {
    let model = crate::description::s50().motor_feedback.as_ref().unwrap();
    let mut c = model.cleaning.unwrap();
    for i in 0..3 {
        let rated = model.counts[i].map(|n| n * model.current_ma.unwrap()[i+2] / 4096. / 1000.);
        let mut speed = 0.;
        let mut run = |spec: &crate::description::CleaningDrives, duty| {
            let mut amps = 0.;
            for _ in 0..1200 {
                amps = rotor_step(&mut speed, spec, i, rated, duty, spec.reference_v, 1.).0;
            }
            (speed, amps)
        };
        let nominal = run(&c, 1.);
        assert!((nominal.0 / c.speed[i] - 1.).abs() < 1e-5);
        assert!((nominal.1 / rated[1] - 1.).abs() < 1e-5);
        if i == 0 {
            c.restriction = 0.75;
            let restricted = run(&c, 1.);
            assert!(restricted.0 > nominal.0 && restricted.1 < nominal.1);
        } else {
            c.drag[i-1] = 1.;
            let jammed = run(&c, 1.);
            assert_eq!(jammed.0, 0.);
            assert!((jammed.1 - c.stall_a[i]).abs() < 1e-10);
            c.drag[i-1] = 0.;
            let recovered = run(&c, -1.);
            assert!((nominal.0 + recovered.0).abs() < 1e-6);
        }
    }
}

const SPAN: u64 = 180_000;
/// 0.6 ms in MCU ticks.
const PULSE: u64 = 43_200;

/// The window `[SPAN, 2 SPAN)` for a duty that follows `edges` (tick,
/// duty), seen as the bench sees it: sampled every 64 ticks and at the
/// two boundaries, each sample holding until the next.
fn window_of(edges: &[(u64, [f64; 2])]) -> Window {
    let mut mean = DutyMean::default();
    let level_at = |t: u64| edges.iter().rev().find(|(at, _)| *at <= t).map_or([0.0; 2], |e| e.1);
    let mut times: Vec<u64> = (0..=2 * SPAN).step_by(64).chain([SPAN, 2 * SPAN]).collect();
    times.sort();
    times.dedup();
    for t in times {
        match t {
            0 | SPAN => {
                mean.boundary(t, level_at(t));
            }
            t if t == 2 * SPAN => return mean.boundary(t, level_at(t)),
            t => mean.sample(t, level_at(t)),
        }
    }
    unreachable!()
}

#[test]
fn a_constant_duty_is_returned_exactly() {
    for d in [0.6, -0.35, 0.1 + 0.2, 1.0 / 3.0, 0.0] {
        let mut mean = DutyMean::default();
        assert_eq!(mean.boundary(0, [d, -d]).mean, None);
        for k in 1..50u64 {
            for t in (0..SPAN).step_by(127) {
                mean.sample((k - 1) * SPAN + t, [d, -d]);
            }
            let w = mean.boundary(k * SPAN, [d, -d]);
            assert_eq!(w, Window { mean: Some([d, -d]), changes: 0 });
        }
    }
}

#[test]
fn a_short_pulse_has_the_same_weight_wherever_it_lies_in_the_span() {
    let wanted = 0.8 * PULSE as f64 / SPAN as f64;
    let mut first = None;
    // Within the span, touching its start, touching its end, off the
    // 64-tick sampling grid.
    for at in [0, 1, 1_000, 64 * 700 + 17, 90_000, SPAN - PULSE - 64, SPAN - PULSE] {
        let start = SPAN + at;
        let w = window_of(&[(start, [0.8, 0.0]), (start + PULSE, [0.0; 2])]);
        let got = w.mean.unwrap();
        // The edges are seen on the sampling grid: up to 64 ticks late
        // at each end, which can move the pulse but not its length by
        // more than the grid.
        assert!((got[0] - wanted).abs() <= 64.0 / SPAN as f64 * 0.8, "at {at}: {got:?} vs {wanted}");
        assert_eq!(got[1], 0.0);
        // Both edges, except the start edge that is the boundary sample
        // itself, which belongs to this window's base.
        assert_eq!(w.changes, if at == 0 { 1 } else { 2 }, "{w:?}");
        first.get_or_insert(got[0]);
    }
    // On the grid the weight is the same to the last bit.
    let on_grid: Vec<f64> = [0, 64 * 100, 64 * 1000, SPAN - PULSE - 128]
        .into_iter()
        .map(|at| {
            let start = (SPAN / 64 + 1) * 64 + at - at % 64;
            window_of(&[(start, [0.8, 0.0]), (start + PULSE, [0.0; 2])]).mean.unwrap()[0]
        })
        .collect();
    assert!(on_grid.windows(2).all(|w| w[0] == w[1]), "{on_grid:?}");
    assert_eq!(on_grid[0], wanted);
}

#[test]
fn a_pulse_across_the_boundary_is_split_by_time() {
    // 0.2 ms of the pulse before the boundary at 2 SPAN, 0.4 ms after.
    let before = 14_400;
    let mut mean = DutyMean::default();
    mean.boundary(0, [0.0; 2]);
    mean.boundary(SPAN, [0.0; 2]);
    mean.sample(2 * SPAN - before, [0.5, -0.5]);
    let first = mean.boundary(2 * SPAN, [0.5, -0.5]);
    mean.sample(2 * SPAN + PULSE - before, [0.0; 2]);
    let second = mean.boundary(3 * SPAN, [0.0; 2]);
    let part = |ticks: u64| ticks as f64 / SPAN as f64 * 0.5;
    assert_eq!(first.mean, Some([part(before), -part(before)]));
    assert_eq!(second.mean, Some([part(PULSE - before), -part(PULSE - before)]));
    // One edge in each of the windows (the first at its start edge, the
    // boundary sample that already shows the pulse is not a change of
    // the window that follows).
    assert_eq!((first.changes, second.changes), (1, 1));
    // The impulses add up to the pulse's.
    let sum = first.mean.unwrap()[0] + second.mean.unwrap()[0];
    assert!((sum - part(PULSE)).abs() < 1e-15);
}

#[test]
fn driven_braked_and_coasting_time_average_as_signed_numbers() {
    // A quarter of the span forward at 0.8, a quarter in reverse at
    // 0.4, a quarter braked (read as 0) and a quarter off (0).
    let q = SPAN / 4;
    let mut mean = DutyMean::default();
    mean.boundary(0, [0.0; 2]);
    mean.sample(0, [0.8, 0.0]);
    mean.sample(q, [-0.4, 0.0]);
    mean.sample(2 * q, [0.0; 2]);
    mean.sample(3 * q, [0.0; 2]);
    let w = mean.boundary(SPAN, [0.0; 2]);
    let [left, right] = w.mean.unwrap();
    assert!((left - (0.8 - 0.4) / 4.0).abs() < 1e-15, "{left}");
    assert_eq!(right, 0.0);
    // Forward, reverse, off.
    assert_eq!(w.changes, 3);
}

#[test]
fn a_current_sense_comes_out_as_a_fraction_of_full_scale() {
    let mut f = Feedback::default();
    for _ in 0..400 {
        f.sample(&cleaning(), &Load::default());
    }
    assert!(f.sense[2..].iter().all(|&share| share > 0.0 && share < 1.0), "{:?}", f.sense);
}
