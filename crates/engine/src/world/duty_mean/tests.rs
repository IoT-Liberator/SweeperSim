// SPDX-License-Identifier: Apache-2.0
use super::*;

const SPAN: u64 = 180_000;
/// 0.6 ms in MCU ticks.
const PULSE: u64 = 43_200;

/// The window `[SPAN, 2 SPAN)` for a duty that follows `edges` (tick,
/// duty), seen as the bench sees it: sampled every 64 ticks and at the
/// two boundaries, each sample holding until the next.
fn window_of(edges: &[(u64, [f64; 2])]) -> Window {
    let mut mean = DutyMean::default();
    let level_at = |t: u64| {
        edges
            .iter()
            .rev()
            .find(|(at, _)| *at <= t)
            .map_or([0.0; 2], |e| e.1)
    };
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
            assert_eq!(
                w,
                Window {
                    mean: Some([d, -d]),
                    changes: 0
                }
            );
        }
    }
}

#[test]
fn a_short_pulse_has_the_same_weight_wherever_it_lies_in_the_span() {
    let wanted = 0.8 * PULSE as f64 / SPAN as f64;
    let mut first = None;
    // Within the span, touching its start, touching its end, off the
    // 64-tick sampling grid.
    for at in [
        0,
        1,
        1_000,
        64 * 700 + 17,
        90_000,
        SPAN - PULSE - 64,
        SPAN - PULSE,
    ] {
        let start = SPAN + at;
        let w = window_of(&[(start, [0.8, 0.0]), (start + PULSE, [0.0; 2])]);
        let got = w.mean.unwrap();
        // The edges are seen on the sampling grid: up to 64 ticks late
        // at each end, which can move the pulse but not its length by
        // more than the grid.
        assert!(
            (got[0] - wanted).abs() <= 64.0 / SPAN as f64 * 0.8,
            "at {at}: {got:?} vs {wanted}"
        );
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
            window_of(&[(start, [0.8, 0.0]), (start + PULSE, [0.0; 2])])
                .mean
                .unwrap()[0]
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
    assert_eq!(
        second.mean,
        Some([part(PULSE - before), -part(PULSE - before)])
    );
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
