// SPDX-License-Identifier: Apache-2.0
use super::*;

/// Step `n`, from 1, with a value of its own in every quantity.
fn step(n: u64) -> PhysicsV1 {
    PhysicsV1 {
        run: 1,
        sequence: n,
        ticks: n * STEP,
        roll: 0.1,
        pitch: -0.2,
        accel: [-1.25, 2., 9.8],
        yaw_rate: -1.,
        suspension: [0.001, -0.003],
        compression: [0.011, 0.007],
        speed: [std::f64::consts::TAU, -std::f64::consts::PI],
        rim: [0.2, -0.1],
        load: [9., 17.],
        swivel: std::f64::consts::PI,
        bumper: -0.0045,
        flags: 4 | 32,
        ..Default::default()
    }
}

fn plot(steps: &[PhysicsV1], end: u64, span: u64, columns: usize) -> Vec<Lane> {
    lanes(&steps.iter().collect::<Vec<_>>(), end, span, columns)
}

#[test]
fn the_shared_data_is_eleven_lanes_with_both_of_each_pair() {
    let steps: Vec<_> = (1..=4).map(step).collect();
    let lanes = plot(&steps, 4 * STEP, 4 * STEP, 100);
    let lines: Vec<_> = lanes.iter().map(|l| l.traces.len()).collect();
    assert_eq!(lines, [2, 2, 1, 1, 2, 2, 2, 2, 2, 1, 1]);
    let expected = [
        &[0.1_f64.to_degrees(), -0.2_f64.to_degrees()][..],
        &[-1.25, 2.],
        &[9.8],
        &[-1.],
        &[1., -3.],
        &[60., -30.],
        &[0.2, -0.1],
        &[9., 17.],
        &[1., 0.],
        &[180.],
        &[4.5],
    ];
    for (i, (lane, expected)) in lanes.iter().zip(expected).enumerate() {
        for (trace, expected) in lane.traces.iter().zip(expected) {
            let read = trace.reading.unwrap();
            assert!((read - expected).abs() < 1e-9, "lane {i}: {read}");
            assert!(!trace.segments[0].is_empty(), "lane {i} is not drawn");
        }
    }
    // A pair shares its scale, and yes or no has none to choose.
    assert_eq!((lanes[7].scale, lanes[8].scale), (20., 1.));
    assert!(lanes[8].digital);
    assert_eq!(default_span(), 6);
    assert_eq!(span_labels()[..2], ["1 ms", "5 ms"]);
    assert_eq!(span_labels().last().unwrap(), "120 s");
    assert_eq!(span_ticks(3), 100 * 72_000);
}

#[test]
fn nothing_joins_across_a_loss_or_a_new_world() {
    let mut steps: Vec<_> = (1..=9).map(step).collect();
    steps.remove(2);
    for later in &mut steps[5..] {
        later.epoch = 1;
    }
    // A short span, step held, and a long one, several steps to a pixel.
    for (span, columns) in [(9 * STEP, 900), (9 * STEP, 3)] {
        let lanes = plot(&steps, 9 * STEP, span, columns);
        assert_eq!(lanes[0].traces[0].segments.len(), 3, "{columns} columns");
    }
}

#[test]
fn a_step_holds_until_the_next_is_due() {
    let lanes = plot(&[step(1)], 3 * STEP / 2, STEP, 1000);
    assert_eq!(
        lanes[2].traces[0].segments,
        [vec![[0.5, 9.8], [1., 9.8]]],
        "from the step to the cursor"
    );
    // Once the next is due the reading is gone.
    assert!(lanes[2].traces[0].reading.is_some());
    let lanes = plot(&[step(1)], 2 * STEP, 4 * STEP, 1000);
    assert!(lanes[2].traces[0].reading.is_none());
}

#[test]
fn a_part_the_robot_lacks_reads_nothing() {
    let mut steps = [step(1), step(2)];
    for step in &mut steps {
        step.flags = 0;
    }
    let lanes = plot(&steps, 2 * STEP, STEP, 100);
    assert!(lanes[9].traces[0].reading.is_none() && lanes[9].traces[0].segments.is_empty());
    assert_eq!(lanes[10].traces[0].reading, Some(4.5));
}

#[test]
fn a_short_peak_stays_while_the_plot_moves_on() {
    // 120 s of steps with one out of the line, on 900 pixels.
    let (span, peak) = (120 * HZ as u64, 30_001 * STEP);
    let value = |t: u64| if t == peak { 2.9 } else { 0.1 };
    for end in 48_000..48_200_u64 {
        let samples: Vec<_> = (end - 47_999..=end)
            .map(|i| (i * STEP, value(i * STEP)))
            .collect();
        let line = envelope(&samples, span / 900);
        assert!(line.contains(&(peak, 2.9)), "gone at step {end}");
        assert!(line.len() <= 2 * 902, "{} points", line.len());
        assert!(line.windows(2).all(|p| p[0].0 < p[1].0), "out of order");
    }
}

#[test]
fn few_samples_are_drawn_as_they_are() {
    let samples = [(10, 1.), (20, -1.), (30, 0.5)];
    assert_eq!(envelope(&samples, 5), samples);
}

#[test]
fn the_scale_is_round_and_calm() {
    for (peak, scale) in [
        (0., 0.01),
        (2.36, 3.),
        (2.89, 3.),
        (3., 3.),
        (17.4, 20.),
        (9.02, 10.),
    ] {
        let round = round_scale(peak);
        assert!((round - scale).abs() < 1e-9, "{peak}: {round}");
    }
}

#[test]
fn the_castor_is_a_direction_within_half_a_turn_and_no_line_crosses_the_jump() {
    let turned = |n: u64, degrees: f64| PhysicsV1 {
        swivel: degrees.to_radians(),
        ..step(n)
    };
    // Two turns and a little, then over the back of the robot and on.
    let steps = [
        turned(1, -720.4),
        turned(2, 170.),
        turned(3, 179.),
        turned(4, 181.),
        turned(5, 190.),
    ];
    for (span, columns) in [(5 * STEP, 900), (5 * STEP, 2)] {
        let lanes = plot(&steps, 5 * STEP, span, columns);
        let castor = &lanes[9].traces[0];
        assert!((castor.reading.unwrap() + 170.).abs() < 1e-9);
        assert_eq!(lanes[9].scale, 200.);
        // Only within a run does a line join two points.
        for run in &castor.segments {
            let joined = run.windows(2).all(|p| (p[1][1] - p[0][1]).abs() <= 180.);
            assert!(joined, "{columns} columns: {run:?}");
        }
        assert_eq!(castor.segments.len(), 2, "{columns} columns");
    }
    let first = plot(&steps[..1], STEP, STEP, 900);
    assert!((first[9].traces[0].reading.unwrap() + 0.4).abs() < 1e-9);
}
