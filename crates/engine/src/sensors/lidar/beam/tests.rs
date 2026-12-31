// SPDX-License-Identifier: Apache-2.0
//! A wide beam at an edge, on a wall and past a post.

use super::*;

/// A room 3 m square in cells of 1 cm, walled by the outermost cells, with
/// the cells filled inside `boxes` (`[x0, y0, x1, y1]`), seen by a scanner
/// of this beam.
fn room(boxes: &[[f64; 4]], beam: Option<Beam>) -> Lidar {
    let grid: String = (0..300 * 300)
        .map(|k| {
            let (i, j) = (k % 300, k / 300);
            let p = [(i as f64 + 0.5) * 0.01, (j as f64 + 0.5) * 0.01];
            let inside =
                |&[x0, y0, x1, y1]: &[f64; 4]| p[0] > x0 && p[0] < x1 && p[1] > y0 && p[1] < y1;
            let edge = i == 0 || j == 0 || i == 299 || j == 299;
            if edge || boxes.iter().any(inside) {
                '#'
            } else {
                '.'
            }
        })
        .collect();
    let sensor = Sensor {
        beam,
        ..Sensor::REFERENCE
    };
    Lidar::new(300, 300, 0.01, &grid, [0.; 3], 0, [0.; 3])
        .unwrap()
        .with_sensor(sensor)
}

const BEAM: Beam = Beam {
    wavelength: 800.,
    divergence: 0.02,
    merge: 0.2,
};

/// The sample of a beam that leaves (0.5, 1.5) at `angle` radians from +X.
fn read(map: &Lidar, angle: f64) -> f64 {
    map.sample(
        0,
        0,
        [0.5, 1.5, angle + DEFAULT_PHASE],
        &Placement::default(),
    )
    .distance
}

/// The distances read while the beam turns past the upper edge of a block
/// whose face is 1 m ahead.
fn across(behind: f64, beam: Option<Beam>) -> Vec<f64> {
    // The block's face at x = 1.5 up to y = 1.6, a second one `behind` it.
    let back = 1.5 + behind;
    let map = room(
        &[[1.5, 1.0, 1.52, 1.6], [back, 1.0, back + 0.02, 2.5]],
        beam,
    );
    (0..200)
        .map(|k| read(&map, 0.08 + 0.04 * k as f64 / 200.))
        .collect()
}

fn between(reads: &[f64], behind: f64) -> usize {
    reads
        .iter()
        .filter(|&&d| d > 1.02 && d < 1.0 + behind - 0.02)
        .count()
}

#[test]
fn a_wide_beam_reads_between_two_surfaces_close_behind_each_other() {
    assert!(between(&across(0.15, None), 0.15) == 0);
    let wide = across(0.15, Some(BEAM));
    // The light on each side changes over the width of the beam, 1.15 degrees,
    // a good half of the 2.3 the beam turns.
    let mixed = between(&wide, 0.15);
    assert!((40..160).contains(&mixed), "{mixed}");
    assert!(wide.windows(2).all(|w| w[1] >= w[0] - 1e-3), "{wide:?}");
}

#[test]
fn two_surfaces_far_apart_are_read_as_one_of_them() {
    assert_eq!(between(&across(0.6, Some(BEAM)), 0.6), 0);
}

#[test]
fn a_flat_wall_head_on_is_at_its_distance() {
    for beam in [None, Some(BEAM)] {
        let d = read(&room(&[], beam), 0.);
        assert!((d - 2.49).abs() < 2e-4, "{d}");
    }
}

#[test]
fn a_beam_of_the_same_inputs_reads_the_same() {
    assert_eq!(across(0.15, Some(BEAM)), across(0.15, Some(BEAM)));
}

#[test]
fn the_receiver_takes_the_centroid_of_a_spot_and_the_strongest_spot() {
    let echo = |strength, distance| Echo {
        strength,
        distance,
        ..Echo::default()
    };
    let read = |echoes: &mut [Echo]| received(echoes, 0.2).map(|e| e.distance);
    assert_eq!(read(&mut []), None);
    let one = read(&mut [echo(1., 1.1), echo(1., 1.0)]).unwrap();
    assert!((one - 2. / (1. + 1. / 1.1)).abs() < 1e-12, "{one}");
    assert_eq!(
        read(&mut [echo(1., 2.0), echo(3., 1.0), echo(1.5, 2.0)]),
        Some(1.0)
    );
}
