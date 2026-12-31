// SPDX-License-Identifier: Apache-2.0
//! Made-up rooms with a black thing or a pane of glass in them.

use super::*;
use crate::scene::floor_relief::Surface;
use crate::scene::geometry_files::Ground;

/// Cells of 5 cm in a room 3 m square, walled by the outermost cells.
const N: usize = 60;

/// A wall face at x = 2.95 and whatever `elements` the surface file adds, seen
/// by a scanner that answers with `answers`.
fn room(elements: &str, answers: &[Answer]) -> Lidar {
    let grid: String = (0..N * N)
        .map(|k| (k % N, k / N))
        .map(|(i, j)| {
            if i == 0 || j == 0 || i == N - 1 || j == N - 1 {
                '#'
            } else {
                '.'
            }
        })
        .collect();
    let xml = format!(r#"<surface width="{N}" height="{N}" cell=".05">{elements}</surface>"#);
    let surface = Surface::parse(&xml, N, N, 0.05, &grid, [0.; 3]).unwrap();
    let ground = Ground {
        mesh: None,
        relief: None,
        regions: Vec::new(),
        glass: surface.glass,
        finishes: surface.finishes,
    };
    let mut scan = Lidar::new(N, N, 0.05, &grid, [0.; 3], 0, [0.; 3])
        .unwrap()
        .with_sensor(Sensor {
            range: 8.,
            ..Sensor::REFERENCE
        })
        .attach_ground(Some(Arc::new(ground)))
        .unwrap();
    scan.answers = answers.into();
    scan
}

/// The finish on the whole of the wall at x = 2.95.
const WALL: &str = r#"<finish name="black_gloss" x="2.95" y="0" x2="2.95" y2="3" width=".02" bottom="0" height=".5"/>"#;

/// Everything lost up to half a metre head on and at any distance at a slant
/// of 60 degrees, a quarter at 2 m head on.
fn gloss() -> Answer {
    Answer {
        name: "black_gloss",
        incidences: vec![0.0, 60f64.to_radians()],
        lost: vec![
            (0.5, vec![1.0, 1.0]),
            (1.0, vec![0.0, 1.0]),
            (2.0, vec![0.25, 1.0]),
        ],
        offset: 0.0,
    }
}

/// Sample number `n` of a beam `degrees` from +X, `far` m before the wall.
fn read(scan: &Lidar, n: u64, far: f64, degrees: f64) -> Ray {
    let sensor = scan.sensor;
    let bin = n % sensor.bins;
    let yaw = degrees.to_radians() - sensor.beam_angle_at(0.0, bin, sensor.hz * TAU);
    let at = Placement {
        scanner_z: 0.08,
        ..Placement::default()
    };
    scan.measure(n, 0, [2.95 - far, 1.5, yaw], &at)
}

fn lost(scan: &Lidar, far: f64, degrees: f64) -> f64 {
    (0..4000)
        .filter(|&n| read(scan, n, far, degrees).distance == 0.0)
        .count() as f64
        / 4000.0
}

#[test]
fn the_share_lost_is_read_from_the_table_and_held_at_its_edges() {
    let a = gloss();
    let at = |d: f64, degrees: f64| a.lost_share(d, degrees.to_radians());
    for (d, degrees, share) in [
        (0.2, 0., 1.),
        (1.0, 0., 0.),
        (0.75, 0., 0.5),
        (1.5, 30., 0.5625),
        (9., 0., 0.25),
        (1., 80., 1.),
    ] {
        assert!(
            (at(d, degrees) - share).abs() < 1e-9,
            "{d} m {degrees} deg: {}",
            at(d, degrees)
        );
    }
}

#[test]
fn a_black_wall_is_lost_near_and_at_a_slant_and_seen_far_away() {
    let scan = room(WALL, &[gloss()]);
    assert_eq!(lost(&scan, 0.2, 0.), 1.0);
    assert_eq!(lost(&scan, 1.0, 0.), 0.0);
    // At 30 degrees the way is 1.15 m: a slant of half the table's, 0.5 and a bit.
    let share = lost(&scan, 1.0, 30.);
    assert!((share - 0.52).abs() < 0.03, "{share}");
    let gone = read(&scan, 0, 0.2, 0.);
    assert!(gone.distance == 0.0 && !gone.blocked && gone.bend == Bend::default());
}

#[test]
fn the_same_seed_loses_the_same_rays() {
    let distances = |seed| {
        let mut scan = room(WALL, &[gloss()]);
        scan.reseed(seed);
        (0..400)
            .map(|n| read(&scan, n, 1.0, 30.).distance.to_bits())
            .collect::<Vec<_>>()
    };
    assert_eq!(distances(7), distances(7));
    assert_ne!(distances(7), distances(8));
}

#[test]
fn without_a_finish_or_without_an_answer_every_sample_is_as_before() {
    let plain = room("", &[]);
    let others = [room("", &[gloss()]), room(WALL, &[])];
    for n in 0..400 {
        let (far, degrees) = (0.2 + n as f64 * 0.005, n as f64 * 0.9);
        let want = read(&plain, n, far, degrees);
        for scan in &others {
            assert_eq!(read(scan, n, far, degrees), want);
        }
    }
}

#[test]
fn a_finish_read_farther_moves_the_reading_along_the_ray() {
    let window = Answer {
        name: "black_gloss",
        incidences: vec![0.0],
        lost: Vec::new(),
        offset: 0.02,
    };
    let ray = read(&room(WALL, &[window]), 0, 1.0, 0.);
    assert!(
        (ray.distance - read(&room("", &[]), 0, 1.0, 0.).distance - 0.02).abs() < 1e-9,
        "{}",
        ray.distance
    );
    assert!((ray.end[0] - ray.origin[0] - ray.distance).abs() < 1e-9);
}

/// A pane along x = 2, clear enough for every way through it to be read.
const PANE: &str =
    r#"<glass x="2" y="0" x2="2" y2="3" bottom="0" height=".5" width=".01" extinction="0"/>"#;

/// A scanner that loses `share` of what comes back through or off glass.
fn at_glass(share: f64) -> Answer {
    Answer {
        name: "glass",
        incidences: vec![0.0],
        lost: vec![(1.0, vec![share])],
        offset: 0.0,
    }
}

#[test]
fn a_scanner_that_loses_at_glass_loses_what_comes_through_a_pane_or_off_it() {
    let (plain, lossy) = (room(PANE, &[]), room(PANE, &[at_glass(1.0)]));
    // Through the pane to the wall behind, and off the pane to the wall in
    // front of it.
    for (far, degrees, turns) in [(1.95, 30., 0), (1.0, 80., 1)] {
        let seen = read(&plain, 0, far, degrees);
        assert!(seen.distance > 0., "{degrees}");
        assert_eq!(seen.bend.turns, turns, "{degrees}");
        let gone = read(&lossy, 0, far, degrees);
        assert!(gone.distance == 0.0 && gone.bend == Bend::default());
    }
    let share = lost(&room(PANE, &[at_glass(0.3)]), 1.95, 30.);
    assert!((share - 0.3).abs() < 0.03, "{share}");
}

#[test]
fn the_panes_own_echo_and_a_way_beside_it_lose_nothing_at_glass() {
    let (plain, lossy) = (room(PANE, &[]), room(PANE, &[at_glass(1.0)]));
    // Head on to the pane, and away from it.
    for degrees in [0., 180.] {
        let seen = read(&plain, 0, 1.95, degrees);
        assert!(seen.distance > 0.);
        assert_eq!(read(&lossy, 0, 1.95, degrees), seen);
    }
}

#[test]
fn a_scene_cannot_name_glass_as_a_finish() {
    let xml = r#"<surface width="1" height="1" cell="1"><finish name="glass" x="0" y="0" x2="1" y2="0" width=".1" bottom="0" height="1"/></surface>"#;
    assert!(Surface::parse(xml, 1, 1, 1.0, ".", [0.; 3]).is_err());
}

#[test]
fn a_finish_the_format_does_not_name_is_refused_by_name() {
    let xml = r#"<surface width="1" height="1" cell="1"><finish name="pink" x="0" y="0" x2="1" y2="0" width=".1" bottom="0" height="1"/></surface>"#;
    let refused = Surface::parse(xml, 1, 1, 1.0, ".", [0.; 3])
        .map(|_| ())
        .unwrap_err()
        .to_string();
    assert!(
        refused.contains("\"pink\"") && refused.contains("black_window"),
        "{refused}"
    );
}

#[test]
fn only_the_k10_plus_says_how_its_scanner_answers() {
    let k10 = crate::description::resolve_value("switchbot_k10_plus")
        .unwrap()
        .robot;
    let names: Vec<_> = k10.finishes.iter().map(|a| a.name).collect();
    assert_eq!(
        names,
        ["black_gloss", "black_matt", "black_window", "glass"]
    );
    assert!(crate::description::s50().finishes.is_empty());
}
