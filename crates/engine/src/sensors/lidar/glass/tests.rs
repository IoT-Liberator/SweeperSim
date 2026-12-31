// SPDX-License-Identifier: Apache-2.0
//! Made-up rooms with a pane in them.

use super::*;
use crate::scene::floor_relief::Surface;
use crate::scene::geometry_files::Ground;
use crate::scene::mesh::{tests::patch, MeshScene};

/// Cells of 5 cm in a room 3 m square, walled by the outermost cells.
const N: usize = 60;

/// A scanner without a lens offset that sees 8 m, over the room and the
/// cells filled inside `boxes` (`[x0, y0, x1, y1]`), with `panes` in it.
fn room(boxes: &[[f64; 4]], panes: &str, mesh: bool) -> Lidar {
    let grid: String = (0..N * N)
        .map(|k| {
            let (i, j) = (k % N, k / N);
            let p = [(i as f64 + 0.5) * 0.05, (j as f64 + 0.5) * 0.05];
            let inside =
                |&[x0, y0, x1, y1]: &[f64; 4]| p[0] > x0 && p[0] < x1 && p[1] > y0 && p[1] < y1;
            let edge = i == 0 || j == 0 || i == N - 1 || j == N - 1;
            if edge || boxes.iter().any(inside) {
                '#'
            } else {
                '.'
            }
        })
        .collect();
    let xml = format!(r#"<surface width="{N}" height="{N}" cell=".05">{panes}</surface>"#);
    let surface = Surface::parse(&xml, N, N, 0.05, &grid, [0.; 3]).unwrap();
    let mesh = mesh.then(|| {
        // The four walls' inner faces, 40 cm high.
        let wall = |[ax, ay]: [f64; 2], [bx, by]: [f64; 2]| {
            [
                [ax, ay, 0., bx, by, 0., bx, by, 0.4],
                [ax, ay, 0., bx, by, 0.4, ax, ay, 0.4],
            ]
        };
        let c = [[0.05, 0.05], [2.95, 0.05], [2.95, 2.95], [0.05, 2.95]];
        let walls: Vec<_> = (0..4).flat_map(|i| wall(c[i], c[(i + 1) % 4])).collect();
        let floor = patch(&crate::scene::mesh::tests::square(3., 0.));
        Arc::new(MeshScene::new(floor, Some(patch(&walls)), None))
    });
    let ground = Ground {
        mesh,
        relief: None,
        regions: Vec::new(),
        glass: surface.glass,
        finishes: Vec::new(),
    };
    let sensor = Sensor {
        range: 8.,
        ..Sensor::REFERENCE
    };
    Lidar::new(N, N, 0.05, &grid, [0.; 3], 0, [0.; 3])
        .unwrap()
        .with_sensor(sensor)
        .attach_ground(Some(Arc::new(ground)))
        .unwrap()
}

/// The way along the places the light of `ray` went, m.
fn way(ray: &Ray) -> f64 {
    let mut at = ray.origin;
    let places = &ray.bend.places[..=ray.bend.turns as usize];
    places
        .iter()
        .map(|&p| (p[0] - at[0]).hypot(p[1] - std::mem::replace(&mut at, p)[1]))
        .sum()
}

/// A pane along x = `x`, from y = `y0` to `y1`, 1 cm thick and 50 cm high.
fn pane(x: f64, y0: f64, y1: f64) -> String {
    format!(r#"<glass x="{x}" y="{y0}" x2="{x}" y2="{y1}" bottom="0" height=".5" width=".01"/>"#)
}

/// The sample of a beam that leaves `from`, `degrees` from +X, 8 cm up.
fn beam(map: &Lidar, from: [f64; 2], degrees: f64) -> Ray {
    let yaw = degrees.to_radians() + DEFAULT_PHASE;
    let at = Placement {
        scanner_z: 0.08,
        ..Placement::default()
    };
    map.sample(0, 0, [from[0], from[1], yaw], &at)
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-6, "{a} vs {b}");
}

#[test]
fn head_on_the_pane_returns_the_beam_from_its_near_face() {
    for mesh in [false, true] {
        let map = room(&[], &pane(2., 0.5, 2.5), mesh);
        close(beam(&map, [1., 1.5], 0.).distance, 0.995);
        // A few degrees off it still does, on a lobe narrower than ten.
        close(
            beam(&map, [1., 1.5], 2.).distance,
            0.995 / 2f64.to_radians().cos(),
        );
        assert!(beam(&map, [1., 1.5], 10.).distance != 0.995 / 10f64.to_radians().cos());
    }
}

#[test]
fn obliquely_the_wall_behind_is_seen_at_its_true_distance() {
    for mesh in [false, true] {
        // A wall close behind the pane: the mesh's room has it at 2.95 m.
        let (boxes, x): (&[[f64; 4]], f64) = if mesh {
            (&[], 2.6)
        } else {
            (&[[1.8, 0.5, 2.0, 2.5]], 1.5)
        };
        let map = room(boxes, &pane(x, 0.5, 2.5), mesh);
        let (from, wall) = if mesh {
            ([2.3, 1.2], 2.95)
        } else {
            ([1.0, 1.2], 1.8)
        };
        let ray = beam(&map, from, 30.);
        let distance = (wall - from[0]) / 30f64.to_radians().cos();
        close(ray.distance, distance);
        close(ray.end[0], wall);
    }
}

#[test]
fn a_mirror_image_stands_at_the_unfolded_distance_behind_the_pane() {
    // At 80 degrees from the pane's normal it mirrors half of the light: the
    // block at y = 2.2, on the robot's side, is nearer than what lies behind.
    let map = room(&[[1.6, 2.2, 1.95, 2.35]], &pane(2., 0.5, 2.5), false);
    let (from, a) = ([1.8, 0.3], 80f64.to_radians());
    let ray = beam(&map, from, 80.);
    let distance = (2.2 - from[1]) / a.sin();
    close(ray.distance, distance);
    close(ray.end[0], from[0] + distance * a.cos());
    close(ray.end[1], 2.2);
    assert!(
        ray.end[0] > 2.0,
        "the image lies behind the pane: {:?}",
        ray.end
    );
    // The light turned at the pane's near face and ended on the block itself.
    assert_eq!(ray.bend.turns, 1);
    let [turn, real, ..] = ray.bend.places;
    close(turn[0], 1.995);
    close(turn[1], from[1] + (1.995 - from[0]) * a.tan());
    close(real[0], 2. * 1.995 - ray.end[0]);
    close(real[1], 2.2);
    close(way(&ray), distance);
    // Without the pane the same beam runs to the far wall.
    let open = room(&[[1.6, 2.2, 1.95, 2.35]], "", false);
    assert!(beam(&open, from, 80.).distance > 2.6);
}

#[test]
fn nothing_comes_back_when_every_path_is_too_weak() {
    // Obliquely: the far wall through the pane and the mirrored one are both
    // beyond what the scanner can tell from nothing.
    let dull = pane(1.5, 0.5, 2.5).replace("/>", r#" extinction="150"/>"#);
    let map = room(&[], &dull, false);
    let ray = beam(&map, [1., 0.6], 50.);
    assert_eq!(ray.distance, 0.);
    // The ray is drawn to the wall the light went on to, not to the range.
    close(ray.end[0], 2.95);
}

#[test]
fn a_beam_over_under_or_beside_the_pane_is_not_touched() {
    let high = r#"<glass x="2" y=".5" x2="2" y2="2.5" bottom=".2" height=".5" width=".01"/>"#;
    close(beam(&room(&[], high, false), [1., 1.5], 0.).distance, 1.95);
    close(
        beam(&room(&[], &pane(2., 0.5, 1.0), false), [1., 1.5], 0.).distance,
        1.95,
    );
}

#[test]
fn a_scene_with_a_pane_leaves_every_other_beam_as_it_was() {
    let (glazed, open) = (room(&[], &pane(2., 0.5, 1.0), false), room(&[], "", false));
    for degrees in 90..270 {
        assert_eq!(
            beam(&glazed, [1.5, 1.5], degrees as f64),
            beam(&open, [1.5, 1.5], degrees as f64),
            "{degrees}"
        );
    }
}

#[test]
fn two_panes_facing_each_other_end_the_beam() {
    let map = room(&[], &(pane(1., 0.3, 2.7) + &pane(2., 0.3, 2.7)), false);
    close(beam(&map, [1.5, 1.5], 0.).distance, 0.495);
    close(beam(&map, [1.5, 1.5], 180.).distance, 0.495);
    for degrees in 0..360 {
        let ray = beam(&map, [1.5, 1.5], degrees as f64 + 0.3);
        assert!(ray.distance < 8., "{degrees}: {}", ray.distance);
    }
}

#[test]
fn a_beam_mirrored_twice_tells_both_turns() {
    // Near grazing between two panes 20 cm apart: off one, off the other, and
    // on to the wall at y = 2.95.
    let map = room(&[], &(pane(1.4, 0.3, 2.7) + &pane(1.6, 0.3, 2.7)), false);
    let ray = beam(&map, [1.5, 0.3], 83.);
    assert_eq!(ray.bend.turns, 2);
    let [first, second, real, _] = ray.bend.places;
    close(first[0], 1.595);
    close(second[0], 1.405);
    close(real[1], 2.95);
    close(way(&ray), ray.distance);
}

#[test]
fn only_a_mirrored_reading_has_a_bend() {
    let map = room(&[], &pane(2., 0.5, 2.5), false);
    // The pane's own echo head on, and nothing but the room behind.
    for degrees in [0., 180.] {
        assert_eq!(beam(&map, [1., 1.5], degrees).bend, Bend::default());
    }
    // Through the pane to the wall behind.
    let map = room(&[[1.8, 0.5, 2.0, 2.5]], &pane(1.5, 0.5, 2.5), false);
    assert_eq!(beam(&map, [1., 1.2], 30.).bend, Bend::default());
    // Nothing comes back: no path either.
    let map = room(&[], &pane(1.5, 0.5, 2.5), false);
    assert_eq!(beam(&map, [1., 0.6], 50.).bend, Bend::default());
}

#[test]
fn a_wide_beam_tells_the_path_of_its_strongest_ray() {
    let mut map = room(&[[1.6, 2.2, 1.95, 2.35]], &pane(2., 0.5, 2.5), false);
    map.sensor.beam = Some(Beam {
        wavelength: 800.,
        divergence: 0.004,
        merge: 0.2,
    });
    let ray = beam(&map, [1.8, 0.3], 80.);
    assert_eq!(ray.bend.turns, 1);
    assert!((ray.bend.places[1][1] - 2.2).abs() < 1e-6, "{:?}", ray.bend);
}

#[test]
fn a_robot_cannot_start_in_a_pane() {
    let model = &crate::description::s50().model;
    for mesh in [false, true] {
        let map = room(&[], &pane(2., 0.5, 2.5), mesh);
        assert!(
            !map.can_place_for([1.85, 1.5, 0.], 0.17, model),
            "mesh {mesh}"
        );
        assert!(
            map.can_place_for([1.8, 1.5, 0.], 0.17, model),
            "mesh {mesh}"
        );
    }
    // A pane above the body is passed under.
    let high = r#"<glass x="2" y=".5" x2="2" y2="2.5" bottom=".3" height=".5" width=".01"/>"#;
    assert!(room(&[], high, false).can_place_for([2., 1.5, 0.], 0.17, model));
}

#[test]
fn the_reflectance_of_two_faces_rises_from_eight_percent() {
    assert!((1.52..1.53).contains(&index(589.)) && (1.51..1.52).contains(&index(800.)));
    let n = index(800.);
    let face = ((n - 1.) / (n + 1.)).powi(2);
    close(reflectance(1., 800.), 2. * face / (1. + face));
    assert!((0.07..0.09).contains(&reflectance(1., 800.)));
    assert!(reflectance(70f64.to_radians().cos(), 800.) > 0.25);
    close(reflectance(0., 800.), 1.);
}

#[test]
fn two_panes_one_behind_the_other_still_let_a_wall_two_metres_off_be_seen() {
    // A shower's fixed pane and its open door, 8 mm thick, 15 mm apart, as
    // measured on a real K10+: at 5 to 45 degrees most rays reach the wall.
    let panes = |x: f64| {
        format!(r#"<glass x="{x}" y=".3" x2="{x}" y2="2.7" bottom="0" height=".5" width=".008"/>"#)
    };
    let map = room(&[], &(panes(2.0) + &panes(2.015)), false);
    for degrees in [10., 15., 20.] {
        close(
            beam(&map, [1., 1.2], degrees).distance,
            1.95 / f64::to_radians(degrees).cos(),
        );
    }
}

#[test]
fn a_pane_takes_up_light_by_its_extinction_and_the_way_through_it() {
    let seen = |extinction: &str, width: f64| {
        let pane = format!(
            r#"<glass x="1.5" y=".5" x2="1.5" y2="2.5" bottom="0" height=".5" width="{width}"{extinction}/>"#
        );
        beam(&room(&[], &pane, false), [1., 1.2], 30.).distance > 0.
    };
    // The wall behind is 2.25 m along the beam. Clean glass, then glass that
    // takes up light, thin and thick.
    assert!(seen(r#" extinction="0""#, 0.1));
    assert!(!seen(r#" extinction="300""#, 0.008));
    assert!(seen(r#" extinction="60""#, 0.008));
    assert!(!seen(r#" extinction="60""#, 0.03));
}
