// SPDX-License-Identifier: Apache-2.0
use super::placement::body_band;
use super::*;
use std::f64::consts::FRAC_PI_2;
use sweepersim_error::Error;

fn scene() -> Lidar {
    Lidar::new(5, 3, 1.0, "#####.ABJ#..?..", [0.5, 1.5, 0.0], 91, [0.0; 3]).unwrap()
}

fn near(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-10, "{a} vs {b}");
}

/// A robot standing still at a world pose.
fn still(pose: [f64; 3]) -> impl Fn(u64) -> Placement {
    move |_| Placement::level(pose, 0.031)
}

fn enclosed(robot: &crate::description::Robot, yaw: f64) -> Lidar {
    Lidar::new(
        5,
        5,
        1.,
        "######...##...##...######",
        [2.5, 2.5, yaw],
        0,
        [0.; 3],
    )
    .unwrap()
    .with_sensor(robot.scanner())
    .with_ground_for(&GroundSpec::default(), robot)
    .unwrap()
}

#[test]
fn cap_shadows_keep_every_sample_in_body_coordinates() {
    for (name, expected) in [("roborock_s50", [98..=105, 222..=230, 349..=356])] {
        let robot = crate::description::resolve_value(name).unwrap().robot;
        let sensor = robot.scanner();
        let blocked: Vec<_> = expected.into_iter().flatten().collect();
        for yaw in [0., 0.48, std::f64::consts::PI] {
            let mut scan = enclosed(&robot, yaw);
            scan.advance(sensor.due(2 * sensor.bins), |tick| {
                Placement::level([0., 0., tick as f64 / 5e6], sensor.forward)
            });
            let (_, rows) = scan.take_delta();
            assert_eq!(rows.len(), 2 * sensor.bins as usize);
            for (i, row) in rows.iter().enumerate() {
                assert_eq!(
                    (row.tick, row.bin),
                    (sensor.due(i as u64 + 1), i as u64 % sensor.bins)
                );
            }
            for turn in rows.chunks(sensor.bins as usize) {
                let tx: Vec<_> = turn
                    .iter()
                    .filter(|row| scan.blocked(row.bin))
                    .map(|row| row.bin)
                    .collect();
                assert_eq!(tx, blocked, "{name} yaw={yaw}");
                let misses = turn.iter().filter(|row| row.distance == 0.).count();
                assert_eq!(misses, 25);
                assert!(turn.iter().all(|row| row.blocked == (row.distance == 0.)));
                for row in turn.iter().filter(|row| row.distance == 0.) {
                    assert_eq!(row.origin, row.end);
                }
            }
        }
    }
}

#[test]
fn faces_segments_and_unknown_on_a_bottom_up_grid() {
    let map = scene();
    let p = [2.25, 1.5];
    assert_eq!(map.cast(p, [1.0, 0.0]), (1.75, true));
    assert_eq!(map.cast(p, [0.0, -1.0]), (0.5, true));
    assert_eq!(map.cast(p, [0.0, 1.0]), (0.5, false));
    assert_eq!(map.cast(p, [-1.0, 0.0]), (2.25, false));
    let ray = map.ray(91, 90, [2.25, 1.5, DEFAULT_PHASE]);
    near(ray.end[1], 1.0);
    near(ray.distance, ray.origin[1] - 1.0);
    let miss = map.ray(91, 270, [2.25, 1.5, DEFAULT_PHASE]);
    near(miss.end[1], 2.0);
    assert_eq!(miss.distance, 0.0);
}

#[test]
fn diagonal_corner_and_maximum_range() {
    let map = Lidar::new(3, 3, 1.0, ".#.#....#", [0.0; 3], 0, [0.0; 3]).unwrap();
    let (s, c) = (TAU / 8.0).sin_cos();
    let (d, hit) = map.cast([0.5; 2], [c, s]);
    assert!(hit);
    near(d, 1.5 * 2.0_f64.sqrt());
    let far = Lidar::new(9, 1, 1.0, ".......#.", [0.0; 3], 0, [0.0; 3]).unwrap();
    assert_eq!(far.cast([1.0, 0.5], [1.0, 0.0]), (6.0, true));
    let ray = far.ray(0, 0, [0.5, 0.5, DEFAULT_PHASE]);
    near(ray.end[0] - ray.origin[0], 6.0);
    assert_eq!(ray.distance, 0.0);
}

#[test]
fn preview_is_frozen_and_absent_after_clear() {
    let mut map = scene();
    assert_eq!((map.total, map.delta.len()), (0, 0));
    let preview = map.preview_rays();
    assert_eq!(preview.len(), 360);
    assert!(preview.iter().all(|ray| ray.tick == 91));
    map.clear_delta();
    map.advance(91, still([0.0; 3]));
    assert_eq!(map.total, 0);
    assert!(map.delta.is_empty());
    assert!(map.preview_rays().is_empty());
}

#[test]
fn one_second_in_physics_steps_has_exactly_five_rotations() {
    let mut map = scene();
    let mut measured = 0;
    for i in 1..=4000 {
        map.clear_delta();
        map.advance(91 + i * 18_000, still([0.0; 3]));
        for ray in &map.delta {
            assert_eq!(ray.bin, measured % 360);
            measured += 1;
            assert_eq!(ray.tick, 91 + measured * 40_000);
        }
    }
    assert_eq!((map.total, measured), (1800, 1800));
}

#[test]
fn each_ray_starts_where_the_body_puts_the_scanner_at_its_deadline() {
    let start = [2.0, 1.0, FRAC_PI_2];
    let mut map = Lidar::new(5, 5, 1.0, &".".repeat(25), start, 7, [0.0; 3]).unwrap();
    // The robot moves from [0, 0, 0] at tick 7 to [1, 0.5, pi/2] at
    // tick 80,007 in the world, as a physics span interpolates it.
    let moving = |t: u64| {
        let f = (t - 7) as f64 / 80_000.0;
        Placement::level([f, 0.5 * f, FRAC_PI_2 * f], 0.031)
    };
    map.advance(80_007, moving);
    assert_eq!(map.delta.len(), 2);
    let [x, y, _] = map.delta[0].origin;
    let shift = 0.031 / 2.0_f64.sqrt();
    near(x, 1.75 - shift);
    near(y, 1.5 + shift);
    near(map.delta[1].origin[0], 1.5 - 0.031);
    near(map.delta[1].origin[1], 2.0);
    near(map.pose[2], TAU / 2.0);
    map.clear_delta();
    map.advance(80_007, moving);
    assert!(map.delta.is_empty());
    // A tilted body moves the turntable off the level offset; the rays
    // follow the turntable and the pose stays the axle's.
    let tilted = |_| Placement {
        axle: [1.0, 0.5, FRAC_PI_2],
        scanner: [1.002, 0.533, FRAC_PI_2],
        ..Placement::default()
    };
    map.advance(120_007, tilted);
    assert_eq!(map.delta[0].bin, 2);
    near(map.delta[0].origin[0], 2.0 - 0.533);
    near(map.delta[0].origin[1], 1.0 + 1.002);
    assert_eq!(map.pose, map_pose(start, [1.0, 0.5, FRAC_PI_2]));
}

/// An open 20 m square whose edge is unknown space.
fn open() -> Lidar {
    Lidar::new(20, 20, 1.0, &".".repeat(400), [0.0; 3], 0, [0.0; 3]).unwrap()
}

fn turning(rpm: f64) -> Table {
    Table {
        driven: true,
        rpm,
        start: None,
    }
}

/// A robot moving along a curve, as a physics span would give it.
fn driving(t: u64) -> Placement {
    let f = t as f64 / 72e6;
    Placement::level([5.0 + 0.3 * f, 5.0 + 0.1 * f, 0.5 * f], 0.031)
}

#[test]
fn a_table_at_nominal_speed_is_the_nominal_sweep() {
    let mut free = open();
    let mut tied = open();
    tied.set_table(turning(300.0));
    for i in 1..=1500 {
        free.advance(i * 18_000, driving);
        tied.advance(i * 18_000, driving);
        assert_eq!(free.delta, tied.delta, "step {i}");
        assert_eq!(free.total, tied.total);
    }
    assert_eq!(tied.total, 1500 * 18_000 / 40_000);
    // The same from a scene whose epoch is not zero, and when the table
    // is announced after the sweep has begun.
    let mut free = scene();
    let mut late = scene();
    free.advance(1_000_000, still([0.0; 3]));
    late.advance(1_000_000, still([0.0; 3]));
    late.set_table(turning(300.0));
    free.advance(3_000_000, still([0.0; 3]));
    late.advance(3_000_000, still([0.0; 3]));
    assert_eq!(free.delta, late.delta);
}

#[test]
fn the_sample_rate_follows_the_table() {
    let ticks = |rpm: f64, span: u64| {
        let mut map = open();
        map.set_table(turning(rpm));
        map.advance(span, driving);
        map.delta
            .iter()
            .map(|r| (r.tick, r.bin))
            .collect::<Vec<_>>()
    };
    let slow = ticks(150.0, 72_000_000);
    assert_eq!(slow.len(), 900);
    assert!(slow
        .iter()
        .enumerate()
        .all(|(i, &(t, b))| t == (i as u64 + 1) * 80_000 && b == i as u64 % 360));
    let fast = ticks(600.0, 72_000_000);
    assert_eq!(fast.len(), 3600);
    assert!(fast
        .iter()
        .enumerate()
        .all(|(i, &(t, b))| t == (i as u64 + 1) * 20_000 && b == i as u64 % 360));
    // A speed that is no divisor of the clock still gives whole bins and
    // ascending ticks.
    let odd = ticks(217.3, 72_000_000);
    assert_eq!(odd.len(), 217 * 6 + 1);
    assert!(odd
        .windows(2)
        .all(|w| w[0].0 < w[1].0 && w[1].1 == (w[0].1 + 1) % 360));
}

#[test]
fn a_table_that_does_not_turn_takes_no_samples() {
    for driven in [false, true] {
        let mut map = open();
        map.set_table(Table {
            driven,
            rpm: 0.0,
            start: None,
        });
        map.advance(10_000_000, driving);
        assert!(map.delta.is_empty() && map.total == 0);
    }
    // Driven or not, a table that still coasts keeps sampling.
    let mut map = open();
    map.set_table(Table {
        driven: false,
        rpm: 300.0,
        start: None,
    });
    map.advance(400_000, driving);
    assert_eq!(map.total, 10);
    // The angle is kept across a stop: 1.5 bins turned, 0.5 left.
    let mut map = open();
    map.set_table(turning(300.0));
    map.advance(60_000, driving);
    assert_eq!(map.total, 1);
    map.set_table(turning(0.0));
    map.advance(1_000_000, driving);
    assert_eq!(map.total, 1);
    map.set_table(turning(300.0));
    map.advance(1_020_000, driving);
    assert_eq!((map.total, map.delta.last().unwrap().tick), (2, 1_020_000));
    // A table announced after a stopped sweep starts from its angle.
    let mut map = open();
    map.advance(60_000, driving);
    map.set_table(turning(300.0));
    map.advance(100_000, driving);
    assert_eq!(
        map.delta.iter().map(|r| r.tick).collect::<Vec<_>>(),
        [40_000, 80_000]
    );
}

#[test]
fn rays_depend_only_on_the_sequence_of_inputs() {
    let run = |chunks: &[(u64, f64)]| {
        let mut map = open();
        for &(now, rpm) in chunks {
            map.set_table(turning(rpm));
            map.advance(now, driving);
        }
        map.delta
    };
    let script = [
        (900_001, 120.0),
        (1_700_003, 317.5),
        (4_000_000, 0.0),
        (4_900_000, 280.0),
    ];
    assert_eq!(run(&script), run(&script));
    // Cutting an interval in two at constant speed moves no sample by
    // more than the tick it is rounded to.
    let one = run(&[(5_000_001, 217.3)]);
    let two = run(&[(1_234_567, 217.3), (5_000_001, 217.3)]);
    assert_eq!(one.len(), two.len());
    for (a, b) in one.iter().zip(&two) {
        assert_eq!(a.bin, b.bin);
        assert!(a.tick.abs_diff(b.tick) <= 1);
    }
}

/// Where the head has turned to by `bin`, from the axis, as a bearing.
fn bearing(map: &Lidar, bin: u64, centre: [f64; 2]) -> f64 {
    let ray = map.ray(0, bin, [centre[0], centre[1], DEFAULT_PHASE]);
    let from_axis = [ray.end[0] - centre[0], ray.end[1] - centre[1]];
    from_axis[1].atan2(from_axis[0])
}

fn lensless() -> Sensor {
    Sensor {
        range_min: 0.0,
        lens: [0.0; 2],
        sector_time: 0.0,
        ..Sensor::REFERENCE
    }
}

#[test]
fn a_zero_offset_reproduces_the_plain_ray_bit_for_bit() {
    let map = scene().with_sensor(lensless());
    for bin in [0, 1, 17, 90, 123, 270, 359] {
        for pose in [[2.25, 1.5, DEFAULT_PHASE], [2.2, 1.45, 0.3 - TAU]] {
            let (dy, dx) = (pose[2] - DEFAULT_PHASE - TAU * bin as f64 / 360.0).sin_cos();
            let (extent, hit) = map.cast([pose[0], pose[1]], [dx, dy]);
            let plain = Ray {
                blocked: false,
                tick: 5,
                bin,
                origin: [pose[0], pose[1], 0.0],
                end: [pose[0] + dx * extent, pose[1] + dy * extent, 0.0],
                distance: if hit { extent } else { 0.0 },
                bend: Default::default(),
            };
            assert_eq!(map.ray(5, bin, pose), plain);
        }
    }
    // A model that says nothing about its lens has none.
    assert_eq!(Sensor::REFERENCE.lens, [0.0; 2]);
    assert_eq!(Sensor::REFERENCE.sector_time, 0.0);
}

#[test]
fn the_s50_lens_shifts_the_bearing_as_the_geometry_predicts() {
    let s50 = crate::description::s50().scanner();
    let [radius, tilt] = s50.lens;
    assert_eq!((radius, tilt.to_degrees()), (0.020, 7.0));
    // Bin 0 looks along +x. The lens is `radius` from the axis, 7 degrees
    // off straight behind, to the clockwise (-y) side: at x = -r cos a,
    // y = -r sin a. Its beam runs along +x at that height, so a wall at
    // x = X is hit at y = -r sin a and measured from the lens.
    let (lens_x, lens_y) = (-radius * tilt.cos(), -radius * tilt.sin());
    let mut found = Vec::new();
    for measured in [0.15, 1.0, 5.0] {
        // A wall whose face stands `measured` from the lens.
        let wall = measured + lens_x;
        let face = 15.0;
        let axis = [face - wall, 10.5];
        let mut cells = vec![b'.'; 400];
        for row in 0..20 {
            cells[row * 20 + 15] = b'#';
        }
        let mut map = Lidar::new(
            20,
            20,
            1.0,
            std::str::from_utf8(&cells).unwrap(),
            [0.0; 3],
            0,
            [0.0; 3],
        )
        .unwrap()
        .with_sensor(Sensor {
            range_min: 0.0,
            sector_time: 0.0,
            ..s50
        });
        map.place(Placement::level([0.0; 3], 0.0));
        let ray = map.ray(0, 0, [axis[0], axis[1], DEFAULT_PHASE]);
        near(ray.origin[0], axis[0] + lens_x);
        near(ray.origin[1], axis[1] + lens_y);
        near(ray.distance, measured);
        near(ray.end[0], face);
        // The bearing from the axis: the hit is `wall` ahead and
        // r sin a to the clockwise side.
        let seen = bearing(&map, 0, axis);
        near(seen, (lens_y / wall).atan());
        found.push((measured, seen.to_degrees()));
    }
    // 1.07 degrees at 0.15 m, fading with range.
    assert!((found[0].1 + 1.07).abs() < 0.05, "{found:?}");
    assert!((found[1].1 + 0.1385).abs() < 0.01, "{found:?}");
    assert!(found[2].1 < 0.0 && found[2].1 > -0.03, "{found:?}");
    // Taking the same range from the axis would give 0.93 degrees at
    // 0.15 m.
    assert!(((lens_y / 0.15).atan().to_degrees() + 0.93).abs() < 0.01);
}

#[test]
fn a_ray_ends_on_the_first_occupied_face_from_the_lens() {
    // Two walls one cell apart, the second a full cell thick.
    let mut cells = vec![b'.'; 100];
    for row in 0..10 {
        cells[row * 10 + 6] = b'#';
        cells[row * 10 + 8] = b'#';
    }
    let s50 = crate::description::s50().scanner();
    let map = Lidar::new(
        10,
        10,
        1.0,
        std::str::from_utf8(&cells).unwrap(),
        [0.0; 3],
        0,
        [0.0; 3],
    )
    .unwrap()
    .with_sensor(s50);
    for bin in 0..360 {
        let ray = map.ray(0, bin, [2.3, 5.1, DEFAULT_PHASE]);
        let dir = [ray.end[0] - ray.origin[0], ray.end[1] - ray.origin[1]];
        if ray.distance == 0.0 {
            continue;
        }
        near(dir[0].hypot(dir[1]), ray.distance);
        // Only the first wall it meets is lit; the end is on its face
        // (the near side, or the edge of the gap when it runs along).
        assert!(ray.end[0] <= 7.0 + 1e-9 || ray.end[0] >= 8.0 - 1e-9);
        if ray.end[0] > 5.0 {
            assert!(
                (ray.end[0] - 6.0).abs() < 1e-9
                    || (ray.end[0] - 8.0).abs() < 1e-9 && ray.origin[0] > 7.0,
                "bin {bin} ends at {:?}",
                ray.end
            );
        }
    }
}

#[test]
fn no_ray_starts_inside_a_wall_when_the_robot_touches_it() {
    let s50 = crate::description::s50().scanner();
    // A wall on the east side of x = 5, solid in every row.
    let mut cells = vec![b'.'; 100];
    for row in 0..10 {
        cells[row * 10 + 5] = b'#';
    }
    let map = Lidar::new(
        10,
        10,
        1.0,
        std::str::from_utf8(&cells).unwrap(),
        [0.0; 3],
        0,
        [0.0; 3],
    )
    .unwrap()
    .with_sensor(s50);
    for degrees in (0..360).step_by(5) {
        let yaw = f64::from(degrees).to_radians();
        // The shell touches the wall at its face, to a nanometre.
        let pose = [5.0 - 0.1765 - 1e-9, 4.5, yaw];
        assert!(map.can_place(pose, 0.1765));
        let at = Placement::level(pose, s50.forward);
        for bin in 0..360 {
            let ray = map.ray(0, bin, at.scanner);
            assert!(
                ray.origin[0] < 5.0,
                "yaw {degrees} bin {bin} starts at {:?}",
                ray.origin
            );
        }
    }
}

#[test]
fn sector_timing_turns_the_beam_by_the_vendor_correction() {
    let nominal = |bin: u64| {
        let map = scene().with_sensor(lensless());
        bearing(&map, bin, [2.5, 1.5])
    };
    let timed = |bin: u64, rpm: Option<f64>| {
        let mut map = scene().with_sensor(Sensor {
            sector_time: 512e-6,
            ..lensless()
        });
        if let Some(rpm) = rpm {
            map.set_table(turning(rpm));
        }
        bearing(&map, bin, [2.5, 1.5])
    };
    // (bin, steps into its sector): sectors of 12 from bin 30, of 18
    // from bin 354 across the wrap.
    for (bin, steps) in [
        (30, 0),
        (41, 11),
        (42, 0),
        (353, 11),
        (354, 0),
        (359, 5),
        (0, 6),
        (11, 17),
        (12, 0),
        (29, 17),
    ] {
        let shift = timed(bin, None) - nominal(bin);
        let wrapped = (shift + TAU / 2.0).rem_euclid(TAU) - TAU / 2.0;
        // One degree a step less what the head turns in 512 us at 300 rpm.
        let want = f64::from(steps) * (1.0_f64 - 1800.0 * 512e-6).to_radians();
        assert!(
            (wrapped - want).abs() < 1e-9,
            "bin {bin}: {wrapped} vs {want}"
        );
    }
    // The largest correction is 1.33 degrees.
    assert!((17.0 * (1.0 - 1800.0 * 512e-6) - 1.33_f64).abs() < 0.01);
    // It follows the speed the head has: at 150 rpm it turns half as far.
    let slow = timed(11, Some(150.0)) - nominal(11);
    assert!((slow - 17.0 * (1.0_f64 - 900.0 * 512e-6).to_radians()).abs() < 1e-9);
}

#[test]
fn footprint_checks_exact_cell_corners_and_uses_the_world_transform() {
    let mut map = scene();
    assert!(map.can_place([0.0; 3], 0.5));
    assert!(!map.can_place([0.0; 3], 0.501));
    // At map (1.875, 1.875), only the cell corner at (2,2) is nearby.
    assert!(map.can_place([1.375, 0.375, 0.0], 0.1765));
    assert!(!map.can_place([1.38, 0.38, 0.0], 0.1765));
    map.start[2] = FRAC_PI_2;
    assert!(map.can_place([0.0, -2.0, 0.0], 0.1765));
    assert!(!map.can_place([0.0, -3.4, 0.0], 0.1765));
}

const TEST_BINS: [u64; 9] = [0, 1, 29, 30, 41, 42, 353, 354, 359];

fn spins() -> [f64; 3] {
    [300.0 * TAU / 60.0, 150.0 * TAU / 60.0, 0.0]
}

fn with_sector(lens: [f64; 2]) -> Sensor {
    Sensor {
        lens,
        sector_time: 0.0007,
        ..Sensor::REFERENCE
    }
}

#[test]
fn beam_angle_is_the_closed_form() {
    let sensor = with_sector([0.0; 2]);
    for spin in spins() {
        for bin in TEST_BINS {
            let step = TAU / 360.0 - spin * 0.0007;
            let expected = 0.0 - DEFAULT_PHASE - TAU * bin as f64 / 360.0
                + sensor.sector_step(bin) as f64 * step;
            assert_eq!(
                sensor.beam_angle(bin, spin),
                expected,
                "bin {bin} spin {spin}"
            );
            assert!(sensor.beam_angle(bin, spin) < 0.0);
        }
    }
    // Sectors of 12 from 30 to 353, of 18 across the wrap.
    assert_eq!(
        TEST_BINS.map(|b| sensor.sector_step(b)),
        [6, 7, 17, 0, 11, 0, 11, 0, 5]
    );
}

#[test]
fn without_sector_time_the_angle_is_the_plain_bin_step() {
    let sensor = Sensor {
        sector_time: 0.0,
        ..with_sector([0.02, 0.12])
    };
    for spin in spins() {
        for bin in TEST_BINS {
            assert_eq!(
                sensor.beam_angle(bin, spin),
                -DEFAULT_PHASE - TAU * bin as f64 / 360.0
            );
        }
    }
}

#[test]
fn the_lens_offset_has_the_radius_and_tilt() {
    let sensor = with_sector([0.020, 7.0_f64.to_radians()]);
    for angle in [-6.0, -2.5, 0.0, 0.3, 1.7, 4.0] {
        let off = sensor.lens_offset(angle);
        let (dy, dx) = angle.sin_cos();
        near(off[0].hypot(off[1]), 0.020);
        // The angle to the reversed beam is the tilt, towards the
        // side the head turns to: the cross product of reversed beam
        // and offset is sin(tilt) * radius.
        near(
            (-dx * off[0] - dy * off[1]) / 0.020,
            7.0_f64.to_radians().cos(),
        );
        near(
            (-dx * off[1] + dy * off[0]) / 0.020,
            7.0_f64.to_radians().sin(),
        );
    }
    assert_eq!(with_sector([0.0, 0.5]).lens_offset(1.0), [0.0, 0.0]);
}

/// A consumer building a world-frame ray from an axis pose gets
/// `Lidar`'s own ray exactly with `beam_angle_at` and `lens_offset`;
/// `yaw + beam_angle` instead differs by rounding (up to a few 1e-15 rad).
#[test]
fn a_lidar_ray_is_what_the_public_geometry_gives() {
    let s50 = crate::description::s50().scanner();
    let sensor = Sensor {
        range_min: 0.0,
        ..s50
    };
    let map = scene().with_sensor(sensor);
    let mut naive_worst = 0.0_f64;
    for rpm in [300.0, 150.0] {
        let mut map = map.clone();
        map.set_table(Table {
            driven: true,
            rpm,
            start: None,
        });
        let spin = rpm * TAU / 60.0;
        for pose in [[2.25, 1.5, 0.37], [2.2, 1.45, 0.3 - TAU], [1.1, 1.9, 2.9]] {
            for bin in TEST_BINS {
                let ray = map.ray(0, bin, pose);
                let angle = sensor.beam_angle_at(pose[2], bin, spin);
                let off = sensor.lens_offset(angle);
                let (dy, dx) = angle.sin_cos();
                let origin = [pose[0] + off[0], pose[1] + off[1]];
                assert_eq!(ray.origin, [origin[0], origin[1], 0.0], "bin {bin}");
                let (extent, hit) = map.cast(origin, [dx, dy]);
                assert_eq!(
                    ray.end,
                    [origin[0] + dx * extent, origin[1] + dy * extent, 0.0]
                );
                assert_eq!(hit && extent >= sensor.range_min, ray.distance != 0.0);
                let naive = pose[2] + sensor.beam_angle(bin, spin);
                naive_worst = naive_worst.max((naive - angle).abs());
            }
        }
    }
    // The naive formula is off by rounding of the angle, a few ulps of
    // its magnitude (up to about 2e-15 here).
    assert!(naive_worst < 1e-14, "{naive_worst}");
}

/// A 5 m square map, a wall in the grid and in the mesh from x = 4 m,
/// the world origin at map (1, 2.5) heading +X.
fn walled(mesh: bool) -> Lidar {
    use crate::scene::mesh::{tests::patch, MeshScene};
    let grid: String = (0..20)
        .flat_map(|_| (0..20).map(|i| if i >= 16 { '#' } else { '.' }))
        .collect();
    let map = Lidar::new(20, 20, 0.25, &grid, [1.0, 2.5, 0.0], 0, [0.0; 3]).unwrap();
    let s50 = crate::description::s50().scanner();
    let map = map.with_sensor(Sensor {
        range_min: 0.0,
        ..s50
    });
    if !mesh {
        return map;
    }
    let floor = patch(&crate::scene::mesh::tests::square(5., 0.));
    let wall = patch(&[
        [4., 0., 0., 4., 5., 0., 4., 5., 1.],
        [4., 0., 0., 4., 5., 1., 4., 0., 1.],
    ]);
    let ground = Ground {
        mesh: Some(Arc::new(MeshScene::new(floor, Some(wall), None))),
        relief: None,
        regions: Vec::new(),
        glass: Vec::new(),
        finishes: Vec::new(),
    };
    map.attach_ground(Some(Arc::new(ground))).unwrap()
}

#[test]
fn beacon_can_be_occluded_only_between_two_physics_boundaries() {
    use rapier3d_f64::prelude::{Pose, Vector};
    let mut scan = walled(false);
    // A triangle moving across a horizontal beam at map y=2.5.
    let mut skin = crate::physics::soft::Skin {
        kind: 1,
        pose: Pose::translation(2., 2.2, 0.05),
        vertices: Arc::new(vec![
            Vector::new(0., -0.10, -0.04),
            Vector::new(0., 0.10, -0.04),
            Vector::new(0., 0., 0.04),
        ]),
        faces: Arc::new(vec![[0, 1, 2]]),
        half: Vector::new(0.01, 0.10, 0.04),
    };
    let start = 3 * crate::physics::SPAN;
    scan.skins.push(skin.clone());
    scan.begin_skin_span(Some(start));
    skin.pose.translation.y = 2.8;
    scan.skins.push(skin);
    let clear = |dt| scan.ir_clear(start + dt, [0., 0., 0.05], [2., 0., 0.05]);
    assert!(clear(0));
    assert!(!clear(crate::physics::SPAN / 2));
    assert!(clear(crate::physics::SPAN));
}

#[test]
fn dock_ir_stops_at_grid_and_mesh_walls_independently_of_the_scanner() {
    for mesh in [false, true] {
        let mut scan = walled(mesh);
        scan.sensor.range = 0.2;
        let eye = [0., 0., 0.05];
        assert!(scan.ir_clear(0, eye, [2.9, 0., 0.04]));
        assert!(!scan.ir_clear(0, eye, [3.1, 0., 0.04]));
        assert_eq!(scan.ir_clear(0, [0., 0., 1.1], [3.1, 0., 1.1]), mesh);
    }
}

#[test]
fn a_level_body_casts_the_grid_rays_beam_into_the_mesh() {
    let grid = walled(false);
    let mesh = walled(true);
    let at = Placement {
        axle: [0.0; 3],
        scanner: [0.031, 0.0, 0.0],
        scanner_z: 0.088,
        tilt: [0.0; 2],
    };
    let scanner = map_pose([1.0, 2.5, 0.0], at.scanner);
    let mut walls = 0;
    for bin in 0..360 {
        let a = grid.ray(7, bin, scanner);
        let b = mesh.ray_3d(7, bin, scanner, &at);
        assert_eq!(
            (a.tick, a.bin, [a.origin[0], a.origin[1], 0.088]),
            (b.tick, b.bin, b.origin),
            "bin {bin}"
        );
        // The same plan direction, bit for bit.
        let (dy, dx) = mesh
            .sensor
            .beam_angle_at(scanner[2], bin, mesh.spin())
            .sin_cos();
        let extent = if b.distance == 0.0 {
            mesh.sensor.range
        } else {
            b.distance
        };
        assert_eq!(
            b.end,
            [b.origin[0] + dx * extent, b.origin[1] + dy * extent, 0.088],
            "bin {bin}"
        );
        let t = (4.0 - b.origin[0]) / dx;
        if dx > 0.2 && t <= mesh.sensor.range && (0.0..=5.0).contains(&(b.origin[1] + dy * t)) {
            // Both see the wall at x = 4 m; the level beam never meets
            // the floor.
            walls += 1;
            near(b.distance, (4.0 - b.origin[0]) / dx);
            assert!(
                (a.distance - b.distance).abs() < 1e-9,
                "bin {bin}: {} vs {}",
                a.distance,
                b.distance
            );
        } else if dx < -0.2 {
            // Open to the west in the mesh: no return within range.
            assert_eq!(b.distance, 0.0);
            near(b.end[0], b.origin[0] + dx * mesh.sensor.range);
        }
    }
    assert!(walls > 60, "{walls}");
}

#[test]
fn a_tilted_body_carries_lens_and_beam_with_it() {
    let mesh = walled(true);
    let (roll, pitch) = (2.0_f64.to_radians(), 3.0_f64.to_radians());
    let at = Placement {
        axle: [0.0; 3],
        scanner: [0.031, 0.0, 0.0],
        scanner_z: 0.088,
        tilt: [roll, pitch],
    };
    let scanner = map_pose([1.0, 2.5, 0.0], at.scanner);
    // Rz(yaw) Ry(pitch) Rx(roll), as a matrix.
    let yaw = scanner[2];
    let (sy, cy) = yaw.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sr, cr) = roll.sin_cos();
    let r = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ];
    let body = |v: [f64; 2]| -> [f64; 3] {
        // Into the body frame by -yaw, then out through the full attitude.
        let b = [cy * v[0] + sy * v[1], -sy * v[0] + cy * v[1], 0.0];
        std::array::from_fn(|i| r[i][0] * b[0] + r[i][1] * b[1] + r[i][2] * b[2])
    };
    let mut floor_hits = 0;
    for bin in 0..360 {
        let ray = mesh.ray_3d(0, bin, scanner, &at);
        let angle = mesh.sensor.beam_angle_at(yaw, bin, mesh.spin());
        let (dy, dx) = angle.sin_cos();
        let lens = body(mesh.sensor.lens_offset(angle));
        let d = body([dx, dy]);
        let o = [scanner[0] + lens[0], scanner[1] + lens[1], 0.088 + lens[2]];
        assert!(
            (ray.origin[0] - o[0]).abs() < 1e-12 && (ray.origin[1] - o[1]).abs() < 1e-12,
            "bin {bin}"
        );
        // The floor is the 5 m square.
        let to_floor = match -o[2] / d[2] {
            t if d[2] < 0.0
                && (0.0..=5.0).contains(&(o[0] + d[0] * t))
                && (0.0..=5.0).contains(&(o[1] + d[1] * t)) =>
            {
                t
            }
            _ => f64::INFINITY,
        };
        // The wall stands from y = 0 to 5 m, 1 m high.
        let to_wall = match (4.0 - o[0]) / d[0] {
            t if d[0] > 0.0
                && (0.0..=5.0).contains(&(o[1] + d[1] * t))
                && (0.0..=1.0).contains(&(o[2] + d[2] * t)) =>
            {
                t
            }
            _ => f64::INFINITY,
        };
        let expected = to_floor.min(to_wall);
        if expected <= mesh.sensor.range {
            assert!(
                (ray.distance - expected).abs() < 1e-9,
                "bin {bin}: {} vs {expected}",
                ray.distance
            );
            near(ray.end[0], o[0] + d[0] * expected);
            floor_hits += usize::from(to_floor < to_wall);
        } else {
            assert_eq!(ray.distance, 0.0, "bin {bin}");
        }
    }
    // Nose down and rolled: some beams reach the floor within range.
    assert!(floor_hits > 0);
}

// Load through the same file path as the bench and native scenes.
fn soft_scene(
    grid: &str,
    body: &str,
    layers: Option<&str>,
    relief: Option<&str>,
) -> Result<Lidar, Error> {
    let dir = std::env::temp_dir().join(format!(
        "soft-scene-{}-{:?}",
        std::process::id(),
        std::thread::current().id()
    ));
    std::fs::create_dir_all(&dir).unwrap();
    let write = |name, text| {
        let path = dir.join(name);
        std::fs::write(&path, text).unwrap();
        path
    };
    let spec = GroundSpec {
        soft: Some(write("objects.xml", format!("<soft>{body}</soft>"))),
        mesh: layers.map(|faces| write("room.mesh", format!("mesh1 3 3 1 {grid}\n{faces}"))),
        surface: relief.map(|strips| {
            write(
                "floor.xml",
                format!(r#"<surface width="3" height="3" cell="1">{strips}</surface>"#),
            )
        }),
        ..Default::default()
    };
    let result = Lidar::new(3, 3, 1., grid, [0.5, 0.5, 0.7], 0, [0.; 3])
        .unwrap()
        .with_ground(&spec);
    std::fs::remove_dir_all(dir).unwrap();
    if let Err(message) = &result {
        assert!(
            message.to_string().contains("objects.xml")
                && message.to_string().contains("upholstery")
                && message.to_string().contains("overlap"),
            "{message}"
        );
    }
    result
}

const PAD: &str = r#"<upholstery center="1.5 1.5 .2" size="1 1 .4"/>"#;

#[test]
fn soft_furniture_checks_grid_walls_unknown_space_and_the_support_plane() {
    for (grid, kind) in [("....#....", "Wall"), ("....?....", "Unknown")] {
        let error = soft_scene(grid, PAD, None, None).err().unwrap();
        assert!(error.to_string().contains(kind), "{error}");
    }
    soft_scene("...#.....", PAD, None, None).unwrap(); // Tangent wall.
    for height in [".19", "-.5"] {
        let below = PAD.replace("1.5 .2", &format!("1.5 {height}"));
        let error = soft_scene(".........", &below, None, None).err().unwrap();
        assert!(error.to_string().contains("grid floor"), "{error}");
    }
}

#[test]
fn soft_furniture_checks_solids_in_rotated_grid_relief() {
    for element in [
        r#"<platform x="1.25" y="1.25" width=".4" height=".4" rise=".1"/>"#,
        r#"<skirting x="1" y="1.5" x2="2" y2="1.5" width=".02" height=".02" friction=".4"/>"#,
        r#"<threshold x="1" y="1.5" x2="2" y2="1.5" width=".04" height=".02" bevel=".01" friction=".4"/>"#,
    ] {
        let error = soft_scene(".........", PAD, None, Some(element))
            .err()
            .unwrap();
        let kind = element[1..].split_whitespace().next().unwrap();
        assert!(error.to_string().contains(kind), "{error}");
    }
}

#[test]
fn soft_furniture_checks_all_three_mesh_layers_and_allows_tangency() {
    let base = "2\n0 0 0 3 0 0 3 3 0\n0 0 0 3 3 0 0 3 0";
    let wall = "1\n1.5 0 0 1.5 3 0 1.5 1.5 1";
    for layers in [
        format!("{base}\n{wall}\n0"),
        format!("{base}\n0\n{wall}"),
        format!("3{}{}\n0\n0", &base[1..], &wall[1..]),
    ] {
        assert!(soft_scene(".........", PAD, Some(&layers), None).is_err());
    }
    // The mesh replaces the occupied grid cell. The floor is flush.
    assert!(soft_scene("....#....", PAD, Some(&format!("{base}\n0\n0")), None).is_ok());
}

#[test]
fn soft_furniture_inside_a_closed_mesh_solid_is_rejected_even_without_crossing_a_face() {
    use rapier3d_f64::prelude::{Cuboid, Vector};
    let (points, faces) = Cuboid::new(Vector::splat(1.)).to_trimesh();
    let triangles: Vec<_> = faces
        .iter()
        .map(|f| {
            f.iter()
                .flat_map(|&i| (points[i as usize] + Vector::new(1.5, 1.5, 0.2)).to_array())
                .map(|x| x.to_string())
                .collect::<Vec<_>>()
                .join(" ")
        })
        .collect();
    let layer = |n: usize| {
        format!(
            "2\n0 0 0 3 0 0 3 3 0\n0 0 0 3 3 0 0 3 0\n{}\n{}\n0 0 0 0 2 0 0 1 1\n0",
            n + 1,
            triangles[..n].join("\n")
        )
    };
    // A separate open triangle shares the layer. The hollow box with
    // a missing face is an open surface, the complete one is solid.
    assert!(soft_scene(".........", PAD, Some(&layer(10)), None).is_ok());
    assert!(soft_scene(".........", PAD, Some(&layer(12)), None).is_err());
}

#[test]
fn placement_in_a_mesh_scene_needs_floor_and_room_for_the_body() {
    use crate::scene::mesh::{tests::patch, MeshScene};
    let floor = patch(&crate::scene::mesh::tests::square(5., 0.));
    // A 2 cm bar across x = 2 m, under the shell's 15 mm clearance plus
    // a few millimetres.
    let bar = patch(&[
        [2., 0., 0.02, 2.02, 0., 0.02, 2.02, 5., 0.02],
        [2., 0., 0.02, 2.02, 5., 0.02, 2., 5., 0.02],
    ]);
    let ground = Ground {
        mesh: Some(Arc::new(MeshScene::new(floor, None, Some(bar)))),
        relief: None,
        regions: Vec::new(),
        glass: Vec::new(),
        finishes: Vec::new(),
    };
    let map = Lidar::new(20, 20, 0.25, &".".repeat(400), [1.0, 2.5, 0.0], 0, [0.0; 3])
        .unwrap()
        .attach_ground(Some(Arc::new(ground)))
        .unwrap();
    let band = body_band(&crate::description::s50().model);
    assert!(
        band[0] > 0.0 && band[0] < 0.02 && band[1] > 0.08,
        "{band:?}"
    );
    assert!(map.can_place([0.0; 3], 0.1765));
    assert!(!map.can_place([0.9, 0.0, 0.0], 0.1765));
    assert!(map.can_place([0.6, 0.0, 0.0], 0.1765));
    // Off the mesh's floor.
    assert!(!map.can_place([-1.5, 0.0, 0.0], 0.1765));
    // The robot must stand on the mesh's floor to attach it.
    let away = Lidar::new(
        20,
        20,
        0.25,
        &".".repeat(400),
        [1.0, 2.5, 0.0],
        0,
        [-1.5, 0.0, 0.0],
    )
    .unwrap();
    let ground = Ground {
        mesh: Some(Arc::new(MeshScene::new(
            patch(&crate::scene::mesh::tests::square(5., 0.)),
            None,
            None,
        ))),
        relief: None,
        regions: Vec::new(),
        glass: Vec::new(),
        finishes: Vec::new(),
    };
    assert!(away
        .attach_ground(Some(Arc::new(ground)))
        .err()
        .unwrap()
        .to_string()
        .contains("no floor under the robot"));
}

#[test]
fn skirting_changes_placement_but_not_the_laser_return() {
    let grid = "...#".repeat(4);
    let start = [1.0, 2.0, std::f64::consts::FRAC_PI_2];
    let scan = Lidar::new(4, 4, 1.0, &grid, start, 0, [0.; 3]).unwrap();
    let ray = scan.cast([1., 2.], [1., 0.]);
    assert_eq!(ray, (2., true));
    assert!(scan.can_place([0., -1.82, 0.], 0.175));
    let xml = r#"<surface width="4" height="4" cell="1">
          <skirting x="2.994" y="1" x2="2.994" y2="3" height=".06" width=".012" friction=".4"/>
        </surface>"#;
    let relief = crate::scene::floor_relief::Surface::parse(xml, 4, 4, 1., &grid, start).unwrap();
    let scan = scan
        .attach_ground(Some(Arc::new(Ground {
            mesh: None,
            relief: Some(Arc::new(relief)),
            regions: Vec::new(),
            glass: Vec::new(),
            finishes: Vec::new(),
        })))
        .unwrap();
    assert_eq!(scan.cast([1., 2.], [1., 0.]), ray);
    assert!(!scan.ir_clear(0, [0., 0., 0.05], [0., -1.995, 0.05]));
    assert!(scan.ir_clear(0, [0., 0., 0.08], [0., -1.995, 0.08]));
    assert!(!scan.can_place([0., -1.82, 0.], 0.175));
    assert!(scan.can_place([0., -1.80, 0.], 0.175));
}

#[test]
fn a_ray_carries_the_height_of_its_lens_and_of_where_it_ends() {
    // A plain grid's beam is level at the lens's height.
    let at = Placement {
        scanner_z: 0.088,
        ..Placement::level([0.0; 3], 0.031)
    };
    let ray = walled(false).sample(0, 0, [1.0, 2.5, DEFAULT_PHASE], &at);
    assert_eq!((ray.origin[2], ray.end[2]), (0.088, 0.088));
    // Nose down by 5 degrees over a mesh, the beam ahead meets the floor.
    let at = Placement {
        tilt: [0.0, 5.0_f64.to_radians()],
        ..at
    };
    // Bin 262 points within half a degree of the heading.
    let ray = walled(true).sample(0, 262, [1.0, 2.5, 0.0], &at);
    assert!(
        ray.origin[2] < 0.092 && ray.origin[2] > 0.084,
        "{:?}",
        ray.origin
    );
    near(ray.end[2], 0.0);
    assert!(ray.distance > 0.9 && ray.distance < 1.1, "{}", ray.distance);
}

/// Twenty turns at rest in a square room, noise as `noise` says.
fn at_rest(noise: RangeNoise, seed: u64) -> Vec<Vec<f64>> {
    let robot = crate::description::s50();
    let sensor = Sensor {
        noise,
        beam: None,
        ..robot.scanner()
    };
    let mut scan = enclosed(robot, 0.0).with_sensor(sensor);
    scan.reseed(seed);
    scan.advance(sensor.due(20 * sensor.bins), still([0.0; 3]));
    let (_, rows) = scan.take_delta();
    rows.chunks(sensor.bins as usize)
        .map(|turn| turn.iter().map(|r| r.distance).collect())
        .collect()
}

fn deviation(values: &[f64]) -> f64 {
    let n = values.len() as f64;
    let mean = values.iter().sum::<f64>() / n;
    (values.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / (n - 1.0)).sqrt()
}

#[test]
fn range_noise_grows_with_distance_and_has_a_ray_and_a_turn_part() {
    // Sizes large enough to measure in twenty turns.
    let noise = RangeNoise {
        ray: [0.0, 0.001],
        turn: [0.0, 0.004],
    };
    let exact = at_rest(RangeNoise::default(), 0);
    assert!(
        exact.windows(2).all(|w| w[0] == w[1]),
        "no noise: every turn the same"
    );
    let noisy = at_rest(noise, 0);
    assert_eq!(noisy, at_rest(noise, 0), "the same seed, the same run");
    assert_ne!(noisy, at_rest(noise, 1));
    // The error over the distance, so that every bin has the same figures.
    let errors: Vec<Vec<f64>> = noisy
        .iter()
        .zip(&exact)
        .map(|(turn, truth)| {
            turn.iter()
                .zip(truth)
                .filter(|(_, t)| **t > 0.0)
                .map(|(d, t)| (d - t) / t)
                .collect()
        })
        .collect();
    let within: f64 = errors.iter().map(|t| deviation(t)).sum::<f64>() / errors.len() as f64;
    assert!((within / 0.001 - 1.0).abs() < 0.1, "{within}");
    let means: Vec<f64> = errors
        .iter()
        .map(|t| t.iter().sum::<f64>() / t.len() as f64)
        .collect();
    let between = deviation(&means);
    assert!((0.0025..0.0060).contains(&between), "{between}");
}

#[test]
fn a_k10_plus_at_rest_reads_a_wall_as_steadily_as_the_real_one() {
    // Measured on a real K10+ standing: neighbouring readings of a turn differ
    // by about 0.9 mm a metre, and a whole turn against the next by a quarter
    // of a millimetre a metre.
    let robot = crate::description::resolve_value("switchbot_k10_plus")
        .unwrap()
        .robot;
    let noise = robot.scanner().noise;
    let exact = at_rest(RangeNoise::default(), 0);
    let errors: Vec<Vec<f64>> = at_rest(noise, 0)
        .iter()
        .zip(&exact)
        .map(|(turn, truth)| {
            turn.iter()
                .zip(truth)
                .filter(|(_, t)| **t > 0.0)
                .map(|(d, t)| (d - t) / t)
                .collect()
        })
        .collect();
    let within: f64 = errors.iter().map(|t| deviation(t)).sum::<f64>() / errors.len() as f64;
    let means: Vec<f64> = errors
        .iter()
        .map(|t| t.iter().sum::<f64>() / t.len() as f64)
        .collect();
    let between = deviation(&means);
    assert!(
        (0.0007..0.0012).contains(&within),
        "within a turn: {within} of the distance"
    );
    assert!(
        between < 0.0005,
        "from turn to turn: {between} of the distance"
    );
}

#[test]
fn a_beam_that_leaves_upwards_rises_with_its_distance() {
    for mesh in [false, true] {
        let mut map = walled(mesh);
        map.sensor.elevation = 0.02;
        let at = Placement {
            scanner_z: 0.08,
            ..Placement::default()
        };
        let ray = map.sample(0, 0, [1.0, 2.5, DEFAULT_PHASE], &at);
        assert!(ray.distance > 2.5, "{mesh}: {}", ray.distance);
        near(ray.end[2] - ray.origin[2], ray.distance * 0.02f64.sin());
        let flat = (ray.end[0] - ray.origin[0]).hypot(ray.end[1] - ray.origin[1]);
        near(flat, ray.distance * 0.02f64.cos());
    }
}

#[test]
fn a_k10_plus_meets_a_water_station_up_close_and_looks_over_it_from_afar() {
    // On a real K10+ the 99 mm water station of another robot is met up to
    // about 0.9 m and passed over beyond, the scanner's plane 83 mm up.
    use crate::scene::mesh::{tests::patch, tests::square, MeshScene};
    let robot = crate::description::resolve_value("switchbot_k10_plus")
        .unwrap()
        .robot;
    let upright = |x: f64, h: f64| {
        [
            [x, 0., 0., x, 5., 0., x, 5., h],
            [x, 0., 0., x, 5., h, x, 0., h],
        ]
    };
    let faces = [upright(3.0, 0.099), upright(4.0, 0.5)].concat();
    let ground = Ground {
        mesh: Some(Arc::new(MeshScene::new(
            patch(&square(5., 0.)),
            Some(patch(&faces)),
            None,
        ))),
        relief: None,
        regions: Vec::new(),
        glass: Vec::new(),
        finishes: Vec::new(),
    };
    let scan = Lidar::new(20, 20, 0.25, &".".repeat(400), [1.0, 2.5, 0.0], 0, [0.0; 3])
        .unwrap()
        .with_sensor(robot.scanner())
        .attach_ground(Some(Arc::new(ground)))
        .unwrap();
    let sensor = robot.scanner();
    let bin = (0..sensor.bins).find(|&b| !scan.blocked(b)).unwrap();
    let yaw = -sensor.beam_angle_at(0.0, bin, sensor.hz * TAU);
    let at = Placement {
        scanner_z: 0.083,
        ..Placement::default()
    };
    // From this far before the station.
    let read = |far: f64| scan.sample(0, bin, [3.0 - far, 2.5, yaw], &at).distance;
    for far in [0.3, 0.6, 0.8] {
        assert!((read(far) - far).abs() < 0.05, "{far} m: {}", read(far));
    }
    for far in [1.1, 1.5, 2.0] {
        assert!(
            (read(far) - far - 1.0).abs() < 0.05,
            "{far} m: {}",
            read(far)
        );
    }
}

#[test]
fn an_angle_zero_error_turns_every_beam_clockwise() {
    let sensor = Sensor::REFERENCE;
    let off = Sensor {
        zero_error: 0.02,
        ..sensor
    };
    let turned = off.beam_angle(17, 30.0) - sensor.beam_angle(17, 30.0);
    assert!((turned + 0.02).abs() < 1e-12, "{turned}");
}

/// The sign of the measured S50's angle zero. Its software counts with the
/// model's zero; straight driving came out 0.7 degrees to the left in that
/// frame. So a wall square ahead must be nearest a little to the left of
/// ahead: the beams leave farther clockwise than the software counts.
#[test]
fn the_measured_s50_sees_a_wall_ahead_a_little_to_the_left() {
    let unit = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../robots/s50/units/first.sdf"
    );
    let resolved = crate::description::resolve_value(unit).unwrap();
    let true_one = resolved.robot.scanner();
    let counted = Sensor {
        zero_error: 0.0,
        ..true_one
    };
    let spin = true_one.hz * TAU;
    // A wall across x = 2 m, seen from the origin: its points where the
    // software puts them, then the normal of the line through them.
    let points: Vec<[f64; 2]> = (0..true_one.bins)
        .filter_map(|bin| {
            let real = true_one.beam_angle_at(0.0, bin, spin);
            (real.cos() > 0.8).then(|| {
                let range = 2.0 / real.cos();
                let told = counted.beam_angle_at(0.0, bin, spin);
                [range * told.cos(), range * told.sin()]
            })
        })
        .collect();
    let n = points.len() as f64;
    let mean: [f64; 2] = std::array::from_fn(|i| points.iter().map(|p| p[i]).sum::<f64>() / n);
    // x against y: the wall runs along y.
    let (mut xy, mut yy) = (0.0, 0.0);
    for p in &points {
        xy += (p[0] - mean[0]) * (p[1] - mean[1]);
        yy += (p[1] - mean[1]).powi(2);
    }
    let normal = (-xy / yy).atan().to_degrees();
    assert!((normal - 0.7).abs() < 0.05, "{normal}");
}
