// SPDX-License-Identifier: Apache-2.0
//! Relief, floor regions and meshes under the robot.

use super::*;

/// A scan of the grid with a relief from `xml`.
fn with_relief(
    scan: lidar::Lidar,
    xml: &str,
    (w, h, cell): (usize, usize, f64),
    grid: &str,
    start: [f64; 3],
) -> lidar::Lidar {
    let relief = Surface::parse(xml, w, h, cell, grid, start).unwrap();
    scan.attach_ground(Some(Arc::new(Ground {
        mesh: None,
        relief: Some(Arc::new(relief)),
        regions: Vec::new(),
        glass: Vec::new(),
        finishes: Vec::new(),
    })))
    .unwrap()
}

#[test]
fn one_way_ramp_joins_a_raised_floor_without_a_second_drop() {
    let grid = room(80, 80);
    let start = [2., 2., 0.];
    let xml = r#"<surface width="80" height="80" cell=".05">
            <platform x="1" y="0" width="2" height="2" rise=".010"/>
            <threshold high="right" x="1" y="2" x2="3" y2="2" width=".045" bevel=".015" height=".010" friction=".28"/>
        </surface>"#;
    let scan = lidar::Lidar::new(80, 80, 0.05, &grid, start, 0, [0.; 3]).unwrap();
    let scan = with_relief(scan, xml, (80, 80, 0.05), &grid, start);
    let mut w = Worker::new();
    w.handle(Request::LoadLidar(Box::new(scan)));
    for (y, level) in [
        (0.03, 0.),
        (0.015, 0.005),
        (0.006, 0.01),
        (-0.021, 0.01),
        (-0.04, 0.01),
    ] {
        let d = w
            .dynamics
            .floor_ray([0., y, 0.05], [0., 0., -1.], 0.1)
            .unwrap();
        assert!((0.05 - d - level).abs() < 1e-7, "y={y} range={d}");
    }
}

#[test]
fn surface_contacts_reach_bosch_words() {
    let run = |elements: &str| {
        let mut r = Rig::new();
        r.w.noise = imu_noise(false, false);
        let grid = "A".repeat(80 * 40);
        let start = [0.5, 1.0, 0.0];
        let scan = lidar::Lidar::new(80, 40, 0.05, &grid, start, 0, [0.; 3]).unwrap();
        let xml = format!(r#"<surface width="80" height="40" cell=".05">{elements}</surface>"#);
        let scan = with_relief(scan, &xml, (80, 40, 0.05), &grid, start);
        r.w.handle(Request::LoadLidar(Box::new(scan)));
        r.run_duty(0.5, [0.; 2]);
        r.run_pi(5., 0.305, 0.);
        let s = r.w.dynamics.state();
        assert!(s.origin[0] > 1.35);
        (r.samples, s.origin[2])
    };
    let (flat, z) = run("");
    let tile =
        r#"<tiles zones="A" x=".3" y="0" dx=".6" dy=".6" depth=".00006" span=".018" stagger="0"/>"#;
    let (tiles, _) = run(tile);
    let (rug, high) = run(
        r#"<rug x="1.3" y=".5" width="1.5" height="1" rise=".007" edge=".025" texture=".0014"/>"#,
    );
    let (_, low) = run(r#"<drain x="2" y="1" drop=".03" polygon=".8 0 3.2 0 3.2 2 .8 2"/>"#);
    assert!(high - z > 0.004 && low - z < -0.024);
    assert_eq!(fingerprint(&tiles), fingerprint(&run(tile).0));
    for series in [&tiles, &rug] {
        assert_eq!(fingerprint(&series[..50]), fingerprint(&flat[..50]));
        let delta = |i: usize| {
            series[120..]
                .iter()
                .zip(&flat[120..])
                .map(|(a, b)| (a.accel[i] - b.accel[i]).abs())
                .fold(0., f64::max)
        };
        println!("peak delta Z {}", delta(2));
        assert!(delta(2) > 0.01);
        assert!(series[120..]
            .iter()
            .zip(&flat[120..])
            .any(|(a, b)| a.raw.1[2] != b.raw.1[2]));
    }
}

/// The rows of a closed angle profile lying across the floor with its
/// edge up, from `y[0]` to `y[1]`, its edge above `x`: two legs `leg`
/// long and `thick` thick at 45°, their ends on the floor. Faces wound
/// outwards.
fn angle_profile(x: f64, y: [f64; 2], leg: f64, thick: f64) -> Vec<[f64; 9]> {
    let s = std::f64::consts::FRAC_1_SQRT_2;
    // The section, its inside on the left going round: outer edge,
    // outer and inner left ends, inner edge, inner and outer right ends.
    let section = [
        (0.0, (leg + thick) * s),
        (-leg * s, thick * s),
        (-(leg - thick) * s, 0.0),
        (0.0, (leg - thick) * s),
        ((leg - thick) * s, 0.0),
        (leg * s, thick * s),
    ];
    let at = |i: usize, y: f64| [x + section[i % 6].0, y, section[i % 6].1];
    let tri = |a: [f64; 3], b: [f64; 3], c: [f64; 3]| {
        [a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]]
    };
    let mut rows = Vec::new();
    for i in 0..6 {
        let (a, b, c, d) = (at(i, y[0]), at(i + 1, y[0]), at(i + 1, y[1]), at(i, y[1]));
        rows.push(tri(a, c, b));
        rows.push(tri(a, d, c));
    }
    for i in 1..5 {
        rows.push(tri(at(0, y[0]), at(i, y[0]), at(i + 1, y[0])));
        rows.push(tri(at(0, y[1]), at(i + 1, y[1]), at(i, y[1])));
    }
    rows
}

/// The robot driven at a commanded 0.305 m/s for 5 s over a flat mesh
/// floor, with an angle profile of 30 mm legs, 3 mm thick (the edge
/// 23.3 mm up), across its path 0.75 m ahead of the axle, or without
/// it. The axle's advance, its advance over the last second, and the
/// share of the last second's steps in which a drive wheel slips.
fn over_the_profile(profile: bool) -> (f64, f64, f64) {
    let mut r = Rig::new();
    r.w.noise = imu_noise(false, false);
    let grid = ".".repeat(60 * 40);
    let start = [0.5, 1.0, 0.0];
    let floor = [
        [0., 0., 0., 3., 0., 0., 3., 2., 0.],
        [0., 0., 0., 3., 2., 0., 0., 2., 0.],
    ];
    let trim = if profile {
        angle_profile(1.25, [0.2, 1.8], 0.030, 0.003)
    } else {
        Vec::new()
    };
    let scan = lidar::Lidar::new(60, 40, 0.05, &grid, start, 0, [0.0; 3]).unwrap();
    r.w.handle(Request::LoadLidar(Box::new(with_mesh(
        scan,
        &floor,
        &[],
        &trim,
    ))));
    r.run_duty(0.5, [0.0; 2]);
    r.run_pi(4.0, 0.305, 0.0);
    let before = r.w.dynamics.state().axle[0];
    let mut slipping = 0;
    for _ in 0..400 {
        r.run_pi(0.0025, 0.305, 0.0);
        let s = r.w.dynamics.state();
        slipping += usize::from(s.wheels[0].slipping || s.wheels[1].slipping);
    }
    let end = r.w.dynamics.state().axle[0];
    (end, end - before, slipping as f64 / 400.0)
}

#[test]
fn an_angle_profile_edge_up_stalls_the_drive_that_bare_floor_lets_pass() {
    let (bare, bare_last, _) = over_the_profile(false);
    let (held, held_last, slip) = over_the_profile(true);
    println!("bare floor: {bare:.4} m, {bare_last:.4} m in the last second");
    println!(
        "profile: {held:.4} m, {held_last:.4} m in the last second, slipping {:.0} %",
        slip * 100.0
    );
    // Without the profile the robot runs on well past where it lies.
    assert!(bare > 0.75 + 0.3, "{bare}");
    // With it, the axle stays short of the edge and stops advancing
    // while the drive is still asked for 0.305 m/s.
    assert!(held < 0.75, "{held}");
    assert!(held_last < 0.01, "{held_last}");
}

#[test]
fn a_mesh_scene_replaces_the_grids_floor_walls_and_stair_edge() {
    // A 4 m room in the grid, and a mesh with a wall 0.6 m ahead of
    // the robot, which the grid does not have, a 25 mm deep pit off its
    // path, and floor where the grid's stair edge cuts it.
    let grid = room(80, 80);
    let start = [1.0, 2.0, 0.0];
    let mut floor = Vec::new();
    for (x0, x1, y0, y1, z) in [
        (0.0, 4.0, 0.0, 2.3, 0.0),
        (0.0, 4.0, 2.6, 4.0, 0.0),
        (0.0, 1.1, 2.3, 2.6, 0.0),
        (1.1, 1.5, 2.3, 2.6, -0.025),
        (1.5, 4.0, 2.3, 2.6, 0.0),
    ] {
        floor.push([x0, y0, z, x1, y0, z, x1, y1, z]);
        floor.push([x0, y0, z, x1, y1, z, x0, y1, z]);
    }
    // The wall's face towards the robot, wound to face it.
    let wall = [
        [1.6, 0.0, 0.0, 1.6, 4.0, 1.0, 1.6, 4.0, 0.0],
        [1.6, 0.0, 0.0, 1.6, 0.0, 1.0, 1.6, 4.0, 1.0],
    ];
    let scan = lidar::Lidar::new(80, 80, 0.05, &grid, start, 0, [0.0; 3])
        .unwrap()
        .with_sensor(description::s50().scanner());
    let mut w = Worker::new();
    w.handle(Request::SetEdge(Some([1.5, 0.5, 1.5, 3.5])));
    w.handle(Request::LoadLidar(Box::new(with_mesh(
        scan,
        &floor,
        &wall,
        &[],
    ))));
    // The floor under the robot is the mesh's, at world z = 0, and the
    // grid's walls and stair edge are gone: the floor rays see the pit.
    assert_eq!(w.walls.len(), 0);
    let down =
        |w: &Worker, x: f64, y: f64| w.dynamics.floor_ray([x, y, 0.05], [0.0, 0.0, -1.0], 0.2);
    assert!((down(&w, 0.0, 0.0).unwrap() - 0.05).abs() < 1e-12);
    assert!((down(&w, 0.3, 0.45).unwrap() - 0.075).abs() < 1e-12);
    assert!((down(&w, 0.7, 0.0).unwrap() - 0.05).abs() < 1e-12);
    // A floor ray meets the mesh's obstacles too.
    assert!(
        (w.dynamics
            .floor_ray([0.5, 0.0, 0.05], [1.0, 0.0, 0.0], 0.2)
            .unwrap()
            - 0.1)
            .abs()
            < 1e-12
    );
    // Driving straight, the bumper meets the mesh wall at 0.6 m, where
    // the grid has open floor.
    let mut now = 0;
    let events = steps(&mut w, &mut now, 1200, [0.5, 0.5]);
    let bumps = channel(&events, |s| match s {
        Signal::Bumper { closed, .. } => Some(*closed),
        _ => None,
    });
    assert!(bumps.iter().any(|b| b.1), "no bumper contact");
    let s = w.dynamics.state();
    assert!(
        s.axle[0] < 0.6 - 0.15 && s.axle[0] > 0.6 - 0.25,
        "{:?}",
        s.axle
    );
    assert!(s.touching);
}

#[test]
fn a_relief_over_a_mesh_floor_is_felt_as_over_the_grid_floor() {
    let grid = "A".repeat(80 * 40);
    let start = [0.5, 1.0, 0.0];
    let rug =
        r#"<rug x="1.3" y=".5" width="1.5" height="1" rise=".007" edge=".025" texture=".0014"/>"#;
    let tile =
        r#"<tiles zones="A" x=".3" y="0" dx=".6" dy=".6" depth=".00006" span=".018" stagger="0"/>"#;
    let run = |mesh: bool, elements: &str| {
        let mut r = Rig::new();
        r.w.noise = imu_noise(false, false);
        let scan = lidar::Lidar::new(80, 40, 0.05, &grid, start, 0, [0.; 3]).unwrap();
        let xml = format!(r#"<surface width="80" height="40" cell=".05">{elements}</surface>"#);
        let relief = Arc::new(Surface::parse(&xml, 80, 40, 0.05, &grid, start).unwrap());
        let floor = mesh.then(|| {
            let rows = [
                [0., 0., 0., 4., 0., 0., 4., 2., 0.],
                [0., 0., 0., 4., 2., 0., 0., 2., 0.],
            ];
            Arc::new(MeshScene::new(patch(&rows), None, None))
        });
        let scan = scan
            .attach_ground(Some(Arc::new(Ground {
                mesh: floor,
                relief: Some(relief.clone()),
                regions: Vec::new(),
                glass: Vec::new(),
                finishes: Vec::new(),
            })))
            .unwrap();
        r.w.handle(Request::LoadLidar(Box::new(scan)));
        r.run_duty(0.5, [0.; 2]);
        r.run_pi(5., 0.305, 0.);
        // A floor ray down onto the rug, 0.2 m off the robot's path.
        let at = [1.0, 0.3];
        let ray =
            r.w.dynamics
                .floor_ray([at[0], at[1], 0.05], [0., 0., -1.], 0.1)
                .unwrap();
        (
            r.w.dynamics.state().origin[2],
            r.samples,
            0.05 - ray - relief.profile(at[0], at[1])[0],
        )
    };
    let (grid_flat, _, _) = run(false, "");
    let (mesh_flat, mesh_samples, _) = run(true, "");
    let (grid_rug, _, grid_ray) = run(false, rug);
    let (mesh_rug, rug_samples, mesh_ray) = run(true, rug);
    let (_, tile_samples, _) = run(true, tile);
    println!(
        "rise on the rug: grid {:.6} m, mesh {:.6} m",
        grid_rug - grid_flat,
        mesh_rug - mesh_flat
    );
    // The rug lifts the robot by about its 7 mm over either floor, and a
    // floor ray meets its surface.
    assert!(grid_rug - grid_flat > 0.004 && mesh_rug - mesh_flat > 0.004);
    assert!(((grid_rug - grid_flat) - (mesh_rug - mesh_flat)).abs() < 0.001);
    assert!(
        grid_ray.abs() < 1e-9 && mesh_ray.abs() < 1e-9,
        "{grid_ray} {mesh_ray}"
    );
    // Over the mesh too, the relief reaches the IMU words.
    for series in [&rug_samples, &tile_samples] {
        assert!(series[120..]
            .iter()
            .zip(&mesh_samples[120..])
            .any(|(a, b)| a.raw.1[2] != b.raw.1[2]));
    }
}

// ── floor regions ───────────────────────────────────────────────

/// The rug ahead of the robot, the robot at (1, 2) heading +X: map
/// metres `[x0, y0, x1, y1]`.
const RUG: [f64; 4] = [1.2, 1.0, 2.2, 3.0];

/// A 4 m room whose mesh floor carries rigid 7 mm slabs with square
/// edges (`[x0, y0, x1, y1]`, map metres), the robot at (1, 2) heading
/// +X, and a surface file of the elements `regions`, loaded as a scene
/// loads it.
fn slab_room(slabs: &[[f64; 4]], regions: &str) -> lidar::Lidar {
    use crate::physics::dynamics::rug_edge::{prism, rug_profile};
    let grid = room(80, 80);
    let start = [1.0, 2.0, 0.0];
    let mut floor = crate::scene::mesh::tests::square(4.0, 0.0).to_vec();
    for &[x0, y0, x1, y1] in slabs {
        let half = (y1 - y0) / 2.0;
        prism(
            &mut floor,
            [x0, y0 + half],
            0.0,
            &rug_profile(0.007, x1 - x0, 0.0),
            [-half, half],
        );
    }
    let mesh = MeshScene::new(patch(&floor), None, None);
    let xml = format!(r#"<surface width="80" height="80" cell=".05">{regions}</surface>"#);
    let surface = Surface::parse(&xml, 80, 80, 0.05, &grid, start).unwrap();
    let regions = Ground::resolve_regions(
        &mesh,
        &surface.regions,
        &description::s50().model.floor_friction,
    )
    .unwrap();
    let ground = Ground {
        mesh: Some(Arc::new(mesh)),
        relief: None,
        regions,
        glass: Vec::new(),
        finishes: Vec::new(),
    };
    let scan = lidar::Lidar::new(80, 80, 0.05, &grid, start, 0, [0.0; 3])
        .unwrap()
        .with_sensor(description::s50().scanner());
    scan.attach_ground(Some(Arc::new(ground))).unwrap()
}

/// A region of `surface` on the slab `[x0, y0, x1, y1]`, drawn by its edges.
fn region(surface: &str, [x0, y0, x1, y1]: [f64; 4]) -> String {
    format!(
        r#"<region surface="{surface}" x="{x0}" y="{y0}" width="{}" height="{}"/>"#,
        x1 - x0,
        y1 - y0
    )
}

/// The robot in `scan`, at rest for 0.5 s, then driven straight at
/// 0.06 m/s on both wheels for `seconds`: every step's axle, height,
/// attitude and wheel speeds, and the rig.
fn drive_straight(scan: lidar::Lidar, seconds: f64) -> (Vec<[f64; 8]>, Rig) {
    let mut r = Rig::new();
    r.w.noise = imu_noise(false, false);
    r.w.handle(Request::LoadLidar(Box::new(scan)));
    r.run_duty(0.5, [0.0; 2]);
    let mut trace = Vec::new();
    for _ in 0..(seconds / 0.0025).round() as usize {
        r.run_pi(0.0025, 0.06, 0.0);
        let s = r.w.dynamics.state();
        let [roll, pitch, yaw] = s.attitude;
        trace.push([
            s.axle[0],
            s.axle[1],
            s.origin[2],
            roll,
            pitch,
            yaw,
            s.wheels[0].speed,
            s.wheels[1].speed,
        ]);
    }
    (trace, r)
}

#[test]
fn a_robot_held_at_a_rug_edge_climbs_when_the_rug_is_carpet() {
    // A 35 mm tyre on a 7 mm corner needs μ ≥ 0.75 to climb at walking
    // pace without momentum. On the floor's laminate (the model's first
    // surface, 0.70) both drive wheels slip on the corner; with the rug
    // declared the model's low-pile carpet (0.88, static) the robot gets
    // up and carries on.
    let (held, _) = drive_straight(slab_room(&[RUG], ""), 8.0);
    let [end, _, z, ..] = *held.last().unwrap();
    assert!(
        end < 0.2 - 0.015 && z < 0.001,
        "held at the edge: axle x {end:.3} z {z:.4}"
    );
    assert!(
        held[held.len() - 1200..]
            .iter()
            .all(|r| (r[0] - end).abs() < 0.002),
        "and stays there"
    );
    let (up, _) = drive_straight(slab_room(&[RUG], &region("low_pile_carpet", RUG)), 8.0);
    let [end, _, z, ..] = *up.last().unwrap();
    assert!(
        end > 0.45 && (z - 0.007).abs() < 0.001,
        "on the rug: axle x {end:.3} z {z:.4}"
    );
}

#[test]
fn a_floor_region_acts_inside_its_outline_only() {
    // Six seconds towards the rug, the drive wheels on its corner from
    // about 3.5 s: a carpet region on another slab off the path, or the
    // rug declared the floor's own surface, leave the run as it is
    // without regions, step for step; the rug declared carpet does not.
    let away = [3.2, 0.1, 3.7, 0.6];
    let (plain, _) = drive_straight(slab_room(&[RUG, away], ""), 6.0);
    let (beside, _) = drive_straight(
        slab_room(&[RUG, away], &region("low_pile_carpet", away)),
        6.0,
    );
    assert!(
        plain == beside,
        "a region away from the robot changes nothing"
    );
    let (laminate, _) = drive_straight(slab_room(&[RUG, away], &region("laminate_wood", RUG)), 6.0);
    assert!(
        plain == laminate,
        "a region of the floor's own surface changes nothing"
    );
    let (carpet, _) = drive_straight(
        slab_room(&[RUG, away], &region("low_pile_carpet", RUG)),
        6.0,
    );
    let first = plain
        .iter()
        .zip(&carpet)
        .position(|(a, b)| a != b)
        .expect("the rug's own surface acts");
    assert!(
        plain[first][0] > 0.15,
        "first apart with the wheels at the rug: axle x {:.3}",
        plain[first][0]
    );
}

#[test]
fn the_floor_sensors_read_the_same_on_a_floor_region() {
    // Standing on a slab of carpet: the floor sensors see the mesh
    // floor as without the region. The floor collider is not marked as
    // a floor that carries a relief, whose rays would look for the
    // relief instead.
    let under = [0.5, 1.5, 1.5, 2.5];
    let (_, plain) = drive_straight(slab_room(&[under], ""), 0.0);
    let (_, carpet) = drive_straight(slab_room(&[under], &region("low_pile_carpet", under)), 0.0);
    assert_eq!(plain.w.missing, 0, "floor under every sensor");
    assert_eq!(plain.w.missing, carpet.w.missing);
    assert_eq!(plain.w.reading.floor, carpet.w.reading.floor);
    for w in [&plain.w, &carpet.w] {
        // World z = 0 is the slab's top under the robot.
        let down = |x: f64| {
            w.dynamics
                .floor_ray([x, 0.0, 0.05], [0.0, 0.0, -1.0], 0.2)
                .unwrap()
        };
        assert!(
            (down(0.3) - 0.05).abs() < 1e-9 && (down(0.8) - 0.057).abs() < 1e-9,
            "{} {}",
            down(0.3),
            down(0.8)
        );
    }
}

#[test]
fn a_pane_of_glass_stops_the_bumper_and_is_no_wall_to_the_wall_sensor() {
    let mut r = Rig::new();
    let (grid, start) = (".".repeat(80 * 40), [0.5, 1.0, 0.0]);
    let scan = lidar::Lidar::new(80, 40, 0.05, &grid, start, 0, [0.; 3]).unwrap();
    let xml = r#"<surface width="80" height="40" cell=".05">
            <glass x="1.2" y=".5" x2="1.2" y2="1.5" bottom="0" height=".5" width=".01"/>
        </surface>"#;
    let glass = Surface::parse(xml, 80, 40, 0.05, &grid, start)
        .unwrap()
        .glass;
    let pane = glass[0].block.center;
    let ground = Ground {
        mesh: None,
        relief: None,
        regions: Vec::new(),
        glass,
        finishes: Vec::new(),
    };
    r.w.handle(Request::LoadLidar(Box::new(
        scan.attach_ground(Some(Arc::new(ground))).unwrap(),
    )));
    // The pane's near face, 0.695 m ahead of the start in the world.
    assert!(r.w.dynamics.obstacle_distance([0.695, 0.0, 0.05]) < 1e-9);
    assert!(r.w.walls.iter().all(|wall| wall.center != pane));
    r.run_duty(0.5, [0.; 2]);
    r.run_pi(5., 0.3, 0.);
    let x = r.w.dynamics.state().origin[0];
    assert!((0.3..0.695 - 0.1).contains(&x), "stopped at {x}");
}
