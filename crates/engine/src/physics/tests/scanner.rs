// SPDX-License-Identifier: Apache-2.0
//! What the scanner reads, and when.

use super::*;

#[test]
fn observe_transfers_only_new_rays_in_scene_coordinates() {
    let mut worker = Worker::new();
    let start = [0.5, 0.5, 0.0];
    let scan = lidar::Lidar::new(1, 1, 1.0, ".", start, 0, [0.0; 3]).unwrap();
    worker.handle(Request::LoadLidar(Box::new(scan)));
    let Reply::Observation { pose, rays, .. } = worker.handle(Request::Observe(80_000)) else {
        panic!("expected observation");
    };
    let pose = pose.unwrap();
    assert!(
        pose.iter().zip(start).all(|(a, b)| (a - b).abs() < 1e-9),
        "{pose:?}"
    );
    assert_eq!(rays.len(), 2);
    assert_eq!((rays[0].tick, rays[0].bin), (40_000, 0));
    assert_eq!((rays[1].tick, rays[1].bin), (80_000, 1));
    // The turntable 31 mm ahead of the axle; the settled chassis leans
    // forward by a few hundredths of a degree and rolls by less.
    let [x, y, _] = rays[0].origin;
    assert!(
        (x - 0.531).abs() < 1e-4 && (y - 0.5).abs() < 1e-6,
        "{:?}",
        rays[0].origin
    );
    let Reply::Observation { rays, .. } = worker.handle(Request::Observe(80_000)) else {
        panic!("expected observation");
    };
    assert!(rays.is_empty());
    let Reply::Observation { rays, .. } = worker.handle(Request::Observe(120_000)) else {
        panic!("expected observation");
    };
    assert_eq!(rays.len(), 1);
    assert_eq!((rays[0].tick, rays[0].bin), (120_000, 2));
}

#[test]
fn the_table_sets_the_pace_of_the_next_observation() {
    let mut worker = Worker::new();
    let table = |rpm| lidar::Table {
        driven: true,
        rpm,
        start: None,
    };
    // Without a scene the request is harmless.
    worker.handle(Request::SetTable {
        at: 0,
        table: table(300.0),
    });
    let scan = lidar::Lidar::new(1, 1, 1.0, ".", [0.5, 0.5, 0.0], 0, [0.0; 3]).unwrap();
    worker.handle(Request::LoadLidar(Box::new(scan)));
    let ticks = |worker: &mut Worker, to| {
        let Reply::Observation { rays, .. } = worker.handle(Request::Observe(to)) else {
            panic!()
        };
        rays.iter().map(|r| (r.tick, r.bin)).collect::<Vec<_>>()
    };
    worker.handle(Request::SetTable {
        at: 0,
        table: table(0.0),
    });
    assert!(ticks(&mut worker, 400_000).is_empty());
    // The speed counts from `at`, and what came before is flushed at
    // the old one.
    worker.handle(Request::SetTable {
        at: 400_000,
        table: table(150.0),
    });
    assert_eq!(
        ticks(&mut worker, 640_000),
        [(480_000, 0), (560_000, 1), (640_000, 2)]
    );
    // 0.75 of a bin was turned since the sample at 640,000: a quarter
    // is left, which takes 10,000 ticks at 300 rpm.
    worker.handle(Request::SetTable {
        at: 700_000,
        table: table(300.0),
    });
    assert_eq!(
        ticks(&mut worker, 800_000),
        [(710_000, 3), (750_000, 4), (790_000, 5)]
    );
}

#[test]
fn observations_inside_a_span_see_only_what_is_due() {
    let start = [2.0, 2.0, 0.3];
    let (mut a, mut b) = (in_room(start), in_room(start));
    let (mut rays_a, mut rays_b) = (Vec::new(), Vec::new());
    let duty = [0.5, 0.4];
    for k in 0..240u64 {
        let now = k * SPAN;
        a.handle(Request::Step {
            supply_v: None,
            now,
            duty,
            brushes: [false; 2],
            fan: false,
        });
        b.handle(Request::Step {
            supply_v: None,
            now,
            duty,
            brushes: [false; 2],
            fan: false,
        });
        if k < 40 {
            continue;
        }
        // b looks at an odd instant inside every span.
        let mid = now + 1 + (k * 37_003) % (SPAN - 1);
        let Reply::Observation { pose, rays, .. } = b.handle(Request::Observe(mid)) else {
            panic!("expected an observation")
        };
        assert!(rays.iter().all(|r| r.tick <= mid), "{rays:?} after {mid}");
        // The axle at that instant, between the ends of the span.
        let path = b.path();
        let [u, v, turn] = path.at(mid).pose;
        let (sin, cos) = start[2].sin_cos();
        let want = [
            start[0] + cos * u - sin * v,
            start[1] + sin * u + cos * v,
            start[2] + turn,
        ];
        assert_eq!(pose, Some(want));
        assert!(path.from.pose != path.to.pose && path.at(mid).pose != path.to.pose);
        rays_b.extend(rays);
        if k % 10 == 0 {
            let Reply::Observation { rays, .. } = a.handle(Request::Observe(now + SPAN)) else {
                panic!("expected an observation")
            };
            rays_a.extend(rays);
        }
    }
    let end = 240 * SPAN;
    for (w, rays) in [(&mut a, &mut rays_a), (&mut b, &mut rays_b)] {
        if let Reply::Observation { rays: rest, .. } = w.handle(Request::Observe(end)) {
            rays.extend(rest);
        }
    }
    // Where the scanner was asked from does not change any ray.
    let skip = rays_a.iter().position(|r| r.tick > 40 * SPAN).unwrap();
    let first = rays_b.iter().position(|r| r.tick > 40 * SPAN).unwrap();
    assert!(rays_a.len() - skip > 800);
    assert_eq!(rays_a[skip..], rays_b[first..]);
}

/// A 3 m × 2.5 m room with a pillar, a pocket of unknown space, a
/// diagonal run of single wall cells and an L-shaped wall.
fn cluttered() -> (usize, usize, f64, Vec<u8>) {
    let (w, h) = (60usize, 50usize);
    let mut g = vec![b'.'; w * h];
    for j in 0..h {
        for i in 0..w {
            let wall = i == 0
                || j == 0
                || i == w - 1
                || j == h - 1
                || (20..23).contains(&i) && (10..14).contains(&j)
                || (i >= 30 && i < 38 && j == i - 25)
                || i == 8 && (30..44).contains(&j)
                || (8..18).contains(&i) && j == 30;
            if wall {
                g[j * w + i] = b'#';
            } else if (40..48).contains(&i) && (30..40).contains(&j) {
                g[j * w + i] = b'?';
            }
        }
    }
    (w, h, 0.05, g)
}

/// Whether a cell blocks the robot: a wall or unknown cell, or the
/// one-cell frame that `scene::build` puts round the plan.
fn cell_blocks(w: usize, h: usize, g: &[u8], i: isize, j: isize) -> bool {
    let (wi, hi) = (w as isize, h as isize);
    if i < -1 || j < -1 || i > wi || j > hi {
        return false;
    }
    if i == -1 || j == -1 || i == wi || j == hi {
        return true;
    }
    matches!(g[j as usize * w + i as usize], b'#' | b'?')
}

/// Distance from a map point to the nearest blocking cell.
fn grid_distance(plan: &(usize, usize, f64, Vec<u8>), [x, y]: [f64; 2]) -> f64 {
    let (w, h, cell, g) = plan;
    let mut best = f64::INFINITY;
    for j in -1..=*h as isize {
        for i in -1..=*w as isize {
            if cell_blocks(*w, *h, g, i, j) {
                let (x0, y0) = (i as f64 * cell, j as f64 * cell);
                let dx = (x0 - x).max(x - x0 - cell).max(0.0);
                let dy = (y0 - y).max(y - y0 - cell).max(0.0);
                best = best.min(dx.hypot(dy));
            }
        }
    }
    best
}

/// How deep a map point lies inside the blocking cells: its distance
/// to the nearest free cell, zero outside them.
fn grid_depth(plan: &(usize, usize, f64, Vec<u8>), [x, y]: [f64; 2]) -> f64 {
    let (w, h, cell, g) = plan;
    let (ci, cj) = ((x / cell).floor() as isize, (y / cell).floor() as isize);
    if !cell_blocks(*w, *h, g, ci, cj) {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for j in cj - 4..=cj + 4 {
        for i in ci - 4..=ci + 4 {
            let inside = i >= 0 && j >= 0 && i < *w as isize && j < *h as isize;
            if inside && !cell_blocks(*w, *h, g, i, j) {
                let (x0, y0) = (i as f64 * cell, j as f64 * cell);
                let dx = (x0 - x).max(x - x0 - cell).max(0.0);
                let dy = (y0 - y).max(y - y0 - cell).max(0.0);
                best = best.min(dx.hypot(dy));
            }
        }
    }
    best
}

#[test]
fn the_solvers_walls_lie_on_the_cells_the_lidar_reads() {
    // The scene is attached after the robot has driven on the empty
    // plane, so the map transform turns and shifts the world, as
    // the motion half's closed loop computes it.
    let plan = cluttered();
    let (pw, ph, cell, grid) = plan.clone();
    let mut w = Worker::new();
    let mut now = 0;
    steps(&mut w, &mut now, 300, [0.5, 0.3]);
    let pose = w.body().pose;
    let at = [1.0, 1.25, 0.7];
    let yaw = at[2] - pose[2];
    let (sin, cos) = yaw.sin_cos();
    let transform = [
        at[0] - cos * pose[0] + sin * pose[1],
        at[1] - sin * pose[0] - cos * pose[1],
        yaw,
    ];
    let text = String::from_utf8(grid.clone()).unwrap();
    let scan = lidar::Lidar::new(pw, ph, cell, &text, transform, now, pose)
        .unwrap()
        .with_sensor(description::s50().scanner());
    w.handle(Request::LoadLidar(Box::new(scan)));
    let world = |[x, y]: [f64; 2]| {
        let (dx, dy) = (x - transform[0], y - transform[1]);
        [cos * dx + sin * dy, -sin * dx + cos * dy]
    };

    // Everywhere over the plan, the distance to the solver's boxes is
    // the distance to the blocking cells: the boxes are the cells.
    let mut rng = 0x2545_F491_4F6C_DD1D_u64;
    let mut unit = move || {
        rng ^= rng >> 12;
        rng ^= rng << 25;
        rng ^= rng >> 27;
        (rng.wrapping_mul(0x2545F4914F6CDD1D) >> 11) as f64 / (1u64 << 53) as f64
    };
    let mut inside = 0;
    for _ in 0..4000 {
        let m = [
            unit() * (pw + 2) as f64 * cell - cell,
            unit() * (ph + 2) as f64 * cell - cell,
        ];
        let [x, y] = world(m);
        let solver = w.dynamics.obstacle_distance([x, y, 0.1]);
        let want = grid_distance(&plan, m);
        inside += usize::from(want == 0.0);
        assert!(
            (solver - want).abs() < 1e-9,
            "at map {m:?}: solver {solver}, grid {want}"
        );
    }
    assert!(inside > 400, "{inside}");

    // Driven round the room, into its walls and the clutter: the pose
    // reported in scene coordinates stands where the dynamics has the
    // robot against the boxes, and the shell's outline, its front arc
    // where the bumper has it, stays out of the blocking cells.
    let mut schedule = Vec::new();
    for _ in 0..24 {
        schedule.push([unit() * 1.2 - 0.6, unit() * 1.2 - 0.6]);
        schedule.push([0.5, 0.5]);
    }
    let (mut worst, mut deepest, mut touching) = (0.0_f64, 0.0_f64, 0);
    for duty in schedule {
        for _ in 0..160 {
            steps(&mut w, &mut now, 1, duty);
            let Reply::Observation {
                pose: Some([x, y, heading]),
                z_roll_pitch: Some([_, roll, pitch]),
                ..
            } = w.handle(Request::Observe(now))
            else {
                panic!("expected an observation with a pose")
            };
            let s = w.dynamics.state();
            let solver = w.dynamics.obstacle_distance([s.axle[0], s.axle[1], 0.1]);
            worst = worst.max((solver - grid_distance(&plan, [x, y])).abs());
            touching += usize::from(s.touching);
            // The shell's rims, 14 and 78 mm above the floor, carried by
            // the chassis' roll and pitch: pushing into a wall pitches
            // the nose up by about half a degree, which moves the top
            // rim back by some 0.7 mm from above the axle's floor point.
            let turn = rotation(roll, pitch, heading);
            for k in 0..360 {
                let b = (k as f64).to_radians() - PI;
                // The front arc is the shell's circle moved back along
                // the bumper's joint.
                let q = if b.abs() <= FRAC_PI_2 { s.bumper } else { 0.0 };
                let r = q * b.cos() + (0.1765_f64.powi(2) - (q * b.sin()).powi(2)).sqrt();
                for z in [0.014, 0.078] {
                    let [u, v, _] = apply(&turn, [r * b.cos(), r * b.sin(), z]);
                    deepest = deepest.max(grid_depth(&plan, [x + u, y + v]));
                }
            }
        }
    }
    println!(
        "pose against the boxes off by {worst:.1e} m; touching in {touching} spans; \
         shell outline at most {:.3} mm inside the cells",
        deepest * 1e3
    );
    assert!(worst < 1e-6, "{worst}");
    assert!(touching > 200, "{touching}");
    assert!(deepest < 5e-4, "{deepest}");
}
