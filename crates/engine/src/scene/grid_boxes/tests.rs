// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::time::Instant;

/// The region without floor beyond a stair edge, which the scene's pit
/// reproduces: right-hand side of the segment, `TREAD` deep, between the
/// segment's end normals.
fn unsupported([ax, ay, bx, by]: [f64; 4], x: f64, y: f64) -> bool {
    let (u, v) = (bx - ax, by - ay);
    let dot = (x - ax) * u + (y - ay) * v;
    let length2 = u * u + v * v;
    let down = (x - ax) * v - (y - ay) * u;
    dot >= 0.0 && dot <= length2 && down > 0.0 && down * down <= TREAD * TREAD * length2
}

/// Tiny xorshift64* generator so tests are deterministic without crates.
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545F4914F6CDD1D)
    }
    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
}

fn mm(v: f64) -> i64 {
    (v * 1e6).round() as i64
}

/// Order-independent key of a slab (micrometres).
fn key(b: &Slab) -> (String, [i64; 6]) {
    let c = b.center.map(mm);
    let h = b.half.map(mm);
    (
        format!("{:?}", b.kind),
        [c[0], c[1], c[2], h[0], h[1], h[2]],
    )
}

fn sorted(slabs: &[Slab]) -> Vec<(String, [i64; 6])> {
    let mut v: Vec<_> = slabs.iter().map(key).collect();
    v.sort();
    v
}

fn expect(rect: [isize; 4], cell: f64, o: Options, kind: Kind) -> Slab {
    let r = rect.map(|v| v as f64 * cell);
    let z = match kind {
        Kind::Floor { .. } => (-o.floor_thickness / 2.0, o.floor_thickness / 2.0),
        _ => (o.wall_height / 2.0, o.wall_height / 2.0),
    };
    slab(r, z, kind)
}

/// Expected kind and top of a cell, straight from the grid symbol.
fn truth(symbol: u8, o: Options) -> (f64, Kind) {
    match symbol {
        b'#' => (o.wall_height, Kind::Wall),
        b'?' => (o.wall_height, Kind::Unknown),
        b'.' => (0.0, Kind::Floor { zone: 0 }),
        z => (0.0, Kind::Floor { zone: z - b'A' + 1 }),
    }
}

#[test]
fn hand_written_grid_has_the_expected_slabs() {
    let grid = b"######\
                 #..AA?\
                 #..A.#\
                 ##?###";
    let (cell, o) = (0.5, Options::default());
    let scene = build(6, 4, cell, grid, None, o).unwrap();
    let mut want = Vec::new();
    for r in [
        [0, 0, 6, 1],
        [0, 1, 1, 4],
        [5, 2, 6, 4],
        [1, 3, 2, 4],
        [3, 3, 5, 4],
    ] {
        want.push(expect(r, cell, o, Kind::Wall));
    }
    for r in [[5, 1, 6, 2], [2, 3, 3, 4]] {
        want.push(expect(r, cell, o, Kind::Unknown));
    }
    // The frame around the grid.
    for r in [[-1, -1, 7, 0], [-1, 4, 7, 5], [-1, 0, 0, 4], [6, 0, 7, 4]] {
        want.push(expect(r, cell, o, Kind::Unknown));
    }
    for r in [[1, 1, 3, 3], [4, 2, 5, 3]] {
        want.push(expect(r, cell, o, Kind::Floor { zone: 0 }));
    }
    for r in [[3, 1, 5, 2], [3, 2, 4, 3]] {
        want.push(expect(r, cell, o, Kind::Floor { zone: 1 }));
    }
    assert_eq!(sorted(&scene.slabs), sorted(&want));

    let probe = |x: f64, y: f64, symbol: u8| {
        let (top, kind) = truth(symbol, o);
        assert_eq!(scene.surface_at(x, y), Some((top, kind)), "at {x},{y}");
        assert_eq!(scene.blocked(x, y), symbol == b'#' || symbol == b'?');
    };
    for j in 0..4 {
        for i in 0..6 {
            let s = grid[j * 6 + i];
            let (x0, y0) = (i as f64 * cell, j as f64 * cell);
            probe(x0 + cell / 2.0, y0 + cell / 2.0, s);
            for (dx, dy) in [
                (0.001, 0.001),
                (cell - 0.001, 0.001),
                (0.001, cell - 0.001),
                (cell - 0.001, cell - 0.001),
            ] {
                probe(x0 + dx, y0 + dy, s);
            }
        }
    }
    // The frame blocks, farther out nothing exists.
    assert!(scene.blocked(-0.25, 1.0) && scene.blocked(3.25, 2.25));
    assert!(!scene.blocked(-0.75, 1.0) && scene.surface_at(-0.75, 1.0).is_none());
}

fn random_grid(rng: &mut Rng) -> (usize, usize, Vec<u8>) {
    let (w, h) = (1 + rng.below(40) as usize, 1 + rng.below(30) as usize);
    let symbols = b"##??....ABCDEFGHIJ";
    let grid = (0..w * h)
        .map(|_| symbols[rng.below(symbols.len() as u64) as usize])
        .collect();
    (w, h, grid)
}

/// Interiors of two axis-aligned slabs overlap in plan and in height.
fn overlap(a: &Slab, b: &Slab) -> bool {
    (0..3).all(|k| (a.center[k] - b.center[k]).abs() < a.half[k] + b.half[k] - 1e-12)
}

fn area(b: &Slab) -> f64 {
    4.0 * b.half[0] * b.half[1]
}

#[test]
fn random_grids_agree_with_the_cells() {
    let mut rng = Rng(0x9E3779B97F4A7C15);
    let o = Options::default();
    for _ in 0..200 {
        let (w, h, grid) = random_grid(&mut rng);
        let cell = 0.05;
        let scene = build(w, h, cell, &grid, None, o).unwrap();
        for j in 0..h {
            for i in 0..w {
                let s = grid[j * w + i];
                let (x, y) = ((i as f64 + 0.5) * cell, (j as f64 + 0.5) * cell);
                assert_eq!(scene.surface_at(x, y), Some(truth(s, o)));
                assert_eq!(scene.blocked(x, y), matches!(s, b'#' | b'?'));
            }
        }
        for (n, a) in scene.slabs.iter().enumerate() {
            for b in &scene.slabs[n + 1..] {
                let same = std::mem::discriminant(&a.kind) == std::mem::discriminant(&b.kind);
                assert!(!(same && overlap(a, b)), "{a:?} overlaps {b:?}");
            }
        }
        let count = |f: &dyn Fn(u8) -> bool| grid.iter().filter(|&&c| f(c)).count() as f64;
        let total = |f: &dyn Fn(&Kind) -> bool| {
            scene
                .slabs
                .iter()
                .filter(|b| f(&b.kind))
                .map(area)
                .sum::<f64>()
        };
        let a = cell * cell;
        let frame = 2.0 * (w + 2) as f64 * a + 2.0 * h as f64 * a;
        let eq = |x: f64, y: f64| assert!((x - y).abs() < 1e-9, "{x} vs {y}");
        eq(total(&|k| *k == Kind::Wall), count(&|c| c == b'#') * a);
        eq(
            total(&|k| *k == Kind::Unknown),
            count(&|c| c == b'?') * a + frame,
        );
        for zone in 0..=10u8 {
            let symbol = if zone == 0 { b'.' } else { b'A' + zone - 1 };
            eq(
                total(&|k| *k == Kind::Floor { zone }),
                count(&|c| c == symbol) * a,
            );
        }
    }
}

/// Deterministic stand-in for the real 297 x 255 map: 4 x 3 rooms with
/// 2-cell walls and doors, unknown pockets and random furniture until the
/// wall cell count reaches that of the real map (11,655).
fn synthetic_map() -> (usize, usize, Vec<u8>) {
    let (w, h) = (297usize, 255usize);
    let mut g = vec![b'.'; w * h];
    for j in 0..h {
        for i in 0..w {
            let (rx, ry) = ((i * 4 / w).min(3), (j * 3 / h).min(2));
            if (rx + ry) % 3 != 0 {
                g[j * w + i] = b'A' + ((rx + ry * 4) % 10) as u8;
            }
        }
    }
    let (xs, ys) = ([74, 148, 222], [85, 170]);
    for j in 0..h {
        for i in 0..w {
            let border = i < 2 || j < 2 || i >= w - 2 || j >= h - 2;
            // Door: 16 cells in the middle of each room's wall segment.
            let band_y = (j % 85) as isize - 42;
            let band_x = (i % 74) as isize - 37;
            let vertical = xs.iter().any(|&x| i >= x && i < x + 2) && band_y.abs() > 8;
            let horizontal = ys.iter().any(|&y| j >= y && j < y + 2) && band_x.abs() > 8;
            if border || vertical || horizontal {
                g[j * w + i] = b'#';
            }
        }
    }
    for j in 5..15 {
        for i in 5..15 {
            g[j * w + i] = b'?';
        }
    }
    let mut rng = Rng(42);
    let mut walls = g.iter().filter(|&&c| c == b'#').count();
    while walls < 11_655 {
        let (fw, fh) = (2 + rng.below(8) as usize, 2 + rng.below(8) as usize);
        let (x0, y0) = (
            rng.below((w - fw) as u64) as usize,
            rng.below((h - fh) as u64) as usize,
        );
        for j in y0..y0 + fh {
            for i in x0..x0 + fw {
                if !matches!(g[j * w + i], b'#' | b'?') && walls < 11_655 {
                    g[j * w + i] = b'#';
                    walls += 1;
                }
            }
        }
    }
    (w, h, g)
}

#[test]
fn large_map_stays_small_and_fast() {
    let (w, h, g) = synthetic_map();
    let walls = g.iter().filter(|&&c| c == b'#').count();
    assert_eq!(walls, 11_655);
    let started = Instant::now();
    let scene = build(w, h, 0.05, &g, None, Options::default()).unwrap();
    let elapsed = started.elapsed();
    let n = |f: fn(&Kind) -> bool| scene.slabs.iter().filter(|b| f(&b.kind)).count();
    let (nw, nu, nf) = (
        n(|k| *k == Kind::Wall),
        n(|k| *k == Kind::Unknown),
        n(|k| matches!(k, Kind::Floor { .. })),
    );
    eprintln!(
        "scene {w}x{h}: {walls} wall cells -> {nw} wall, {nu} unknown, {nf} floor \
         = {} slabs in {elapsed:?}",
        scene.slabs.len()
    );
    // Upper bounds: the rooms contribute a few dozen long wall strips and
    // each furniture block at most a handful of rectangles, so a greedy
    // cover stays within the low hundreds. 600 leaves headroom for a
    // different furniture draw while still catching a per-cell cover.
    assert!(nw <= 600, "{nw} wall slabs");
    assert!(scene.slabs.len() <= 1500, "{} slabs", scene.slabs.len());
    if !cfg!(debug_assertions) {
        assert!(elapsed.as_millis() < 50, "build took {elapsed:?}");
    }
}

/// 3 m x 2 m floor of two zones, bounded by walls, for the stair tests.
fn floor_room() -> (usize, usize, f64, Vec<u8>) {
    let (w, h) = (60usize, 40usize);
    let mut g = vec![b'.'; w * h];
    for j in 0..h {
        for i in 0..w {
            if i == 0 || j == 0 || i == w - 1 || j == h - 1 {
                g[j * w + i] = b'#';
            } else if i >= 30 {
                g[j * w + i] = b'A';
            }
        }
    }
    (w, h, 0.05, g)
}

/// Compare `unsupported` with the scene at many random points near the
/// edge. `slack` is how close to a strip boundary a mismatch may be.
fn check_edge(edge: [f64; 4], slack: Option<f64>) -> Scene {
    let (w, h, cell, g) = floor_room();
    let o = Options::default();
    let scene = build(w, h, cell, &g, Some(edge), o).unwrap();
    let mut rng = Rng(7);
    let [ax, ay, bx, by] = edge;
    let (cx, cy) = ((ax + bx) / 2.0, (ay + by) / 2.0);
    let reach = (bx - ax).hypot(by - ay) / 2.0 + TREAD + 0.05;
    let (len, (u, v)) = ((bx - ax).hypot(by - ay), (bx - ax, by - ay));
    let mut inside = 0;
    for _ in 0..1000 {
        let x = (cx + (rng.unit() * 2.0 - 1.0) * reach).clamp(0.06, 2.94);
        let y = (cy + (rng.unit() * 2.0 - 1.0) * reach).clamp(0.06, 1.94);
        let want = unsupported(edge, x, y);
        inside += want as usize;
        let got = matches!(scene.surface_at(x, y), Some((top, Kind::Pit)) if top == -o.pit_depth);
        if want != got {
            let slack = slack.unwrap_or_else(|| panic!("mismatch at {x},{y}"));
            let s = ((x - ax) * u + (y - ay) * v) / len;
            let d = ((x - ax) * v - (y - ay) * u) / len;
            let near = [s, s - len, d, d - TREAD].iter().any(|t| t.abs() <= slack);
            assert!(near, "mismatch far from the boundary at {x},{y}");
        }
        // Floor exactly where there is no strip.
        if !want {
            let (top, kind) = scene.surface_at(x, y).unwrap();
            assert!(
                top == 0.0 && matches!(kind, Kind::Floor { .. }) || got,
                "{kind:?}"
            );
        }
    }
    assert!(inside > 50, "only {inside} points inside the strip");
    scene
}

fn floor_area(scene: &Scene) -> f64 {
    scene
        .slabs
        .iter()
        .filter(|b| matches!(b.kind, Kind::Floor { .. }))
        .map(area)
        .sum()
}

#[test]
fn axis_aligned_stair_edge_is_cut_exactly() {
    let before = {
        let (w, h, cell, g) = floor_room();
        floor_area(&build(w, h, cell, &g, None, Options::default()).unwrap())
    };
    for edge in [
        [1.0, 1.0, 2.5, 1.0],
        [2.5, 1.0, 1.0, 1.0],
        [1.5, 0.4, 1.5, 1.6],
        [1.5, 1.6, 1.5, 0.4],
    ] {
        let scene = check_edge(edge, None);
        let len = (edge[2] - edge[0]).hypot(edge[3] - edge[1]);
        assert!((before - floor_area(&scene) - len * TREAD).abs() < 1e-9);
        let pits: Vec<_> = scene.slabs.iter().filter(|b| b.kind == Kind::Pit).collect();
        assert_eq!(pits.len(), 1);
        assert!((area(pits[0]) - len * TREAD).abs() < 1e-9);
        let top = pits[0].center[2] + pits[0].half[2];
        assert!((top + 0.18).abs() < 1e-12);
    }
}

#[test]
fn rotated_stair_edge_is_cut_within_a_few_millimetres() {
    let a = 20f64.to_radians();
    for (flip, a0) in [(1.0, [1.0, 0.6]), (-1.0, [2.4, 1.4])] {
        let len = 1.2;
        let edge = [
            a0[0],
            a0[1],
            a0[0] + flip * len * a.cos(),
            a0[1] + flip * len * a.sin(),
        ];
        let (w, h, cell, g) = floor_room();
        let before = floor_area(&build(w, h, cell, &g, None, Options::default()).unwrap());
        let scene = check_edge(edge, Some(0.006));
        // Overall area removed matches the strip (sampling error is tiny).
        assert!((before - floor_area(&scene) - len * TREAD).abs() < 2e-3);
    }
    // Mostly vertical, slanted edge exercises the swapped frame.
    let b = 70f64.to_radians();
    check_edge(
        [1.2, 0.5, 1.2 + 1.0 * b.cos(), 0.5 + 1.0 * b.sin()],
        Some(0.006),
    );
}

#[test]
fn open_floor_has_the_pit_exactly_where_the_edge_leaves_no_floor() {
    let o = Options::default();
    let mut rng = Rng(11);
    for edge in [
        [1.0, 1.0, 2.5, 1.0],
        [1.5, 1.6, 1.5, 0.4],
        [1.0, 0.6, 1.0 + 1.2 * 0.94, 0.6 + 1.2 * 0.342],
        [2.4, 1.4, 2.4 - 0.5, 1.4 - 0.9],
    ] {
        let scene = Scene {
            slabs: open_floor(edge, o).unwrap(),
        };
        assert_eq!(scene.slabs.len(), 5);
        let mut inside = 0;
        for _ in 0..2000 {
            let (x, y) = (rng.unit() * 3.0, rng.unit() * 2.0);
            let pit = unsupported(edge, x, y);
            inside += pit as usize;
            let want = if pit {
                (-o.pit_depth, Kind::Pit)
            } else {
                (0.0, Kind::Floor { zone: 0 })
            };
            let (top, kind) = scene.surface_at(x, y).unwrap();
            assert_eq!(kind, want.1, "at {x},{y}");
            assert!((top - want.0).abs() < 1e-12);
            assert!(!scene.blocked(x, y));
        }
        assert!(inside > 20, "{inside}");
        // Far from the edge there is still floor.
        assert!(matches!(
            scene.surface_at(-200.0, 300.0),
            Some((_, Kind::Floor { .. }))
        ));
    }
    assert!(open_floor([1.0, 1.0, 1.0, 1.0], o).is_err());
}

#[test]
fn to_world_inverts_the_map_pose() {
    // Same formula as `lidar::map_pose` (private there): world pose
    // [u, v, angle] seen from a start [x, y, yaw] lands at this map pose.
    let map_pose = |[x, y, yaw]: [f64; 3], [u, v, a]: [f64; 3]| {
        let (s, c) = yaw.sin_cos();
        [x + c * u - s * v, y + s * u + c * v, yaw + a]
    };
    let (w, h, cell, g) = floor_room();
    let map = build(
        w,
        h,
        cell,
        &g,
        Some([1.0, 1.0, 2.0, 1.0]),
        Options::default(),
    )
    .unwrap();
    for start in [[1.3, -0.7, 0.9], [0.0, 0.0, 0.0], [2.0, 1.5, -2.5]] {
        let world = map.to_world(start);
        assert_eq!(world.slabs.len(), map.slabs.len());
        for (m, wd) in map.slabs.iter().zip(&world.slabs) {
            assert_eq!(m.kind, wd.kind);
            let p = map_pose(start, [wd.center[0], wd.center[1], wd.yaw]);
            assert!((p[0] - m.center[0]).abs() < 1e-12 && (p[1] - m.center[1]).abs() < 1e-12);
            assert!((wrap(p[2] - m.yaw)).abs() < 1e-12);
            // A corner of the box lands on the map box's corner.
            let (s, c) = wd.yaw.sin_cos();
            let (hx, hy) = (wd.half[0], wd.half[1]);
            let corner = [
                wd.center[0] + c * hx - s * hy,
                wd.center[1] + s * hx + c * hy,
                0.0,
            ];
            let q = map_pose(start, corner);
            assert!((q[0] - (m.center[0] + hx)).abs() < 1e-12);
            assert!((q[1] - (m.center[1] + hy)).abs() < 1e-12);
        }
    }
}

#[test]
fn invalid_input_is_rejected() {
    let o = Options::default();
    let ok = b"..".as_slice();
    assert!(build(2, 2, 0.05, ok, None, o).is_err());
    assert!(build(0, 2, 0.05, b"", None, o).is_err());
    assert!(build(2, 1, 0.05, b".x", None, o).is_err());
    assert!(build(2, 1, 0.0, ok, None, o).is_err());
    assert!(build(2, 1, f64::NAN, ok, None, o).is_err());
    assert!(build(2, 1, 0.05, ok, Some([1.0, 1.0, 1.0, 1.0]), o).is_err());
    assert!(build(2, 1, 0.05, ok, Some([0.0, 0.0, f64::INFINITY, 1.0]), o).is_err());
    assert!(build(
        2,
        1,
        0.05,
        ok,
        None,
        Options {
            wall_height: 0.0,
            ..o
        }
    )
    .is_err());
    assert!(build(2, 1, 0.05, ok, None, o).is_ok());
}

/// An edge far longer than the floor costs no more than the floor's own width.
#[test]
fn a_stair_edge_far_longer_than_the_floor_is_cut_over_the_floor_only() {
    let (w, h, cell, g) = floor_room();
    let o = Options::default();
    let scene = build(w, h, cell, &g, Some([0.0, 1.0, 1e15, 2e14]), o).unwrap();
    assert!(
        matches!(scene.surface_at(1.0, 1.1), Some((_, Kind::Pit))),
        "beyond the edge"
    );
    assert!(
        matches!(scene.surface_at(1.0, 1.5), Some((_, Kind::Floor { .. }))),
        "on the floor"
    );
}

#[test]
fn finite_tread_only() {
    let line = [2., 4., 2., 3.];
    assert!(!unsupported(line, 2.1, 3.2));
    assert!(unsupported(line, 1.9, 3.2));
    assert!(!unsupported(line, 1.9, 4.1));
    assert!(!unsupported(line, 1.6, 3.2));
}
