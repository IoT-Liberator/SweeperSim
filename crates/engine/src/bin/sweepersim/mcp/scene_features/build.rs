// SPDX-License-Identifier: Apache-2.0
//! The features of a scene turned into what the engine loads: a mesh of floor
//! and obstacles, floor regions, soft bodies and the marks of the text drawing.

use super::*;

/// The floor mesh is cut at least this often, m.
const TILE: f64 = 1.0;

/// The triangles of one mesh layer.
#[derive(Default)]
struct Layer(Vec<[[f64; 3]; 3]>);

impl Layer {
    /// A flat convex face whose normal points to the side of `out`.
    fn face(&mut self, corners: &[[f64; 3]], out: [f64; 3]) {
        let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
        let (u, v) = (sub(corners[1], corners[0]), sub(corners[2], corners[0]));
        let normal = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ];
        let flip = normal[0] * out[0] + normal[1] * out[1] + normal[2] * out[2] < 0.0;
        for i in 1..corners.len() - 1 {
            let (a, b) = if flip {
                (corners[i + 1], corners[i])
            } else {
                (corners[i], corners[i + 1])
            };
            self.0.push([corners[0], a, b]);
        }
    }

    /// The faces of a convex solid, turned outwards.
    fn solid(&mut self, faces: &[Vec<[f64; 3]>]) {
        let all: Vec<[f64; 3]> = faces.iter().flatten().copied().collect();
        let mean =
            |k: usize, of: &[[f64; 3]]| of.iter().map(|p| p[k]).sum::<f64>() / of.len() as f64;
        let middle = [mean(0, &all), mean(1, &all), mean(2, &all)];
        for face in faces {
            self.face(
                face,
                [
                    mean(0, face) - middle[0],
                    mean(1, face) - middle[1],
                    mean(2, face) - middle[2],
                ],
            );
        }
    }

    /// A prism from a plan outline at `low` to another at `high`.
    fn prism(&mut self, base: &[[f64; 2]], top: &[[f64; 2]], low: f64, high: f64, bottom: bool) {
        let n = base.len();
        let at = |p: [f64; 2], z: f64| [p[0], p[1], z];
        let mut faces = vec![top.iter().map(|p| at(*p, high)).collect::<Vec<_>>()];
        for i in 0..n {
            let j = (i + 1) % n;
            faces.push(vec![
                at(base[i], low),
                at(base[j], low),
                at(top[j], high),
                at(top[i], high),
            ]);
        }
        if bottom {
            faces.push(base.iter().map(|p| at(*p, low)).collect());
        }
        self.solid(&faces);
    }

    fn text(&self, out: &mut String) {
        out.push_str(&format!("{}\n", self.0.len()));
        for t in &self.0 {
            let row: Vec<String> = t.iter().flatten().map(f64::to_string).collect();
            out.push_str(&row.join(" "));
            out.push('\n');
        }
    }
}

fn corners([x0, y0, x1, y1]: [f64; 4]) -> [[f64; 2]; 4] {
    [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
}

/// The four corners of a strip, `half` to each side of its centre line.
fn strip_outline(from: [f64; 2], to: [f64; 2], half: f64) -> [[f64; 2]; 4] {
    let length = (to[0] - from[0]).hypot(to[1] - from[1]);
    let n = [
        -(to[1] - from[1]) / length * half,
        (to[0] - from[0]) / length * half,
    ];
    [
        [from[0] - n[0], from[1] - n[1]],
        [to[0] - n[0], to[1] - n[1]],
        [to[0] + n[0], to[1] + n[1]],
        [from[0] + n[0], from[1] + n[1]],
    ]
}

/// The floor layer: a tensor grid of rectangles cut at every edge of a drop
/// or a surface, so that neighbours share their corners; the drops' floor and
/// sides.
fn floor(plan: Plan, f: &Features, layer: &mut Layer) {
    let [w, h] = plan.size();
    let cuts = |axis: usize, end: f64| {
        let mut v: Vec<f64> = (0..)
            .map(|i| f64::from(i) * TILE)
            .take_while(|v| *v < end)
            .collect();
        v.push(end);
        for r in f.drops.iter().chain(
            f.surfaces
                .iter()
                .filter(|s| s.height == 0.0)
                .map(|s| &s.rect),
        ) {
            v.extend([r[axis], r[axis + 2]]);
        }
        v.sort_by(f64::total_cmp);
        v.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        v
    };
    let (xs, ys) = (cuts(0, w), cuts(1, h));
    let (nx, ny) = (xs.len() - 1, ys.len() - 1);
    let void: Vec<bool> = (0..nx * ny)
        .map(|k| {
            let p = [
                (xs[k % nx] + xs[k % nx + 1]) / 2.0,
                (ys[k / nx] + ys[k / nx + 1]) / 2.0,
            ];
            f.drops.iter().any(|r| Area::Rect(*r).holds(p, 0.0))
        })
        .collect();
    let open = |i: isize, j: isize| {
        i < 0
            || j < 0
            || i >= nx as isize
            || j >= ny as isize
            || !void[j as usize * nx + i as usize]
    };
    for k in 0..nx * ny {
        let (i, j) = (k % nx, k / nx);
        let z = if void[k] { -PIT } else { 0.0 };
        let [x0, y0, x1, y1] = [xs[i], ys[j], xs[i + 1], ys[j + 1]];
        layer.face(
            &[[x0, y0, z], [x1, y0, z], [x1, y1, z], [x0, y1, z]],
            [0.0, 0.0, 1.0],
        );
        if !void[k] {
            continue;
        }
        let (i, j) = (i as isize, j as isize);
        for (near, a, b, out) in [
            (open(i - 1, j), [x0, y0], [x0, y1], [1.0, 0.0, 0.0]),
            (open(i + 1, j), [x1, y0], [x1, y1], [-1.0, 0.0, 0.0]),
            (open(i, j - 1), [x0, y0], [x1, y0], [0.0, 1.0, 0.0]),
            (open(i, j + 1), [x0, y1], [x1, y1], [0.0, -1.0, 0.0]),
        ] {
            if near {
                layer.face(
                    &[
                        [a[0], a[1], -PIT],
                        [b[0], b[1], -PIT],
                        [b[0], b[1], 0.0],
                        [a[0], a[1], 0.0],
                    ],
                    out,
                );
            }
        }
    }
}

/// The faces between wall cells and open cells, collinear runs joined.
/// A soft body set against a wall reaches into its cell; the engine refuses
/// any overlap, so the wall face is left out inside the body's bounds, up to
/// the body's height.
fn walls(plan: Plan, grid: &[u8], soft: &[Soft], layer: &mut Layer) {
    // Bounds in x and y, and the top, of each body.
    let cuts: Vec<([f64; 2], [f64; 2], f64)> = soft
        .iter()
        .map(|s| {
            let (sin, cos) = s.yaw.sin_cos();
            let [w, d, h] = s.size;
            let rx = (cos.abs() * w + sin.abs() * d) / 2.0 + 0.002;
            let ry = (sin.abs() * w + cos.abs() * d) / 2.0 + 0.002;
            (
                [s.at[0] - rx, s.at[0] + rx],
                [s.at[1] - ry, s.at[1] + ry],
                h + 0.005,
            )
        })
        .collect();
    let (w, h, c) = (plan.width as isize, plan.height as isize, plan.cell);
    let open = |i: isize, j: isize| {
        i >= 0 && j >= 0 && i < w && j < h && !matches!(grid[(j * w + i) as usize], b'#' | b'?')
    };
    // Across x (faces along y), then across y.
    for (lines, along, turned) in [(w, h, false), (h, w, true)] {
        let cell = |line: isize, k: isize| if turned { open(k, line) } else { open(line, k) };
        for line in 0..=lines {
            // The side the face looks to: -1, 1 or none.
            let side = |k: isize| match (cell(line - 1, k), cell(line, k)) {
                (true, false) => -1i8,
                (false, true) => 1,
                _ => 0,
            };
            let mut k = 0;
            while k < along {
                let s = side(k);
                let from = k;
                while k < along && side(k) == s {
                    k += 1;
                }
                if s == 0 {
                    continue;
                }
                let (u, a, b) = (line as f64 * c, from as f64 * c, k as f64 * c);
                let p = |v: f64, z: f64| if turned { [v, u, z] } else { [u, v, z] };
                let out = if turned {
                    [0.0, f64::from(s), 0.0]
                } else {
                    [f64::from(s), 0.0, 0.0]
                };
                let mut quad = |a: f64, b: f64, low: f64| {
                    if b - a > 1e-6 && WALL - low > 1e-6 {
                        layer.face(&[p(a, low), p(b, low), p(b, WALL), p(a, WALL)], out);
                    }
                };
                // Pieces from the floor, then what is left above each body.
                let mut pieces = vec![(a, b, 0.0f64)];
                for (x, y, top) in &cuts {
                    let (across, run) = if turned { (y, x) } else { (x, y) };
                    if u < across[0] || u > across[1] {
                        continue;
                    }
                    pieces = pieces
                        .into_iter()
                        .flat_map(|(a, b, low)| {
                            let (c0, c1) = (run[0].clamp(a, b), run[1].clamp(a, b));
                            if c1 > c0 {
                                vec![(a, c0, low), (c0, c1, low.max(*top)), (c1, b, low)]
                            } else {
                                vec![(a, b, low)]
                            }
                        })
                        .collect();
                }
                for (a, b, low) in pieces {
                    quad(a, b, low);
                }
            }
        }
    }
}

/// Turn the features of `doc` over the wall grid `base` into scene members.
/// `meshed` is false for a scene the grid holds by itself.
pub fn build(
    plan: Plan,
    base: &[u8],
    doc: &Value,
    start: [f64; 3],
    dock: Option<[f64; 3]>,
    robot: Chassis,
) -> Answer<Built> {
    let f = parse(plan, doc)?;
    let meshed = MESHED.iter().any(|k| {
        doc.get(*k)
            .is_some_and(|v| v.as_array().is_some_and(|a| !a.is_empty()))
    });
    if meshed && doc.get("drop").is_some() {
        return Err(bad(
            "drop",
            "a step edge cannot be combined with surfaces, thresholds, legs, overhangs or drops",
        )
        .hint("Give the drop as drops: [{\"rect\":[x0,y0,x1,y1]}]."));
    }
    let n = plan.width * plan.height;
    let mut out = Built {
        grid: base.to_vec(),
        no_go: vec![false; n],
        ..Built::default()
    };
    let open = |p: [f64; 2]| {
        let (i, j) = ((p[0] / plan.cell) as usize, (p[1] / plan.cell) as usize);
        i < plan.width && j < plan.height && !matches!(base[j * plan.width + i], b'#' | b'?')
    };

    // Areas the body cannot be in, by name.
    let mut blocked: Vec<(&str, Area)> = Vec::new();
    for s in &f.surfaces {
        out.marks.push((
            match s.material {
                "low_pile_carpet" => 'c',
                "dry_tile" | "wet_tile_mop" => 't',
                _ => 'm',
            },
            Area::Rect(s.rect),
        ));
    }
    for s in &f.strips {
        out.marks
            .push(('=', Area::Strip(s.from, s.to, s.width / 2.0)));
    }
    for s in &f.soft {
        let area = Area::Turned(s.at, [s.size[0] / 2.0, s.size[1] / 2.0], s.yaw);
        out.marks.push(('~', area));
        blocked.push(("a soft body", area));
        // Padding may touch a wall; a body set into one cannot settle.
        if (0..n).any(|i| {
            matches!(base[i], b'#')
                && Area::Turned(
                    s.at,
                    [s.size[0] / 2.0 - 0.08, s.size[1] / 2.0 - 0.08],
                    s.yaw,
                )
                .holds(plan.centre(i), 0.0)
        }) {
            return Err(bad("soft", "a body reaches more than 0.08 m into a wall"));
        }
    }
    for r in &f.drops {
        out.marks.push(('v', Area::Rect(*r)));
        blocked.push(("a drop", Area::Rect(*r)));
    }
    for o in &f.overhangs {
        out.marks.push(('n', Area::Rect(o.rect)));
        if o.clearance < robot.height_m {
            blocked.push(("a low overhang", Area::Rect(o.rect)));
        }
    }
    for l in &f.legs {
        let area = Area::Disc(l.at, l.radius);
        out.marks.push(('o', area));
        blocked.push(("a leg", area));
    }
    for g in &f.glass {
        let area = Area::Strip(g.from, g.to, g.width / 2.0);
        out.marks.push(('|', area));
        if g.bottom < robot.height_m {
            blocked.push(("a glass pane", area));
        }
    }
    for (what, area) in &blocked {
        if area.holds([start[0], start[1]], robot.radius_m) {
            return Err(bad(
                "start_pose",
                format!("the robot would start on or against {what}"),
            ));
        }
        if dock.is_some_and(|d| !matches!(area, Area::Turned(..)) && area.holds([d[0], d[1]], 0.0))
        {
            return Err(bad("dock", format!("the dock stands on {what}")));
        }
        for i in 0..n {
            out.no_go[i] |= area.holds(plan.centre(i), 0.0);
        }
    }
    // What the lidar plane meets counts as wall for the map's evaluation.
    for i in 0..n {
        let p = plan.centre(i);
        let low = f.overhangs.iter().any(|o| {
            o.clearance <= robot.scan_m
                && o.clearance + o.thickness >= robot.scan_m
                && Area::Rect(o.rect).holds(p, 0.0)
        });
        let leg = f
            .legs
            .iter()
            .any(|l| l.height >= robot.scan_m && Area::Disc(l.at, l.radius).holds(p, 0.0));
        if (low || leg) && out.grid[i] != b'?' {
            out.grid[i] = b'#';
        }
    }
    for l in &f.legs {
        // A leg thinner than a cell still marks the one it stands in.
        let (i, j) = (
            ((l.at[0] / plan.cell) as usize).min(plan.width - 1),
            ((l.at[1] / plan.cell) as usize).min(plan.height - 1),
        );
        if l.height >= robot.scan_m && open(l.at) {
            out.grid[j * plan.width + i] = b'#';
        }
    }

    if meshed {
        let (mut ground, mut obstacles) = (Layer::default(), Layer::default());
        floor(plan, &f, &mut ground);
        walls(plan, base, &f.soft, &mut obstacles);
        for s in &f.strips {
            let base = strip_outline(s.from, s.to, s.width / 2.0);
            let top = strip_outline(s.from, s.to, s.width / 2.0 - s.bevel);
            ground.prism(&base, &top, 0.0, s.height, false);
        }
        for s in f.surfaces.iter().filter(|s| s.height > 0.0) {
            let inner = [
                s.rect[0] + s.bevel,
                s.rect[1] + s.bevel,
                s.rect[2] - s.bevel,
                s.rect[3] - s.bevel,
            ];
            ground.prism(&corners(s.rect), &corners(inner), 0.0, s.height, false);
        }
        for l in &f.legs {
            let ring: Vec<[f64; 2]> = (0..12)
                .map(|i| {
                    let a = f64::from(i) * std::f64::consts::TAU / 12.0;
                    [l.at[0] + l.radius * a.cos(), l.at[1] + l.radius * a.sin()]
                })
                .collect();
            obstacles.prism(&ring, &ring, 0.0, l.height, false);
        }
        for o in &f.overhangs {
            obstacles.prism(
                &corners(o.rect),
                &corners(o.rect),
                o.clearance,
                o.clearance + o.thickness,
                true,
            );
        }
        let mut mesh = format!(
            "mesh1 {} {} {} {}\n",
            plan.width,
            plan.height,
            plan.cell,
            std::str::from_utf8(&out.grid).expect("ascii")
        );
        ground.text(&mut mesh);
        obstacles.text(&mut mesh);
        mesh.push_str("0\n");
        out.members.push(("mesh", "scene.mesh"));
        out.files.push(("scene.mesh", mesh));
    }
    let mut elements = String::new();
    let mut region = |material: &str, outline: [[f64; 2]; 4]| {
        let points: Vec<String> = outline.iter().flatten().map(f64::to_string).collect();
        elements.push_str(&format!(
            "<region surface=\"{material}\" polygon=\"{}\"/>\n",
            points.join(" ")
        ));
    };
    for s in &f.surfaces {
        region(s.material, corners(s.rect));
    }
    for s in &f.strips {
        if let Some(material) = s.material {
            region(material, strip_outline(s.from, s.to, s.width / 2.0));
        }
    }
    for Pane {
        from: [x, y],
        to: [x2, y2],
        bottom,
        height,
        width,
    } in &f.glass
    {
        elements.push_str(&format!("<glass x=\"{x}\" y=\"{y}\" x2=\"{x2}\" y2=\"{y2}\" bottom=\"{bottom}\" height=\"{height}\" width=\"{width}\"/>\n"));
    }
    if !elements.is_empty() {
        let head = format!(
            "<surface width=\"{}\" height=\"{}\" cell=\"{}\">\n",
            plan.width, plan.height, plan.cell
        );
        out.members.push(("surface", "surfaces.xml"));
        out.files
            .push(("surfaces.xml", format!("{head}{elements}</surface>\n")));
    }
    if !f.soft.is_empty() {
        let mut xml = String::from("<soft>\n");
        for s in &f.soft {
            let [w, d, h] = s.size;
            let [x, y] = s.at;
            let line = if s.sofa {
                format!(
                    "<upholstery center=\"{x} {y} {}\" size=\"{w} {d} {h}\" yaw=\"{}\"/>\n",
                    h / 2.0 + 0.001,
                    s.yaw
                )
            } else {
                format!("<sack center=\"{x} {y} {}\" size=\"{w} {d} {h}\" floor=\"0.001\" yaw=\"{}\"/>\n", h * 0.41, s.yaw)
            };
            xml.push_str(&line);
        }
        xml.push_str("</soft>\n");
        out.members.push(("soft", "furniture.xml"));
        out.files.push(("furniture.xml", xml));
    }
    // What the engine would refuse when the session starts is refused now.
    if !out.files.is_empty() {
        let file = |name: &str| out.files.iter().find(|f| f.0 == name).map(|f| f.1.as_str());
        let grid = std::str::from_utf8(&out.grid).expect("ascii");
        sweepersim_engine::host::check_scene_geometry(
            (plan.width, plan.height, plan.cell, grid),
            start,
            file("scene.mesh"),
            file("surfaces.xml"),
            file("furniture.xml"),
        )
        .map_err(|e| invalid(format!("The engine cannot build this scene: {e}")))?;
    }
    Ok(out)
}
