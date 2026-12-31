// SPDX-License-Identifier: Apache-2.0
//! A packaged scene's files told back in the form `scene_register` takes.

use super::*;

/// A post that reaches above this is listed as a leg in the description of a
/// packaged scene.
const LEG_ABOVE_M: f64 = 0.088;

/// The files of a packaged scene, as far as it has them.
pub struct Packaged<'a> {
    pub doc: &'a Value,
    pub mesh: Option<&'a str>,
    pub surfaces: Option<&'a str>,
    pub soft: Option<&'a str>,
}

/// Low and high corner of a set of points.
type Bounds = ([f64; 3], [f64; 3]);

fn grow(b: &mut Bounds, p: [f64; 3]) {
    for k in 0..3 {
        b.0[k] = b.0[k].min(p[k]);
        b.1[k] = b.1[k].max(p[k]);
    }
}

const EMPTY: Bounds = ([f64::MAX; 3], [f64::MIN; 3]);

/// The floor and obstacle triangles of a mesh file.
fn mesh_layers(text: &str) -> [Vec<[[f64; 3]; 3]>; 2] {
    let mut lines = text.lines().skip(1);
    let mut layer = || {
        let n: usize = lines
            .next()
            .and_then(|l| l.trim().parse().ok())
            .unwrap_or(0);
        (0..n)
            .filter_map(|_| {
                let v: Vec<f64> = lines
                    .next()?
                    .split_whitespace()
                    .filter_map(|w| w.parse().ok())
                    .collect();
                (v.len() == 9).then(|| [[v[0], v[1], v[2]], [v[3], v[4], v[5]], [v[6], v[7], v[8]]])
            })
            .collect()
    };
    let floor = layer();
    [floor, layer()]
}

/// The bounds of each connected part of a triangle soup.
fn parts(triangles: &[[[f64; 3]; 3]]) -> Vec<Bounds> {
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let mut ids = std::collections::BTreeMap::new();
    let mut parent: Vec<usize> = Vec::new();
    let mut points = Vec::new();
    let mut corners_of = Vec::new();
    for t in triangles {
        let found = t.map(|p| {
            *ids.entry(p.map(|v| (v * 1e4).round() as i64))
                .or_insert_with(|| {
                    parent.push(parent.len());
                    points.push(p);
                    parent.len() - 1
                })
        });
        corners_of.push(found);
    }
    for [a, b, c] in corners_of {
        for other in [b, c] {
            let (x, y) = (root(&mut parent, a), root(&mut parent, other));
            parent[y] = x;
        }
    }
    let mut out = std::collections::BTreeMap::new();
    for (i, p) in points.iter().enumerate() {
        grow(out.entry(root(&mut parent, i)).or_insert(EMPTY), *p);
    }
    out.into_values().collect()
}

/// A packaged scene in the form `scene_register` takes, and its marks. The
/// built-in mesh is more detailed than the form: legs, overhangs and strips
/// are read from the mesh's parts and regions.
pub fn describe(
    plan: Plan,
    grid: &[u8],
    start: [f64; 3],
    dock: Option<[f64; 3]>,
    files: &Packaged,
) -> (Value, Vec<(char, Area)>) {
    let [w, h] = plan.size();
    let closed: Vec<bool> = grid.iter().map(|c| matches!(c, b'#' | b'?')).collect();
    let centre = |i: usize| mm((i as f64 + 0.5) * plan.cell);
    let walls: Vec<Value> = cover(plan, closed)
        .into_iter()
        .map(|[i0, j0, i1, j1]| json!([centre(i0), centre(j0), centre(i1), centre(j1)]))
        .collect();
    let (mut surfaces, mut strips, mut legs, mut overhangs, mut drops, mut soft) = (
        Vec::new(),
        Vec::new(),
        Vec::new(),
        Vec::new(),
        Vec::new(),
        Vec::new(),
    );
    let mut marks = Vec::new();

    if let Some([ax, ay, bx, by]) =
        numbers::<4>(files.doc.get("drop")).filter(|_| files.mesh.is_none())
    {
        // The floor is missing for 0.3 m to the right of A to B.
        let length = (bx - ax).hypot(by - ay);
        let n = [(by - ay) / length * 0.3, -(bx - ax) / length * 0.3];
        let r = [
            mm(ax.min(bx).min(ax + n[0]).min(bx + n[0]).max(0.0)),
            mm(ay.min(by).min(ay + n[1]).min(by + n[1]).max(0.0)),
            mm(ax.max(bx).max(ax + n[0]).max(bx + n[0]).min(w)),
            mm(ay.max(by).max(ay + n[1]).max(by + n[1]).min(h)),
        ];
        drops.push(json!({"rect":r}));
        marks.push(('v', Area::Rect(r)));
    }
    let [floor, obstacles] = files.mesh.map(mesh_layers).unwrap_or_default();
    if let Some(xml) = files
        .surfaces
        .and_then(|x| roxmltree::Document::parse(x).ok())
    {
        for node in xml
            .root_element()
            .children()
            .filter(|n| n.has_tag_name("region"))
        {
            let material = node.attribute("surface").unwrap_or("").to_owned();
            let p: Vec<f64> = node
                .attribute("polygon")
                .unwrap_or("")
                .split_whitespace()
                .filter_map(|v| v.parse().ok())
                .collect();
            let outline: Vec<[f64; 2]> = p.chunks_exact(2).map(|c| [c[0], c[1]]).collect();
            if outline.len() < 3 {
                continue;
            }
            let mut b = EMPTY;
            for q in &outline {
                grow(&mut b, [q[0], q[1], 0.0]);
            }
            let bounds = [b.0[0], b.0[1], b.1[0], b.1[1]];
            // Aluminium profiles are strips; how high, the mesh says.
            if material == "metal" {
                let mut z = EMPTY;
                for q in floor
                    .iter()
                    .flatten()
                    .filter(|q| Area::Rect(bounds).holds([q[0], q[1]], 0.02))
                {
                    grow(&mut z, *q);
                }
                let height = mm(z.1[2] - z.0[2]);
                let (dx, dy) = (bounds[2] - bounds[0], bounds[3] - bounds[1]);
                if (0.001..=0.05).contains(&height) && dx.min(dy) <= 0.5 {
                    let (mx, my) = (
                        mm((bounds[0] + bounds[2]) / 2.0),
                        mm((bounds[1] + bounds[3]) / 2.0),
                    );
                    let (from, to) = if dx >= dy {
                        ([bounds[0], my], [bounds[2], my])
                    } else {
                        ([mx, bounds[1]], [mx, bounds[3]])
                    };
                    let width = mm(dx.min(dy)).max(0.01);
                    strips.push(json!({"from":from,"to":to,"height_m":height,"width_m":width,"material":"metal"}));
                    marks.push(('=', Area::Strip(from, to, width / 2.0)));
                    continue;
                }
            }
            let mark = match material.as_str() {
                "low_pile_carpet" => 'c',
                "dry_tile" => 't',
                _ => 'm',
            };
            let rectangle = outline.len() == 4
                && outline.iter().all(|q| {
                    (q[0] == bounds[0] || q[0] == bounds[2])
                        && (q[1] == bounds[1] || q[1] == bounds[3])
                });
            let rects = if rectangle {
                vec![bounds]
            } else {
                // Other outlines, to the grid's cells.
                let region = inside_outline(&outline);
                let inside = (0..plan.width * plan.height)
                    .map(|i| region(plan.centre(i)))
                    .collect();
                let edge = |i: usize| mm(i as f64 * plan.cell);
                cover(plan, inside)
                    .into_iter()
                    .map(|[i0, j0, i1, j1]| [edge(i0), edge(j0), edge(i1 + 1), edge(j1 + 1)])
                    .collect()
            };
            for r in rects {
                if r[2] - r[0] >= 0.01 && r[3] - r[1] >= 0.01 {
                    surfaces.push(json!({"rect":r,"material":material}));
                    // The default floor is not worth a mark.
                    if material != "laminate_wood" {
                        marks.push((mark, Area::Rect(r)));
                    }
                }
            }
        }
    }
    if let Some(xml) = files.soft.and_then(|x| roxmltree::Document::parse(x).ok()) {
        for node in xml.root_element().children().filter(|n| n.is_element()) {
            let read = |key: &str| -> Vec<f64> {
                node.attribute(key)
                    .unwrap_or("")
                    .split_whitespace()
                    .filter_map(|v| v.parse().ok())
                    .collect()
            };
            let (c, s) = (read("center"), read("size"));
            if c.len() != 3 || s.len() != 3 {
                continue;
            }
            let yaw = read("yaw").first().copied().unwrap_or(0.0);
            let kind = if node.has_tag_name("sack") {
                "beanbag"
            } else {
                "sofa"
            };
            soft.push(json!({"kind":kind,"at":[c[0], c[1]],"size_m":s,"yaw":yaw}));
            marks.push((
                '~',
                Area::Turned([c[0], c[1]], [s[0] / 2.0, s[1] / 2.0], yaw),
            ));
        }
    }
    // Parts inside a soft body are its frame: the body stands for them.
    let bodies: Vec<(Area, f64)> = soft
        .iter()
        .filter_map(|s: &Value| {
            let (at, size) = (numbers::<2>(s.get("at"))?, numbers::<3>(s.get("size_m"))?);
            Some((
                Area::Turned(at, [size[0] / 2.0, size[1] / 2.0], s["yaw"].as_f64()?),
                size[2],
            ))
        })
        .collect();
    let in_body = |low: [f64; 3], high: [f64; 3]| {
        bodies.iter().any(|(area, top)| {
            // Points of the part's bounds, 2 cm apart.
            let steps = |a: f64, b: f64| ((b - a) / 0.02).ceil().max(1.0) as usize;
            let (nx, ny) = (steps(low[0], high[0]), steps(low[1], high[1]));
            low[2] <= *top + 0.002
                && (0..=nx).any(|i| {
                    (0..=ny).any(|j| {
                        let p = [
                            low[0] + (high[0] - low[0]) * i as f64 / nx as f64,
                            low[1] + (high[1] - low[1]) * j as f64 / ny as f64,
                        ];
                        area.holds(p, 0.01)
                    })
                })
        })
    };
    let mut seen: Vec<[f64; 2]> = Vec::new();
    for (low, high) in parts(&obstacles)
        .into_iter()
        .filter(|(low, high)| !in_body(*low, *high))
    {
        let (dx, dy) = (high[0] - low[0], high[1] - low[1]);
        let at = [mm((low[0] + high[0]) / 2.0), mm((low[1] + high[1]) / 2.0)];
        if low[2] < 0.02 && high[2] > LEG_ABOVE_M && dx < 0.09 && dy < 0.09 && dx.min(dy) > 0.008 {
            if seen
                .iter()
                .all(|p| (p[0] - at[0]).hypot(p[1] - at[1]) > 0.04)
            {
                seen.push(at);
                let radius = mm((dx.max(dy) / 2.0).max(0.004));
                legs.push(json!({"at":at,"radius_m":radius,"height_m":mm(high[2].min(2.0))}));
                marks.push(('o', Area::Disc(at, radius)));
            }
        } else if (0.02..=0.2).contains(&low[2]) && dx >= 0.2 && dy >= 0.2 {
            let r = [
                mm(low[0].max(0.0)),
                mm(low[1].max(0.0)),
                mm(high[0].min(w)),
                mm(high[1].min(h)),
            ];
            overhangs.push(json!({"rect":r,"clearance_m":mm(low[2]),"thickness_m":mm((high[2] - low[2]).clamp(0.005, 1.0))}));
            marks.push(('n', Area::Rect(r)));
        }
    }
    let mut form = json!({"width_m":mm(w),"height_m":mm(h),"cell_m":plan.cell,"walls":walls,"start_pose":start});
    if let Some(dock) = dock {
        form["dock"] = json!(dock);
    }
    for (key, items) in [
        ("surfaces", surfaces),
        ("thresholds", strips),
        ("legs", legs),
        ("overhangs", overhangs),
        ("drops", drops),
        ("soft", soft),
    ] {
        if !items.is_empty() {
            form[key] = Value::Array(items);
        }
    }
    (form, marks)
}

/// Whether a point lies inside a polygon.
fn inside_outline(outline: &[[f64; 2]]) -> impl Fn([f64; 2]) -> bool + '_ {
    move |p| {
        let n = outline.len();
        (0..n).fold(false, |inside, i| {
            let (a, b) = (outline[i], outline[(i + 1) % n]);
            inside
                ^ ((a[1] > p[1]) != (b[1] > p[1])
                    && p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]))
        })
    }
}
