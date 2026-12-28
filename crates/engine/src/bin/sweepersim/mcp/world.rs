// SPDX-License-Identifier: Apache-2.0
//! What a scene holds beside its walls: floor materials, raised strips and
//! rugs, thin legs, low overhangs, drops and soft furniture. One form
//! describes it all; `scene_register` reads it and `sweepersim://scene/<id>.json`
//! writes it.
//!
//! The engine has all of this already, for scenes with a static mesh (see
//! docs/scene-format.md and docs/physics-models.md): a registered scene that needs more than
//! walls gets a mesh, floor regions and soft bodies generated here. A scene of
//! walls, a dock and soft bodies stays a grid scene.

use super::library::{invalid, Answer, Fail, DOCK};
use serde_json::{json, Map, Value};
use sweepersim_engine::host::RobotFacts;

/// Floor surfaces of the robot models' friction tables that a scene may name.
pub const MATERIALS: [&str; 6] = ["laminate_wood", "dry_tile", "wet_tile_mop", "low_pile_carpet", "metal", "concrete"];
/// Keys of the form, beside walls, start and dock.
pub const FEATURES: [&str; 8] = ["doors", "surfaces", "thresholds", "legs", "overhangs", "drops", "soft", "glass"];
/// Features that need a static mesh.
const MESHED: [&str; 5] = ["surfaces", "thresholds", "legs", "overhangs", "drops"];
/// Depth of the floor of a drop, and the height of walls, as a grid scene's.
const PIT: f64 = 0.18;
const WALL: f64 = 0.5;
/// A post that reaches above this is listed as a leg in the description of a
/// packaged scene.
const LEG_ABOVE_M: f64 = 0.088;
/// The floor mesh is cut at least this often, m.
const TILE: f64 = 1.0;
const MAX_ITEMS: usize = 256;

/// What of a robot decides which floor it can reach and what its scanner meets.
#[derive(Clone, Copy)]
pub struct Chassis {
    pub radius_m: f64,
    pub height_m: f64,
    /// The scanner's plane; the top of a robot without a scanner.
    pub scan_m: f64,
}

impl From<&RobotFacts> for Chassis {
    fn from(robot: &RobotFacts) -> Self {
        Self { radius_m: robot.radius_m, height_m: robot.height_m, scan_m: robot.scan_height_m.unwrap_or(robot.height_m) }
    }
}

pub const LEGEND: &str = "Metres and radians; x grows right, y grows up, z up. walls [x0,y0,x1,y1] solid to 0.5 m. doors [x0,y0,x1,y1] openings cut through walls (a closed door is a wall; no door moves). surfaces {rect:[x0,y0,x1,y1], material, height_m?, bevel_m?}: floor friction for the wheels, raised like a rug when height_m > 0; materials laminate_wood (the default floor), dry_tile, wet_tile_mop, low_pile_carpet, metal, concrete. thresholds {from:[x,y], to:[x,y], height_m, width_m?, bevel_m?, material?}: a bevelled solid strip the robot climbs or not (the S50 model is rated 0.02 m). legs {at:[x,y], radius_m, height_m?}: posts the lidar and bumper meet. overhangs {rect, clearance_m, thickness_m?}: a slab above the floor; the robot passes under a clearance above its height (the S50's is about 0.097 m). drops {rect}: no floor, 0.18 m deep, seen by the floor sensors. soft {kind: sofa|beanbag, at:[x,y], size_m?:[width,depth,height], yaw?}: padded bodies that give way (material values are estimates). glass {from:[x,y], to:[x,y], bottom_m?, height_m?, width_m?}: a pane the bumper meets and the lidar sees through, in and, head on, itself. start_pose and dock [x,y,yaw].";

/// Text marks of `sweepersim://scene/<id>`, painted in this order.
pub const MARKS: &str = "c carpet, t tile, m other floor material, = strip or threshold, ~ soft furniture, v drop, n overhang, o leg, | glass pane";

#[derive(Clone, Copy)]
pub enum Area {
    Rect([f64; 4]),
    /// Centre, half size and yaw.
    Turned([f64; 2], [f64; 2], f64),
    Disc([f64; 2], f64),
    /// From, to and half width.
    Strip([f64; 2], [f64; 2], f64),
}

impl Area {
    /// Whether `p` is inside, grown by `margin`.
    pub fn holds(&self, p: [f64; 2], margin: f64) -> bool {
        match *self {
            Area::Rect([x0, y0, x1, y1]) => p[0] >= x0 - margin && p[0] <= x1 + margin && p[1] >= y0 - margin && p[1] <= y1 + margin,
            Area::Turned(c, h, yaw) => {
                let (s, k) = yaw.sin_cos();
                let (dx, dy) = (p[0] - c[0], p[1] - c[1]);
                (k * dx + s * dy).abs() <= h[0] + margin && (k * dy - s * dx).abs() <= h[1] + margin
            }
            Area::Disc(c, r) => (p[0] - c[0]).hypot(p[1] - c[1]) <= r + margin,
            Area::Strip(a, b, half) => {
                let (ex, ey) = (b[0] - a[0], b[1] - a[1]);
                let t = (((p[0] - a[0]) * ex + (p[1] - a[1]) * ey) / (ex * ex + ey * ey)).clamp(0.0, 1.0);
                (a[0] + t * ex - p[0]).hypot(a[1] + t * ey - p[1]) <= half + margin
            }
        }
    }
}

struct Surface {
    rect: [f64; 4],
    material: &'static str,
    height: f64,
    bevel: f64,
}
struct Strip {
    from: [f64; 2],
    to: [f64; 2],
    height: f64,
    width: f64,
    bevel: f64,
    material: Option<&'static str>,
}
struct Leg {
    at: [f64; 2],
    radius: f64,
    height: f64,
}
struct Overhang {
    rect: [f64; 4],
    clearance: f64,
    thickness: f64,
}
struct Pane {
    from: [f64; 2],
    to: [f64; 2],
    bottom: f64,
    height: f64,
    width: f64,
}
struct Soft {
    sofa: bool,
    at: [f64; 2],
    size: [f64; 3],
    yaw: f64,
}

#[derive(Default)]
struct Features {
    surfaces: Vec<Surface>,
    strips: Vec<Strip>,
    legs: Vec<Leg>,
    overhangs: Vec<Overhang>,
    drops: Vec<[f64; 4]>,
    soft: Vec<Soft>,
    glass: Vec<Pane>,
}

/// What the features of a scene turn into.
#[derive(Default)]
pub struct Built {
    /// The grid with what the lidar meets marked as wall.
    pub grid: Vec<u8>,
    /// Cells with no floor to stand on or no room under what covers them.
    pub no_go: Vec<bool>,
    /// Extra members of the scene file and their files.
    pub members: Vec<(&'static str, &'static str)>,
    pub files: Vec<(&'static str, String)>,
    pub marks: Vec<(char, Area)>,
}

/// Width, height and cell size of the grid being built on.
#[derive(Clone, Copy)]
pub struct Plan {
    pub width: usize,
    pub height: usize,
    pub cell: f64,
}

impl Plan {
    fn size(&self) -> [f64; 2] {
        [self.width as f64 * self.cell, self.height as f64 * self.cell]
    }
    fn centre(&self, index: usize) -> [f64; 2] {
        [((index % self.width) as f64 + 0.5) * self.cell, ((index / self.width) as f64 + 0.5) * self.cell]
    }
}

fn bad(what: &str, why: impl std::fmt::Display) -> Fail {
    invalid(format!("scene {what}: {why}"))
}

/// The members of one item; any other member is an error.
fn item<'a>(value: &'a Value, what: &str, allowed: &[&str]) -> Answer<&'a Map<String, Value>> {
    let object = value.as_object().ok_or_else(|| bad(what, format!("is an object with {}", allowed.join(", "))))?;
    if object.keys().any(|k| !allowed.contains(&k.as_str())) {
        return Err(bad(what, "has a member the engine has no use for").hint(format!("It takes: {}.", allowed.join(", "))));
    }
    Ok(object)
}

fn number(object: &Map<String, Value>, what: &str, key: &str, range: (f64, f64), default: Option<f64>) -> Answer<f64> {
    match (object.get(key), default) {
        (None, Some(value)) => Ok(value),
        (value, _) => value
            .and_then(Value::as_f64)
            .filter(|v| (range.0..=range.1).contains(v))
            .ok_or_else(|| bad(what, format!("{key} must be {}..{}", range.0, range.1))),
    }
}

/// `N` numbers, nothing else.
pub fn numbers<const N: usize>(value: Option<&Value>) -> Option<[f64; N]> {
    let list = value?.as_array().filter(|a| a.len() == N)?;
    let mut out = [0.0; N];
    for (slot, v) in out.iter_mut().zip(list) {
        *slot = v.as_f64().filter(|v| v.is_finite())?;
    }
    Some(out)
}

fn point(plan: Plan, value: Option<&Value>, what: &str, key: &str) -> Answer<[f64; 2]> {
    let [x, y] = numbers::<2>(value).ok_or_else(|| bad(what, format!("{key} is [x,y] in metres")))?;
    let [w, h] = plan.size();
    if !(0.0..=w).contains(&x) || !(0.0..=h).contains(&y) {
        return Err(bad(what, format!("{key} lies outside the scene ({w} x {h} m)")));
    }
    Ok([x, y])
}

/// `[x0,y0,x1,y1]` inside the scene, corners in order.
pub fn rect(plan: Plan, value: Option<&Value>, what: &str) -> Answer<[f64; 4]> {
    let [x0, y0, x1, y1] = numbers::<4>(value).ok_or_else(|| bad(what, "a rectangle is [x0,y0,x1,y1] in metres"))?;
    let r = [x0.min(x1), y0.min(y1), x0.max(x1), y0.max(y1)];
    let [w, h] = plan.size();
    if r[0] < -1e-9 || r[1] < -1e-9 || r[2] > w + 1e-9 || r[3] > h + 1e-9 {
        return Err(bad(what, format!("the rectangle leaves the scene ({w} x {h} m)")));
    }
    Ok(r)
}

fn solid_rect(plan: Plan, value: Option<&Value>, what: &str) -> Answer<[f64; 4]> {
    let r = rect(plan, value, what)?;
    if r[2] - r[0] < 0.01 || r[3] - r[1] < 0.01 {
        return Err(bad(what, "the rectangle must be at least 0.01 m in x and y"));
    }
    Ok(r)
}

fn material(object: &Map<String, Value>, what: &str, default: Option<&'static str>) -> Answer<Option<&'static str>> {
    let Some(value) = object.get("material") else { return Ok(default) };
    MATERIALS.into_iter().find(|m| *value == *m).map(Some).ok_or_else(|| {
        bad(what, "the engine has no such floor material").hint(format!("Materials: {}.", MATERIALS.join(", ")))
    })
}

fn list<'a>(doc: &'a Value, key: &str) -> Answer<&'a [Value]> {
    match doc.get(key) {
        None => Ok(&[]),
        Some(Value::Array(items)) if items.len() <= MAX_ITEMS => Ok(items),
        Some(_) => Err(bad(key, format!("is a list of at most {MAX_ITEMS} items"))),
    }
}

fn parse(plan: Plan, doc: &Value) -> Answer<Features> {
    let mut out = Features::default();
    for v in list(doc, "surfaces")? {
        let what = "surfaces";
        let o = item(v, what, &["rect", "material", "height_m", "bevel_m"])?;
        let rect = solid_rect(plan, o.get("rect"), what)?;
        let material = material(o, what, Some("low_pile_carpet"))?.expect("defaulted");
        let height = number(o, what, "height_m", (0.0, 0.03), Some(0.0))?;
        if height == 0.0 && o.contains_key("bevel_m") {
            return Err(bad(what, "bevel_m needs height_m above 0"));
        }
        let narrow = (rect[2] - rect[0]).min(rect[3] - rect[1]);
        let bevel = number(o, what, "bevel_m", (0.001, 0.2), Some(0.02f64.min(narrow / 4.0)))?;
        if height > 0.0 && 2.0 * bevel >= narrow {
            return Err(bad(what, "the two bevels leave no flat top"));
        }
        out.surfaces.push(Surface { rect, material, height, bevel });
    }
    for v in list(doc, "thresholds")? {
        let what = "thresholds";
        let o = item(v, what, &["from", "to", "height_m", "width_m", "bevel_m", "material"])?;
        let from = point(plan, o.get("from"), what, "from")?;
        let to = point(plan, o.get("to"), what, "to")?;
        if (to[0] - from[0]).hypot(to[1] - from[1]) < 0.02 {
            return Err(bad(what, "from and to are less than 0.02 m apart"));
        }
        let height = number(o, what, "height_m", (0.001, 0.05), None)?;
        let width = number(o, what, "width_m", (0.01, 0.5), Some(0.035))?;
        let bevel = number(o, what, "bevel_m", (0.001, 0.2), Some(width * 0.3))?;
        if 2.0 * bevel >= width {
            return Err(bad(what, "the two bevels leave no flat top"));
        }
        out.strips.push(Strip { from, to, height, width, bevel, material: material(o, what, None)? });
    }
    for v in list(doc, "legs")? {
        let what = "legs";
        let o = item(v, what, &["at", "radius_m", "height_m"])?;
        out.legs.push(Leg {
            at: point(plan, o.get("at"), what, "at")?,
            radius: number(o, what, "radius_m", (0.004, 0.15), None)?,
            height: number(o, what, "height_m", (0.02, 2.0), Some(0.4))?,
        });
    }
    for v in list(doc, "overhangs")? {
        let what = "overhangs";
        let o = item(v, what, &["rect", "clearance_m", "thickness_m"])?;
        out.overhangs.push(Overhang {
            rect: solid_rect(plan, o.get("rect"), what)?,
            clearance: number(o, what, "clearance_m", (0.02, 1.0), None)?,
            thickness: number(o, what, "thickness_m", (0.005, 1.0), Some(0.02))?,
        });
    }
    for v in list(doc, "drops")? {
        let o = item(v, "drops", &["rect"])?;
        let r = solid_rect(plan, o.get("rect"), "drops")?;
        out.drops.push(r);
    }
    for v in list(doc, "soft")? {
        let what = "soft";
        let o = item(v, what, &["kind", "at", "size_m", "yaw"])?;
        let sofa = match o.get("kind").and_then(Value::as_str) {
            Some("sofa") => true,
            Some("beanbag") => false,
            _ => return Err(bad(what, "kind is sofa or beanbag: the engine has no other soft body")),
        };
        let size = match o.get("size_m") {
            None if sofa => [2.05, 1.05, 0.37],
            None => [1.06, 1.02, 0.65],
            value => numbers::<3>(value)
                .filter(|s| s.iter().all(|v| (0.1..=5.0).contains(v)))
                .ok_or_else(|| bad(what, "size_m is [width,depth,height], each 0.1..5"))?,
        };
        out.soft.push(Soft {
            sofa,
            at: point(plan, o.get("at"), what, "at")?,
            size,
            yaw: number(o, what, "yaw", (-std::f64::consts::TAU, std::f64::consts::TAU), Some(0.0))?,
        });
    }
    for v in list(doc, "glass")? {
        let what = "glass";
        let o = item(v, what, &["from", "to", "bottom_m", "height_m", "width_m"])?;
        let from = point(plan, o.get("from"), what, "from")?;
        let to = point(plan, o.get("to"), what, "to")?;
        if (to[0] - from[0]).hypot(to[1] - from[1]) < 0.02 {
            return Err(bad(what, "from and to are less than 0.02 m apart"));
        }
        out.glass.push(Pane {
            from,
            to,
            bottom: number(o, what, "bottom_m", (0.0, 1.0), Some(0.0))?,
            height: number(o, what, "height_m", (0.02, 2.5), Some(WALL))?,
            width: number(o, what, "width_m", (0.003, 0.1), Some(0.008))?,
        });
    }
    Ok(out)
}

/// The triangles of one mesh layer.
#[derive(Default)]
struct Layer(Vec<[[f64; 3]; 3]>);

impl Layer {
    /// A flat convex face whose normal points to the side of `out`.
    fn face(&mut self, corners: &[[f64; 3]], out: [f64; 3]) {
        let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
        let (u, v) = (sub(corners[1], corners[0]), sub(corners[2], corners[0]));
        let normal = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        let flip = normal[0] * out[0] + normal[1] * out[1] + normal[2] * out[2] < 0.0;
        for i in 1..corners.len() - 1 {
            let (a, b) = if flip { (corners[i + 1], corners[i]) } else { (corners[i], corners[i + 1]) };
            self.0.push([corners[0], a, b]);
        }
    }

    /// The faces of a convex solid, turned outwards.
    fn solid(&mut self, faces: &[Vec<[f64; 3]>]) {
        let all: Vec<[f64; 3]> = faces.iter().flatten().copied().collect();
        let mean = |k: usize, of: &[[f64; 3]]| of.iter().map(|p| p[k]).sum::<f64>() / of.len() as f64;
        let middle = [mean(0, &all), mean(1, &all), mean(2, &all)];
        for face in faces {
            self.face(face, [mean(0, face) - middle[0], mean(1, face) - middle[1], mean(2, face) - middle[2]]);
        }
    }

    /// A prism from a plan outline at `low` to another at `high`.
    fn prism(&mut self, base: &[[f64; 2]], top: &[[f64; 2]], low: f64, high: f64, bottom: bool) {
        let n = base.len();
        let at = |p: [f64; 2], z: f64| [p[0], p[1], z];
        let mut faces = vec![top.iter().map(|p| at(*p, high)).collect::<Vec<_>>()];
        for i in 0..n {
            let j = (i + 1) % n;
            faces.push(vec![at(base[i], low), at(base[j], low), at(top[j], high), at(top[i], high)]);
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
    let n = [-(to[1] - from[1]) / length * half, (to[0] - from[0]) / length * half];
    [[from[0] - n[0], from[1] - n[1]], [to[0] - n[0], to[1] - n[1]], [to[0] + n[0], to[1] + n[1]], [from[0] + n[0], from[1] + n[1]]]
}

/// The floor layer: a tensor grid of rectangles cut at every edge of a drop
/// or a surface, so that neighbours share their corners; the drops' floor and
/// sides.
fn floor(plan: Plan, f: &Features, layer: &mut Layer) {
    let [w, h] = plan.size();
    let cuts = |axis: usize, end: f64| {
        let mut v: Vec<f64> = (0..).map(|i| f64::from(i) * TILE).take_while(|v| *v < end).collect();
        v.push(end);
        for r in f.drops.iter().chain(f.surfaces.iter().filter(|s| s.height == 0.0).map(|s| &s.rect)) {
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
            let p = [(xs[k % nx] + xs[k % nx + 1]) / 2.0, (ys[k / nx] + ys[k / nx + 1]) / 2.0];
            f.drops.iter().any(|r| Area::Rect(*r).holds(p, 0.0))
        })
        .collect();
    let open = |i: isize, j: isize| i < 0 || j < 0 || i >= nx as isize || j >= ny as isize || !void[j as usize * nx + i as usize];
    for k in 0..nx * ny {
        let (i, j) = (k % nx, k / nx);
        let z = if void[k] { -PIT } else { 0.0 };
        let [x0, y0, x1, y1] = [xs[i], ys[j], xs[i + 1], ys[j + 1]];
        layer.face(&[[x0, y0, z], [x1, y0, z], [x1, y1, z], [x0, y1, z]], [0.0, 0.0, 1.0]);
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
                layer.face(&[[a[0], a[1], -PIT], [b[0], b[1], -PIT], [b[0], b[1], 0.0], [a[0], a[1], 0.0]], out);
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
            ([s.at[0] - rx, s.at[0] + rx], [s.at[1] - ry, s.at[1] + ry], h + 0.005)
        })
        .collect();
    let (w, h, c) = (plan.width as isize, plan.height as isize, plan.cell);
    let open = |i: isize, j: isize| i >= 0 && j >= 0 && i < w && j < h && !matches!(grid[(j * w + i) as usize], b'#' | b'?');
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
                let out = if turned { [0.0, f64::from(s), 0.0] } else { [f64::from(s), 0.0, 0.0] };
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
pub fn build(plan: Plan, base: &[u8], doc: &Value, start: [f64; 3], dock: Option<[f64; 3]>, robot: Chassis) -> Answer<Built> {
    let f = parse(plan, doc)?;
    let meshed = MESHED.iter().any(|k| doc.get(*k).is_some_and(|v| v.as_array().is_some_and(|a| !a.is_empty())));
    if meshed && doc.get("drop").is_some() {
        return Err(bad("drop", "a step edge cannot be combined with surfaces, thresholds, legs, overhangs or drops")
            .hint("Give the drop as drops: [{\"rect\":[x0,y0,x1,y1]}]."));
    }
    let n = plan.width * plan.height;
    let mut out = Built { grid: base.to_vec(), no_go: vec![false; n], ..Built::default() };
    let open = |p: [f64; 2]| {
        let (i, j) = ((p[0] / plan.cell) as usize, (p[1] / plan.cell) as usize);
        i < plan.width && j < plan.height && !matches!(base[j * plan.width + i], b'#' | b'?')
    };

    // Areas the body cannot be in, by name.
    let mut blocked: Vec<(&str, Area)> = Vec::new();
    for s in &f.surfaces {
        out.marks.push((match s.material { "low_pile_carpet" => 'c', "dry_tile" | "wet_tile_mop" => 't', _ => 'm' }, Area::Rect(s.rect)));
    }
    for s in &f.strips {
        out.marks.push(('=', Area::Strip(s.from, s.to, s.width / 2.0)));
    }
    for s in &f.soft {
        let area = Area::Turned(s.at, [s.size[0] / 2.0, s.size[1] / 2.0], s.yaw);
        out.marks.push(('~', area));
        blocked.push(("a soft body", area));
        // Padding may touch a wall; a body set into one cannot settle.
        if (0..n).any(|i| matches!(base[i], b'#') && Area::Turned(s.at, [s.size[0] / 2.0 - 0.08, s.size[1] / 2.0 - 0.08], s.yaw).holds(plan.centre(i), 0.0)) {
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
            return Err(bad("start_pose", format!("the robot would start on or against {what}")));
        }
        if dock.is_some_and(|d| !matches!(area, Area::Turned(..)) && area.holds([d[0], d[1]], 0.0)) {
            return Err(bad("dock", format!("the dock stands on {what}")));
        }
        for i in 0..n {
            out.no_go[i] |= area.holds(plan.centre(i), 0.0);
        }
    }
    // What the lidar plane meets counts as wall for the map's evaluation.
    for i in 0..n {
        let p = plan.centre(i);
        let low = f.overhangs.iter().any(|o| o.clearance <= robot.scan_m && o.clearance + o.thickness >= robot.scan_m && Area::Rect(o.rect).holds(p, 0.0));
        let leg = f.legs.iter().any(|l| l.height >= robot.scan_m && Area::Disc(l.at, l.radius).holds(p, 0.0));
        if (low || leg) && out.grid[i] != b'?' {
            out.grid[i] = b'#';
        }
    }
    for l in &f.legs {
        // A leg thinner than a cell still marks the one it stands in.
        let (i, j) = (((l.at[0] / plan.cell) as usize).min(plan.width - 1), ((l.at[1] / plan.cell) as usize).min(plan.height - 1));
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
            let inner = [s.rect[0] + s.bevel, s.rect[1] + s.bevel, s.rect[2] - s.bevel, s.rect[3] - s.bevel];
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
            obstacles.prism(&corners(o.rect), &corners(o.rect), o.clearance, o.clearance + o.thickness, true);
        }
        let mut mesh = format!("mesh1 {} {} {} {}\n", plan.width, plan.height, plan.cell, std::str::from_utf8(&out.grid).expect("ascii"));
        ground.text(&mut mesh);
        obstacles.text(&mut mesh);
        mesh.push_str("0\n");
        out.members.push(("mesh", "scene.mesh"));
        out.files.push(("scene.mesh", mesh));
    }
    let mut elements = String::new();
    let mut region = |material: &str, outline: [[f64; 2]; 4]| {
        let points: Vec<String> = outline.iter().flatten().map(f64::to_string).collect();
        elements.push_str(&format!("<region surface=\"{material}\" polygon=\"{}\"/>\n", points.join(" ")));
    };
    for s in &f.surfaces {
        region(s.material, corners(s.rect));
    }
    for s in &f.strips {
        if let Some(material) = s.material {
            region(material, strip_outline(s.from, s.to, s.width / 2.0));
        }
    }
    for Pane { from: [x, y], to: [x2, y2], bottom, height, width } in &f.glass {
        elements.push_str(&format!("<glass x=\"{x}\" y=\"{y}\" x2=\"{x2}\" y2=\"{y2}\" bottom=\"{bottom}\" height=\"{height}\" width=\"{width}\"/>\n"));
    }
    if !elements.is_empty() {
        let head = format!("<surface width=\"{}\" height=\"{}\" cell=\"{}\">\n", plan.width, plan.height, plan.cell);
        out.members.push(("surface", "surfaces.xml"));
        out.files.push(("surfaces.xml", format!("{head}{elements}</surface>\n")));
    }
    if !f.soft.is_empty() {
        let mut xml = String::from("<soft>\n");
        for s in &f.soft {
            let [w, d, h] = s.size;
            let [x, y] = s.at;
            let line = if s.sofa {
                format!("<upholstery center=\"{x} {y} {}\" size=\"{w} {d} {h}\" yaw=\"{}\"/>\n", h / 2.0 + 0.001, s.yaw)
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

/// Rectangles of cells that together are the cells `wanted` picks, as
/// `[i0, j0, i1, j1]` with the end inside.
fn cover(plan: Plan, mut wanted: Vec<bool>) -> Vec<[usize; 4]> {
    let w = plan.width;
    let mut out = Vec::new();
    for j in 0..plan.height {
        for i in 0..w {
            if !wanted[j * w + i] {
                continue;
            }
            let mut i1 = i;
            while i1 + 1 < w && wanted[j * w + i1 + 1] {
                i1 += 1;
            }
            let mut j1 = j;
            while j1 + 1 < plan.height && (i..=i1).all(|x| wanted[(j1 + 1) * w + x]) {
                j1 += 1;
            }
            for y in j..=j1 {
                wanted[y * w + i..=y * w + i1].fill(false);
            }
            out.push([i, j, i1, j1]);
        }
    }
    out
}

/// A round figure for the wire.
fn mm(v: f64) -> f64 {
    (v * 1e4).round() / 1e4
}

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
        let n: usize = lines.next().and_then(|l| l.trim().parse().ok()).unwrap_or(0);
        (0..n)
            .filter_map(|_| {
                let v: Vec<f64> = lines.next()?.split_whitespace().filter_map(|w| w.parse().ok()).collect();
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
            *ids.entry(p.map(|v| (v * 1e4).round() as i64)).or_insert_with(|| {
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
pub fn describe(plan: Plan, grid: &[u8], start: [f64; 3], dock: Option<[f64; 3]>, files: &Packaged) -> (Value, Vec<(char, Area)>) {
    let [w, h] = plan.size();
    let closed: Vec<bool> = grid.iter().map(|c| matches!(c, b'#' | b'?')).collect();
    let centre = |i: usize| mm((i as f64 + 0.5) * plan.cell);
    let walls: Vec<Value> = cover(plan, closed).into_iter().map(|[i0, j0, i1, j1]| json!([centre(i0), centre(j0), centre(i1), centre(j1)])).collect();
    let (mut surfaces, mut strips, mut legs, mut overhangs, mut drops, mut soft) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let mut marks = Vec::new();

    if let Some([ax, ay, bx, by]) = numbers::<4>(files.doc.get("drop")).filter(|_| files.mesh.is_none()) {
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
    if let Some(xml) = files.surfaces.and_then(|x| roxmltree::Document::parse(x).ok()) {
        for node in xml.root_element().children().filter(|n| n.has_tag_name("region")) {
            let material = node.attribute("surface").unwrap_or("").to_owned();
            let p: Vec<f64> = node.attribute("polygon").unwrap_or("").split_whitespace().filter_map(|v| v.parse().ok()).collect();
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
                for q in floor.iter().flatten().filter(|q| Area::Rect(bounds).holds([q[0], q[1]], 0.02)) {
                    grow(&mut z, *q);
                }
                let height = mm(z.1[2] - z.0[2]);
                let (dx, dy) = (bounds[2] - bounds[0], bounds[3] - bounds[1]);
                if (0.001..=0.05).contains(&height) && dx.min(dy) <= 0.5 {
                    let (mx, my) = (mm((bounds[0] + bounds[2]) / 2.0), mm((bounds[1] + bounds[3]) / 2.0));
                    let (from, to) = if dx >= dy { ([bounds[0], my], [bounds[2], my]) } else { ([mx, bounds[1]], [mx, bounds[3]]) };
                    let width = mm(dx.min(dy)).max(0.01);
                    strips.push(json!({"from":from,"to":to,"height_m":height,"width_m":width,"material":"metal"}));
                    marks.push(('=', Area::Strip(from, to, width / 2.0)));
                    continue;
                }
            }
            let mark = match material.as_str() { "low_pile_carpet" => 'c', "dry_tile" => 't', _ => 'm' };
            let rectangle = outline.len() == 4
                && outline.iter().all(|q| (q[0] == bounds[0] || q[0] == bounds[2]) && (q[1] == bounds[1] || q[1] == bounds[3]));
            let rects = if rectangle {
                vec![bounds]
            } else {
                // Other outlines, to the grid's cells.
                let region = inside_outline(&outline);
                let inside = (0..plan.width * plan.height).map(|i| region(plan.centre(i))).collect();
                let edge = |i: usize| mm(i as f64 * plan.cell);
                cover(plan, inside).into_iter().map(|[i0, j0, i1, j1]| [edge(i0), edge(j0), edge(i1 + 1), edge(j1 + 1)]).collect()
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
            let read = |key: &str| -> Vec<f64> { node.attribute(key).unwrap_or("").split_whitespace().filter_map(|v| v.parse().ok()).collect() };
            let (c, s) = (read("center"), read("size"));
            if c.len() != 3 || s.len() != 3 {
                continue;
            }
            let yaw = read("yaw").first().copied().unwrap_or(0.0);
            let kind = if node.has_tag_name("sack") { "beanbag" } else { "sofa" };
            soft.push(json!({"kind":kind,"at":[c[0], c[1]],"size_m":s,"yaw":yaw}));
            marks.push(('~', Area::Turned([c[0], c[1]], [s[0] / 2.0, s[1] / 2.0], yaw)));
        }
    }
    // Parts inside a soft body are its frame: the body stands for them.
    let bodies: Vec<(Area, f64)> = soft
        .iter()
        .filter_map(|s: &Value| {
            let (at, size) = (numbers::<2>(s.get("at"))?, numbers::<3>(s.get("size_m"))?);
            Some((Area::Turned(at, [size[0] / 2.0, size[1] / 2.0], s["yaw"].as_f64()?), size[2]))
        })
        .collect();
    let in_body = |low: [f64; 3], high: [f64; 3]| {
        bodies.iter().any(|(area, top)| {
            // Points of the part's bounds, 2 cm apart.
            let steps = |a: f64, b: f64| ((b - a) / 0.02).ceil().max(1.0) as usize;
            let (nx, ny) = (steps(low[0], high[0]), steps(low[1], high[1]));
            low[2] <= *top + 0.002
                && (0..=nx).any(|i| (0..=ny).any(|j| {
                    let p = [low[0] + (high[0] - low[0]) * i as f64 / nx as f64, low[1] + (high[1] - low[1]) * j as f64 / ny as f64];
                    area.holds(p, 0.01)
                }))
        })
    };
    let mut seen: Vec<[f64; 2]> = Vec::new();
    for (low, high) in parts(&obstacles).into_iter().filter(|(low, high)| !in_body(*low, *high)) {
        let (dx, dy) = (high[0] - low[0], high[1] - low[1]);
        let at = [mm((low[0] + high[0]) / 2.0), mm((low[1] + high[1]) / 2.0)];
        if low[2] < 0.02 && high[2] > LEG_ABOVE_M && dx < 0.09 && dy < 0.09 && dx.min(dy) > 0.008 {
            if seen.iter().all(|p| (p[0] - at[0]).hypot(p[1] - at[1]) > 0.04) {
                seen.push(at);
                let radius = mm((dx.max(dy) / 2.0).max(0.004));
                legs.push(json!({"at":at,"radius_m":radius,"height_m":mm(high[2].min(2.0))}));
                marks.push(('o', Area::Disc(at, radius)));
            }
        } else if (0.02..=0.2).contains(&low[2]) && dx >= 0.2 && dy >= 0.2 {
            let r = [mm(low[0].max(0.0)), mm(low[1].max(0.0)), mm(high[0].min(w)), mm(high[1].min(h))];
            overhangs.push(json!({"rect":r,"clearance_m":mm(low[2]),"thickness_m":mm((high[2] - low[2]).clamp(0.005, 1.0))}));
            marks.push(('n', Area::Rect(r)));
        }
    }
    let mut form = json!({"width_m":mm(w),"height_m":mm(h),"cell_m":plan.cell,"walls":walls,"start_pose":start});
    if let Some(dock) = dock {
        form["dock"] = json!(dock);
    }
    for (key, items) in [("surfaces", surfaces), ("thresholds", strips), ("legs", legs), ("overhangs", overhangs), ("drops", drops), ("soft", soft)] {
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
            inside ^ ((a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]))
        })
    }
}

/// The stock dock as a scene file member.
pub fn dock_file() -> (&'static str, String) {
    ("dock.sdf", DOCK.to_owned())
}
