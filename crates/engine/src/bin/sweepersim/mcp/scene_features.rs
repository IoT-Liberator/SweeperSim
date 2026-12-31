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

use super::fail::{invalid, Answer, Fail};
use crate::scene::{Area, DOCK};
use serde_json::{json, Map, Value};
use sweepersim_engine::host::RobotFacts;

mod build;
mod describe;
pub use build::build;
pub use describe::{describe, Packaged};

/// Floor surfaces of the robot models' friction tables that a scene may name.
pub const MATERIALS: [&str; 6] = [
    "laminate_wood",
    "dry_tile",
    "wet_tile_mop",
    "low_pile_carpet",
    "metal",
    "concrete",
];
/// Keys of the form, beside walls, start and dock.
pub const FEATURES: [&str; 8] = [
    "doors",
    "surfaces",
    "thresholds",
    "legs",
    "overhangs",
    "drops",
    "soft",
    "glass",
];
/// Features that need a static mesh.
const MESHED: [&str; 5] = ["surfaces", "thresholds", "legs", "overhangs", "drops"];
/// Depth of the floor of a drop, and the height of walls, as a grid scene's.
const PIT: f64 = 0.18;
const WALL: f64 = 0.5;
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
        Self {
            radius_m: robot.radius_m,
            height_m: robot.height_m,
            scan_m: robot.scan_height_m.unwrap_or(robot.height_m),
        }
    }
}

pub const LEGEND: &str = "Metres and radians; x grows right, y grows up, z up. walls [x0,y0,x1,y1] solid to 0.5 m. doors [x0,y0,x1,y1] openings cut through walls (a closed door is a wall; no door moves). surfaces {rect:[x0,y0,x1,y1], material, height_m?, bevel_m?}: floor friction for the wheels, raised like a rug when height_m > 0; materials laminate_wood (the default floor), dry_tile, wet_tile_mop, low_pile_carpet, metal, concrete. thresholds {from:[x,y], to:[x,y], height_m, width_m?, bevel_m?, material?}: a bevelled solid strip the robot climbs or not (the S50 model is rated 0.02 m). legs {at:[x,y], radius_m, height_m?}: posts the lidar and bumper meet. overhangs {rect, clearance_m, thickness_m?}: a slab above the floor; the robot passes under a clearance above its height (the S50's is about 0.097 m). drops {rect}: no floor, 0.18 m deep, seen by the floor sensors. soft {kind: sofa|beanbag, at:[x,y], size_m?:[width,depth,height], yaw?}: padded bodies that give way (material values are estimates). glass {from:[x,y], to:[x,y], bottom_m?, height_m?, width_m?}: a pane the bumper meets and the lidar sees through, in and, head on, itself. start_pose and dock [x,y,yaw].";

/// Text marks of `sweepersim://scene/<id>`, painted in this order.
pub const MARKS: &str = "c carpet, t tile, m other floor material, = strip or threshold, ~ soft furniture, v drop, n overhang, o leg, | glass pane";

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
        [
            self.width as f64 * self.cell,
            self.height as f64 * self.cell,
        ]
    }
    fn centre(&self, index: usize) -> [f64; 2] {
        [
            ((index % self.width) as f64 + 0.5) * self.cell,
            ((index / self.width) as f64 + 0.5) * self.cell,
        ]
    }
}

fn bad(what: &str, why: impl std::fmt::Display) -> Fail {
    invalid(format!("scene {what}: {why}"))
}

/// The members of one item; any other member is an error.
fn item<'a>(value: &'a Value, what: &str, allowed: &[&str]) -> Answer<&'a Map<String, Value>> {
    let object = value
        .as_object()
        .ok_or_else(|| bad(what, format!("is an object with {}", allowed.join(", "))))?;
    if object.keys().any(|k| !allowed.contains(&k.as_str())) {
        return Err(bad(what, "has a member the engine has no use for")
            .hint(format!("It takes: {}.", allowed.join(", "))));
    }
    Ok(object)
}

fn number(
    object: &Map<String, Value>,
    what: &str,
    key: &str,
    range: (f64, f64),
    default: Option<f64>,
) -> Answer<f64> {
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
    let [x, y] =
        numbers::<2>(value).ok_or_else(|| bad(what, format!("{key} is [x,y] in metres")))?;
    let [w, h] = plan.size();
    if !(0.0..=w).contains(&x) || !(0.0..=h).contains(&y) {
        return Err(bad(
            what,
            format!("{key} lies outside the scene ({w} x {h} m)"),
        ));
    }
    Ok([x, y])
}

/// `[x0,y0,x1,y1]` inside the scene, corners in order.
pub fn rect(plan: Plan, value: Option<&Value>, what: &str) -> Answer<[f64; 4]> {
    let [x0, y0, x1, y1] =
        numbers::<4>(value).ok_or_else(|| bad(what, "a rectangle is [x0,y0,x1,y1] in metres"))?;
    let r = [x0.min(x1), y0.min(y1), x0.max(x1), y0.max(y1)];
    let [w, h] = plan.size();
    if r[0] < -1e-9 || r[1] < -1e-9 || r[2] > w + 1e-9 || r[3] > h + 1e-9 {
        return Err(bad(
            what,
            format!("the rectangle leaves the scene ({w} x {h} m)"),
        ));
    }
    Ok(r)
}

fn solid_rect(plan: Plan, value: Option<&Value>, what: &str) -> Answer<[f64; 4]> {
    let r = rect(plan, value, what)?;
    if r[2] - r[0] < 0.01 || r[3] - r[1] < 0.01 {
        return Err(bad(
            what,
            "the rectangle must be at least 0.01 m in x and y",
        ));
    }
    Ok(r)
}

fn material(
    object: &Map<String, Value>,
    what: &str,
    default: Option<&'static str>,
) -> Answer<Option<&'static str>> {
    let Some(value) = object.get("material") else {
        return Ok(default);
    };
    MATERIALS
        .into_iter()
        .find(|m| *value == *m)
        .map(Some)
        .ok_or_else(|| {
            bad(what, "the engine has no such floor material")
                .hint(format!("Materials: {}.", MATERIALS.join(", ")))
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
        let bevel = number(
            o,
            what,
            "bevel_m",
            (0.001, 0.2),
            Some(0.02f64.min(narrow / 4.0)),
        )?;
        if height > 0.0 && 2.0 * bevel >= narrow {
            return Err(bad(what, "the two bevels leave no flat top"));
        }
        out.surfaces.push(Surface {
            rect,
            material,
            height,
            bevel,
        });
    }
    for v in list(doc, "thresholds")? {
        let what = "thresholds";
        let o = item(
            v,
            what,
            &["from", "to", "height_m", "width_m", "bevel_m", "material"],
        )?;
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
        out.strips.push(Strip {
            from,
            to,
            height,
            width,
            bevel,
            material: material(o, what, None)?,
        });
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
            _ => {
                return Err(bad(
                    what,
                    "kind is sofa or beanbag: the engine has no other soft body",
                ))
            }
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
            yaw: number(
                o,
                what,
                "yaw",
                (-std::f64::consts::TAU, std::f64::consts::TAU),
                Some(0.0),
            )?,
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

/// The stock dock as a scene file member.
pub fn dock_file() -> (&'static str, String) {
    ("dock.sdf", DOCK.to_owned())
}
