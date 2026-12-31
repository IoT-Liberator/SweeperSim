// SPDX-License-Identifier: Apache-2.0
//! Optional wheel-scale relief, and floor regions with a surface of their
//! own (their friction, see `scene::geometry_files`). SI units in the same
//! frame as the lidar grid. See `docs/scene-format.md`.
use std::{f64::consts::TAU, path::Path};
use sweepersim_error::{Context, Error};

/// Distance from the robot within which the floor colliders track the upper
/// bound of the relief, m. See [`Surface::envelope`].
pub const ENVELOPE_RADIUS: f64 = 0.20;
/// Least vertical component of a floor face that the relief applies to:
/// within about 2.6° of level.
pub const LEVEL: f64 = 0.999;

fn finite(s: &str) -> Result<f64, Error> {
    s.parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
        .ok_or_else(|| Error::damaged(format!("invalid surface number {s}")))
}

/// An element of the file, read by its attributes.
#[derive(Clone, Copy)]
struct Element<'a, 'i>(roxmltree::Node<'a, 'i>);

impl Element<'_, '_> {
    fn number(&self, key: &str) -> Result<f64, Error> {
        finite(
            self.0
                .attribute(key)
                .ok_or_else(|| Error::damaged(format!("missing {key}")))?,
        )
    }

    fn positive(&self, key: &str) -> Result<f64, Error> {
        let value = self.number(key)?;
        if value > 0. {
            Ok(value)
        } else {
            Err(Error::damaged(format!("nonpositive {key}")))
        }
    }

    fn platform(&self, origin: [f64; 2]) -> Result<Platform, Error> {
        Ok(Platform {
            min: origin,
            max: [
                origin[0] + self.positive("width")?,
                origin[1] + self.positive("height")?,
            ],
            rise: self.positive("rise")?,
        })
    }

    fn rug(&self, origin: [f64; 2]) -> Result<Rug, Error> {
        Ok(Rug {
            origin,
            width: self.positive("width")?,
            height: self.positive("height")?,
            rise: self.positive("rise")?,
            edge: self.positive("edge")?,
            texture: self.number("texture")?,
        })
    }
}

struct Tile {
    origin: [f64; 2],
    dx: f64,
    dy: f64,
    stagger: f64,
    depth: f64,
    span: f64,
}

impl Tile {
    fn depression(&self, x: f64, y: f64) -> f64 {
        // Effective tread response across a joint, including the contact patch.
        let seam = |v: f64, p: f64| {
            let d = (v - p * (v / p).round()).abs();
            if d >= self.span / 2. {
                0.
            } else {
                0.5 + 0.5 * (TAU * d / self.span).cos()
            }
        };
        let row = (y - self.origin[1]) / self.dy;
        let shift = row.floor().rem_euclid(2.) * self.dx * self.stagger;
        let a = seam(x - self.origin[0] - shift, self.dx);
        let b = seam(y - self.origin[1], self.dy);
        self.depth * (a + b - a * b)
    }
}

struct Rug {
    origin: [f64; 2],
    width: f64,
    height: f64,
    rise: f64,
    edge: f64,
    texture: f64,
}
impl Rug {
    fn inside(&self, x: f64, y: f64) -> f64 {
        let u = x - self.origin[0];
        let v = y - self.origin[1];
        u.min(v).min(self.width - u).min(self.height - v)
    }
    fn height(&self, x: f64, y: f64) -> f64 {
        let t = (self.inside(x, y) / self.edge).clamp(0., 1.);
        // Spatial wavelengths, independent of clock, seed and travel direction.
        let pile = ((TAU * (11. * x + 7. * y)).sin()
            + 0.6 * (TAU * (5. * x - 16. * y)).sin()
            + 0.4 * (TAU * (21. * x + 13. * y)).sin())
            / 2.;
        t * t * (3. - 2. * t) * (self.rise + self.texture * pile)
    }
}

struct Platform {
    min: [f64; 2],
    max: [f64; 2],
    rise: f64,
}

/// How far outside its outline a floor triangle's corner may lie and still
/// belong to a [`Region`], m: the outline drawn on a slab's edge takes the
/// slab's risers.
pub const REGION_TOLERANCE: f64 = 0.001;

/// A region of the floor with a surface of its own: the name of an entry
/// of the robot model's `sim:floor_friction` table, and its outline in
/// plan, map metres (a rectangle is stored as its four corners). See
/// `scene::geometry_files` for the triangles it takes and `docs/scene-format.md`.
#[derive(Clone, Debug, PartialEq)]
pub struct Region {
    pub surface: String,
    pub outline: Vec<[f64; 2]>,
}

impl Region {
    /// Whether the plan point `p` lies inside the outline or within
    /// `tolerance` of its boundary.
    pub fn covers(&self, p: [f64; 2], tolerance: f64) -> bool {
        let n = self.outline.len();
        let mut inside = false;
        for i in 0..n {
            let (a, b) = (self.outline[i], self.outline[(i + 1) % n]);
            // Crossings of a ray towards +X.
            if (a[1] > p[1]) != (b[1] > p[1])
                && p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0])
            {
                inside = !inside;
            }
            // Distance to the edge a-b.
            let (ex, ey) = (b[0] - a[0], b[1] - a[1]);
            let t =
                (((p[0] - a[0]) * ex + (p[1] - a[1]) * ey) / (ex * ex + ey * ey)).clamp(0.0, 1.0);
            if (a[0] + t * ex - p[0]).hypot(a[1] + t * ey - p[1]) <= tolerance {
                return true;
            }
        }
        inside
    }

    fn parse(
        n: roxmltree::Node,
        finite: impl Fn(&str) -> Result<f64, Error>,
    ) -> Result<Self, Error> {
        let surface = n
            .attribute("surface")
            .filter(|s| !s.trim().is_empty())
            .ok_or_else(|| Error::damaged("region needs a surface name"))?;
        let outline: Vec<[f64; 2]> = match n.attribute("polygon") {
            Some(text) => {
                let p = text
                    .split_whitespace()
                    .map(&finite)
                    .collect::<Result<Vec<_>, _>>()?;
                if p.len() < 6 || p.len() % 2 != 0 {
                    return Err(Error::damaged(
                        "region polygon needs at least three x y pairs",
                    ));
                }
                p.chunks(2).map(|c| [c[0], c[1]]).collect()
            }
            None => {
                let get =
                    |k: &str| {
                        finite(n.attribute(k).ok_or_else(|| {
                            Error::damaged(format!("region needs a polygon or {k}"))
                        })?)
                    };
                let [x, y, w, h] = [get("x")?, get("y")?, get("width")?, get("height")?];
                if w <= 0. || h <= 0. {
                    return Err(Error::damaged("region needs a positive width and height"));
                }
                vec![[x, y], [x + w, y], [x + w, y + h], [x, y + h]]
            }
        };
        let area: f64 = (0..outline.len())
            .map(|i| {
                let (a, b) = (outline[i], outline[(i + 1) % outline.len()]);
                a[0] * b[1] - b[0] * a[1]
            })
            .sum();
        if area == 0. {
            return Err(Error::damaged("region outline encloses no area"));
        }
        Ok(Self {
            surface: surface.trim().to_string(),
            outline,
        })
    }
}

/// A pane of glass as the surface file has it.
#[derive(Clone, Copy, Debug)]
pub struct Pane {
    pub block: crate::physics::dynamics::Block,
    /// Share of the light a metre of the glass takes up or scatters, 1/m,
    /// beside what its faces reflect.
    pub extinction: f64,
}

impl Pane {
    /// Of a pane whose scene does not say: that of the one glazing measured
    /// with a scanner, an ordinary shower's.
    pub const EXTINCTION: f64 = 30.0;
}

/// The finishes a scene can name. What one does to a ray is the scanner's to
/// say, in its robot's description.
pub const FINISHES: [&str; 3] = ["black_gloss", "black_matt", "black_window"];

/// The name of [`FINISHES`] that `name` is.
pub(crate) fn finish_name(name: &str) -> Result<&'static str, Error> {
    FINISHES.into_iter().find(|&f| f == name).ok_or_else(|| {
        Error::damaged(format!(
            "unknown finish {name:?} (the finishes are {})",
            FINISHES.join(", ")
        ))
    })
}

/// A place in the scene whose surfaces have a finish.
#[derive(Clone, Copy, Debug)]
pub struct Finish {
    pub name: &'static str,
    pub block: crate::physics::dynamics::Block,
}

impl Finish {
    /// Whether the point `[x, y, z]` of the world lies in the block.
    pub fn holds(&self, [x, y, z]: [f64; 3]) -> bool {
        let b = &self.block;
        let (sin, cos) = b.yaw.sin_cos();
        let (dx, dy) = (x - b.center[0], y - b.center[1]);
        (cos * dx + sin * dy).abs() <= b.half[0]
            && (cos * dy - sin * dx).abs() <= b.half[1]
            && (z - b.center[2]).abs() <= b.half[2]
    }
}

pub struct Surface {
    platforms: Vec<Platform>,
    start: [f64; 3],
    sin: f64,
    cos: f64,
    grid: Vec<u8>,
    width: usize,
    cell: f64,
    tiles: [Option<Tile>; 10],
    // Each plane is zero on one side of the convex perimeter and -drop at the drain.
    planes: Vec<[f64; 3]>,
    /// Bounding box of the drain perimeter, map frame.
    drain_bounds: Option<[[f64; 2]; 2]>,
    rug: Option<Rug>,
    pub thresholds: Vec<(crate::physics::dynamics::Block, f64, bool)>,
    pub fixtures: Vec<crate::physics::dynamics::Block>,
    /// Panes of glass, standing on the finished floor. Neither relief nor
    /// walls: `scene::geometry_files` takes them out, for the scanner and the contacts.
    pub glass: Vec<Pane>,
    /// Finishes, seated as the panes are. They are no solids: `ground` takes
    /// them out, for the scanner.
    pub finishes: Vec<Finish>,
    /// Floor regions with a surface of their own, in file order. They are
    /// not relief: `scene::geometry_files` takes them out of the surface.
    pub regions: Vec<Region>,
}

impl Surface {
    /// Read a surface file for this grid, the world origin at the map pose
    /// `start`.
    pub fn load(
        path: &Path,
        w: usize,
        h: usize,
        cell: f64,
        grid: &str,
        start: [f64; 3],
    ) -> Result<Self, Error> {
        let xml = std::fs::read_to_string(path)
            .map_err(|e| Error::io(format!("surface {}: {e}", path.display()), e))?;
        Self::parse(&xml, w, h, cell, grid, start).context(format!("surface {}", path.display()))
    }

    /// Map-space extents of the platform solids, for furniture placement.
    pub(crate) fn platform_bounds(&self) -> impl Iterator<Item = ([f64; 2], [f64; 2], f64)> + '_ {
        self.platforms.iter().map(|p| (p.min, p.max, p.rise))
    }

    /// Whether the file brings anything besides floor regions: relief of
    /// the floor (tiles, drain, rug) or solids (platforms, thresholds,
    /// skirting).
    pub fn has_relief(&self) -> bool {
        self.tiles.iter().any(Option::is_some)
            || !self.planes.is_empty()
            || self.rug.is_some()
            || !self.platforms.is_empty()
            || !self.thresholds.is_empty()
            || !self.fixtures.is_empty()
    }

    /// The elements present that are contact geometry of their own rather
    /// than relief of the floor beneath: platforms, thresholds and skirting.
    pub fn solids(&self) -> Vec<&'static str> {
        let mut names = Vec::new();
        if !self.platforms.is_empty() {
            names.push("platform");
        }
        if !self.thresholds.is_empty() {
            names.push("threshold");
        }
        if !self.fixtures.is_empty() {
            names.push("skirting");
        }
        names
    }

    /// Map-frame rectangles `[[x0, y0], [x1, y1]]`, each named, outside
    /// which [`Self::envelope`] is zero for a robot centre farther than
    /// `reach` from them: the rug and the drain perimeter, grown by
    /// [`ENVELOPE_RADIUS`] and `reach`. Platforms are left out. Tiles only
    /// lower the floor and never move the envelope.
    pub fn shift_regions(&self, reach: f64) -> Vec<(&'static str, [[f64; 2]; 2])> {
        let grow = ENVELOPE_RADIUS + reach;
        let mut out = Vec::new();
        if let Some(rug) = &self.rug {
            let [x, y] = rug.origin;
            out.push((
                "rug",
                [
                    [x - grow, y - grow],
                    [x + rug.width + grow, y + rug.height + grow],
                ],
            ));
        }
        if let Some(bounds) = &self.drain_bounds {
            let [[x0, y0], [x1, y1]] = *bounds;
            out.push(("drain", [[x0 - grow, y0 - grow], [x1 + grow, y1 + grow]]));
        }
        out
    }

    pub fn parse(
        xml: &str,
        w: usize,
        h: usize,
        cell: f64,
        grid: &str,
        start: [f64; 3],
    ) -> Result<Self, Error> {
        let doc = roxmltree::Document::parse(xml)
            .map_err(|e| Error::damaged(e.to_string()).caused_by(e))?;
        let root = doc.root_element();
        let whole = Element(root);
        if !root.has_tag_name("surface")
            || whole.number("width")? != w as f64
            || whole.number("height")? != h as f64
            || whole.number("cell")? != cell
        {
            return Err(Error::damaged("surface does not match lidar grid"));
        }
        let (sin, cos) = start[2].sin_cos();
        let mut s = Self {
            start,
            sin,
            cos,
            grid: grid.as_bytes().to_vec(),
            width: w,
            cell,
            tiles: Default::default(),
            planes: vec![],
            drain_bounds: None,
            rug: None,
            platforms: vec![],
            thresholds: vec![],
            fixtures: vec![],
            glass: vec![],
            finishes: vec![],
            regions: vec![],
        };
        for n in root.children().filter(|n| n.is_element()) {
            if n.has_tag_name("region") {
                s.regions.push(Region::parse(n, finite)?);
                continue;
            }
            let element = Element(n);
            let origin = [element.number("x")?, element.number("y")?];
            match n.tag_name().name() {
                "platform" => s.platforms.push(element.platform(origin)?),
                "skirting" | "threshold" | "glass" | "finish" => s.add_strip(&element, origin)?,
                "tiles" => s.add_tiles(&element, origin)?,
                "rug" => s.rug = Some(element.rug(origin)?),
                "drain" => s.add_drain(&element, origin)?,
                _ => return Err(Error::damaged("unknown surface element")),
            }
        }
        s.seat_strips();
        Ok(s)
    }

    /// A solid strip, specified by its centreline endpoints. The scanner grid
    /// stays unchanged at the LDS plane.
    fn add_strip(&mut self, element: &Element, origin: [f64; 2]) -> Result<(), Error> {
        let Element(n) = *element;
        let (sin, cos, start) = (self.sin, self.cos, self.start);
        let dx = element.number("x2")? - origin[0];
        let dy = element.number("y2")? - origin[1];
        let len = dx.hypot(dy);
        let height = element.positive("height")?;
        if len == 0. {
            return Err(Error::damaged("zero length strip"));
        }
        let x = origin[0] + dx / 2. - start[0];
        let y = origin[1] + dy / 2. - start[1];
        let pane = n.has_tag_name("glass");
        let finish = n
            .has_tag_name("finish")
            .then(|| {
                finish_name(
                    n.attribute("name")
                        .ok_or_else(|| Error::damaged("missing name"))?,
                )
            })
            .transpose()?;
        let bottom = if pane || finish.is_some() {
            element.number("bottom")?
        } else {
            0.
        };
        if bottom < 0. {
            return Err(Error::damaged("negative bottom"));
        }
        let strip = crate::physics::dynamics::Block {
            center: [cos * x + sin * y, cos * y - sin * x, bottom + height / 2.],
            half: [len / 2., element.positive("width")? / 2., height / 2.],
            yaw: dy.atan2(dx) - start[2],
            friction: if pane || finish.is_some() {
                crate::physics::WALL_FRICTION
            } else {
                element.positive("friction")?
            },
        };
        if let Some(name) = finish {
            self.finishes.push(Finish { name, block: strip });
        } else if pane {
            let extinction = match n.attribute("extinction") {
                Some(_) => element.number("extinction")?,
                None => Pane::EXTINCTION,
            };
            if extinction < 0. {
                return Err(Error::damaged("negative extinction"));
            }
            self.glass.push(Pane {
                block: strip,
                extinction,
            });
        } else if n.has_tag_name("threshold") {
            let run = element.positive("bevel")?;
            if run >= strip.half[1] {
                return Err(Error::damaged("threshold needs a flat crown"));
            }
            let right = match n.attribute("high") {
                Some("right") => true,
                None => false,
                _ => return Err(Error::damaged("orient strip with high side on right")),
            };
            self.thresholds.push((strip, run, right));
        } else {
            self.fixtures.push(strip);
        }
        Ok(())
    }

    fn add_tiles(&mut self, element: &Element, origin: [f64; 2]) -> Result<(), Error> {
        for zone in element
            .0
            .attribute("zones")
            .ok_or_else(|| Error::damaged("missing zones"))?
            .bytes()
        {
            if !(b'A'..=b'J').contains(&zone) {
                return Err(Error::damaged("unknown tile zone"));
            }
            self.tiles[(zone - b'A') as usize] = Some(Tile {
                origin,
                dx: element.positive("dx")?,
                dy: element.positive("dy")?,
                depth: element.positive("depth")?,
                span: element.positive("span")?,
                stagger: element.number("stagger")?,
            });
        }
        Ok(())
    }

    /// The falls towards a drain inside its perimeter.
    fn add_drain(&mut self, element: &Element, origin: [f64; 2]) -> Result<(), Error> {
        let p = element
            .0
            .attribute("polygon")
            .ok_or_else(|| Error::damaged("missing perimeter"))?
            .split_whitespace()
            .map(finite)
            .collect::<Result<Vec<_>, _>>()?;
        if p.len() < 6 || p.len() % 2 != 0 || !self.planes.is_empty() {
            return Err(Error::damaged("expected one polygon"));
        }
        let (xs, ys) = (p.iter().step_by(2), p.iter().skip(1).step_by(2));
        self.drain_bounds = Some([
            [
                xs.clone().copied().fold(f64::INFINITY, f64::min),
                ys.clone().copied().fold(f64::INFINITY, f64::min),
            ],
            [
                xs.copied().fold(f64::NEG_INFINITY, f64::max),
                ys.copied().fold(f64::NEG_INFINITY, f64::max),
            ],
        ]);
        for i in (0..p.len()).step_by(2) {
            let nx = p[(i + 3) % p.len()] - p[i + 1];
            let ny = p[i] - p[(i + 2) % p.len()];
            let c = nx * p[i] + ny * p[i + 1];
            let d = c - nx * origin[0] - ny * origin[1];
            if d <= 0. {
                return Err(Error::damaged("expected CCW polygon around drain"));
            }
            let scale = element.positive("drop")? / d;
            self.planes.push([nx * scale, ny * scale, -c * scale]);
        }
        Ok(())
    }

    /// Seat the trim, the panes and the finishes on their own finished floor,
    /// independent of XML order.
    fn seat_strips(&mut self) {
        let mut fixtures = std::mem::take(&mut self.fixtures);
        let mut glass = std::mem::take(&mut self.glass);
        let mut finishes = std::mem::take(&mut self.finishes);
        let panes = glass.iter_mut().map(|p| &mut p.block);
        for strip in fixtures
            .iter_mut()
            .chain(panes)
            .chain(finishes.iter_mut().map(|f| &mut f.block))
        {
            let [u, v, _] = strip.center;
            let (x, y) = self.map(u, v);
            strip.center[2] += self.level(x, y, 0.);
        }
        (self.fixtures, self.glass, self.finishes) = (fixtures, glass, finishes);
    }

    fn map(&self, u: f64, v: f64) -> (f64, f64) {
        (
            self.start[0] + self.cos * u - self.sin * v,
            self.start[1] + self.sin * u + self.cos * v,
        )
    }
    fn level(&self, x: f64, y: f64, r: f64) -> f64 {
        self.platforms
            .iter()
            .filter(|p| {
                x + r >= p.min[0] && y + r >= p.min[1] && x - r <= p.max[0] && y - r <= p.max[1]
            })
            .map(|p| p.rise)
            .fold(0., f64::max)
    }

    fn grade(&self, x: f64, y: f64, radius: f64) -> [f64; 3] {
        let mut top = [f64::NEG_INFINITY, 0., 0.];
        for &[a, b, c] in &self.planes {
            let z = a * x + b * y + c + radius * a.hypot(b);
            if z > top[0] {
                top = [z, a, b]
            }
        }
        if top[0] >= 0. || self.planes.is_empty() {
            [0.; 3]
        } else {
            top
        }
    }

    // Broad phase only: upper envelope within the shell footprint. The actual
    // support height is evaluated separately at each solver contact.
    pub fn envelope(&self, u: f64, v: f64) -> f64 {
        let (x, y) = self.map(u, v);
        let r = ENVELOPE_RADIUS;
        let level = self.level(x, y, r);
        if let Some(rug) = &self.rug {
            if rug.inside(x, y) >= -r {
                return level + rug.rise + rug.texture.abs();
            }
        }
        level + self.grade(x, y, r)[0]
    }

    pub fn profile(&self, u: f64, v: f64) -> [f64; 3] {
        let (x, y) = self.map(u, v);
        let [mut z, a, b] = self.grade(x, y, 0.);
        z += self.level(x, y, 0.);
        let i = (x / self.cell).floor() as usize;
        let j = (y / self.cell).floor() as usize;
        if x >= 0. && y >= 0. && i < self.width && j < self.grid.len() / self.width {
            let zone = self.grid[j * self.width + i];
            if let Some(Some(t)) = self.tiles.get(zone.wrapping_sub(b'A') as usize) {
                z -= t.depression(x, y)
            }
        }
        if let Some(rug) = &self.rug {
            z += rug.height(x, y)
        }
        // Only the macroscopic grade tilts the normal. Tread-filtered relief
        // changes compression, without a rigid lip catching a wheel.
        [z, self.cos * a + self.sin * b, -self.sin * a + self.cos * b]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn surface_grade_and_tile_phase_follow_the_rotated_map() {
        let s = Surface::parse(
            r#"<surface width="4" height="4" cell="1">
          <tiles zones="A" x="0" y="0" dx="1" dy="1" stagger=".5" depth=".00006" span=".018"/>
          <drain x="2" y="2" drop=".030" polygon="1 1 3 1 3 3 1 3"/>
        </surface>"#,
            4,
            4,
            1.,
            "AAAABBBBBBBBBBBB",
            [2., 2., TAU / 4.],
        )
        .unwrap();
        let close = |a: f64, b: f64| assert!((a - b).abs() < 1e-10, "{a} vs {b}");
        close(s.profile(0., 0.)[0], -0.030);
        close(s.profile(0.5, 0.)[0], -0.015);
        close(s.profile(0.5, 0.)[1], 0.030);
        close(s.profile(1., 0.)[0], 0.);
        close(s.profile(-1.5, 0.)[0], -0.00006);
        close(s.profile(-1.5, 0.01)[0], 0.);
        close(s.profile(1.5, 0.)[0], 0.);
    }
}
#[cfg(test)]
mod contact_tests {
    use super::*;
    #[test]
    fn surface_stagger_and_rug_are_fixed_in_space() {
        let s = Surface::parse(
            r#"<surface width="2" height="2" cell="1">
          <tiles zones="A" x="0" y="0" dx=".4" dy=".2" stagger=".5" depth=".00006" span=".018"/>
          <rug x=".5" y="1" width="1" height=".8" rise=".007" edge=".025" texture=".0014"/>
        </surface>"#,
            2,
            2,
            1.,
            "AABB",
            [0.; 3],
        )
        .unwrap();
        assert_eq!(s.profile(0.4, 0.1)[0], -0.00006);
        assert_eq!(s.profile(0.4, 0.3)[0], 0.);
        assert_eq!(s.profile(0.6, 0.3)[0], -0.00006);
        assert_eq!(s.profile(0.5, 1.4)[0], 0.);
        let z = s.profile(0.9, 1.4)[0];
        assert!((0.0056..=0.0084).contains(&z));
        assert_ne!(s.profile(0.91, 1.4)[0], z);
        assert_eq!(s.profile(0.9, 1.4)[0], z);
    }
}

#[cfg(test)]
mod platform_tests {
    use super::*;
    #[test]
    fn raised_floor_supports_both_rooms_trim_and_rug() {
        let xml = r#"<surface width="4" height="1" cell="1">
            <skirting x="1.2" y="0" x2="2.8" y2="0" width=".012" height=".06" friction=".4"/>
            <rug x="2.2" y=".1" width=".6" height=".8" rise=".007" edge=".02" texture="0"/>
            <platform x="1" y="0" width="3" height="1" rise=".01"/>
        </surface>"#;
        let s = Surface::parse(xml, 4, 1, 1., "CBDD", [0.; 3]).unwrap();
        assert_eq!(s.profile(0.9, 0.5)[0], 0.);
        for x in [1.1, 1.99, 2.01, 3.8] {
            assert_eq!(s.profile(x, 0.5)[0], 0.010)
        }
        assert_eq!(s.profile(2.5, 0.5)[0], 0.017);
        assert_eq!(s.envelope(2.5, 0.5), 0.017);
        assert_eq!(s.fixtures[0].center[2], 0.040);
    }
}
#[cfg(test)]
mod glass_tests {
    use super::*;

    fn parse(element: &str) -> Result<Surface, Error> {
        let xml = format!(r#"<surface width="4" height="1" cell="1">{element}</surface>"#);
        Surface::parse(&xml, 4, 1, 1., "....", [0.; 3])
    }

    #[test]
    fn a_pane_stands_from_its_bottom_and_is_no_relief() {
        let s = parse(
            r#"<platform x="0" y="0" width="4" height="1" rise=".01"/>
               <glass x="1" y=".5" x2="3" y2=".5" bottom=".02" height="1" width=".01"/>"#,
        )
        .unwrap();
        let pane = &s.glass[0].block;
        assert_eq!(
            (pane.center, pane.half),
            ([2., 0.5, 0.53], [1., 0.005, 0.5])
        );
        assert_eq!(s.solids(), ["platform"]);
        // A pane that states no extinction has that of the one measured.
        assert_eq!(s.glass[0].extinction, 30.0);
        let alone =
            parse(r#"<glass x="1" y=".5" x2="3" y2=".5" bottom="0" height="1" width=".01"/>"#)
                .unwrap();
        assert!(!alone.has_relief() && alone.solids().is_empty() && alone.fixtures.is_empty());
    }

    #[test]
    fn a_malformed_pane_is_refused() {
        let good = [
            ("x", "1"),
            ("y", "0"),
            ("x2", "3"),
            ("y2", "0"),
            ("bottom", "0"),
            ("height", "1"),
            ("width", ".01"),
        ];
        let element = |key: &str, value: Option<&str>| {
            let attributes: String = good
                .iter()
                .filter_map(|&(k, v)| {
                    if k == key {
                        value.map(|v| (k, v))
                    } else {
                        Some((k, v))
                    }
                })
                .map(|(k, v)| format!(r#" {k}="{v}""#))
                .collect();
            format!("<glass{attributes}/>")
        };
        for (key, _) in good {
            assert!(
                parse(&element(key, None))
                    .err()
                    .unwrap()
                    .to_string()
                    .contains(key),
                "{key}"
            );
            assert!(parse(&element(key, Some("nan"))).is_err(), "{key}");
        }
        for (key, value) in [
            ("height", "0"),
            ("width", "-1"),
            ("bottom", "-.1"),
            ("x2", "1"),
        ] {
            assert!(parse(&element(key, Some(value))).is_err(), "{key}={value}");
        }
    }
}
