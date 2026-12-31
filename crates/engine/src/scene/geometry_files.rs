// SPDX-License-Identifier: Apache-2.0
//! The geometry a scene names beside its occupancy grid: a static triangle
//! mesh ([`MeshScene`]), wheel-scale floor relief ([`Surface`]) and optional
//! soft bodies (loaded with the scanner, then owned by the dynamics).
//!
//! A scene reaches the engine as the `lidar W H CELL X Y YAW GRID [AX AY BX
//! BY]` command; the geometry follows as words `mesh=PATH`, `soft=PATH` and
//! `surface=PATH`, plus `dock=X,Y,YAW,PATH`. These and the optional scene field `magneticFieldUt=X,Y,Z`
//! follow the grid and optional edge, each at most once, in any order.
//! `PATH` is percent-encoded: every byte outside `A-Z a-z 0-9 - . _ ~ / : @
//! + ,` is written `%XX`, so a path with spaces stays one word. A relative
//! path in a command is taken from the working directory; the scene JSON's
//! `"mesh"`, `"soft"`, `"dockFile"` and `"surface"` paths are resolved relative
//! to the JSON file before they become words. See `docs/scene-format.md`.
//!
//! One ground model: the grid, or the mesh, owns every contact surface of
//! the floor and the obstacles; a relief changes the height of the floor
//! the robot's wheels feel, never adds a surface. Over a grid scene the
//! relief may also bring platforms, thresholds and skirting, which the grid
//! has no way to express. Over a mesh scene those are the mesh's own, and
//! a surface that brings them is refused rather than doubled. See
//! [`Ground::load`].
//!
//! The surface file may also give regions of a mesh's floor a surface of
//! their own (`<region surface="NAME" …/>`): the floor triangles inside
//! the outline take the friction of the robot model's `sim:floor_friction`
//! entry of that name instead of the first entry's. Regions are not relief:
//! a surface file of regions alone leaves the floor's colliders, rays and
//! heights exactly as without it. See [`Ground::resolve_regions`].

use crate::scene::floor_relief::{Region, Surface, LEVEL, REGION_TOLERANCE};
use crate::scene::mesh::{Layer, MeshScene};
use std::fmt::Write;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use sweepersim_error::{Context, Error};

/// The words of a `lidar` command that name geometry.
const KEYS: [&str; 4] = ["mesh", "surface", "soft", "dock"];

/// The geometry files a scene names.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GroundSpec {
    pub mesh: Option<PathBuf>,
    pub surface: Option<PathBuf>,
    pub soft: Option<PathBuf>,
    pub dock: Option<crate::dock::Placement>,
}

/// Named scene members that follow the grid and optional stair edge.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SceneExtras {
    pub ground: GroundSpec,
    pub magnetic_field_ut: Option<MagneticField>,
}

fn kept(b: u8) -> bool {
    b.is_ascii_alphanumeric() || b"-._~/:@+,".contains(&b)
}

/// One path as a word of the command.
pub fn encode(path: &Path) -> Result<String, Error> {
    let text = path.to_str().ok_or_else(|| {
        Error::damaged(format!(
            "scene geometry path {} is not UTF-8",
            path.display()
        ))
    })?;
    if text.is_empty() {
        return Err(Error::damaged("empty scene geometry path"));
    }
    let mut out = String::with_capacity(text.len());
    for b in text.bytes() {
        if kept(b) {
            out.push(char::from(b));
        } else {
            write!(out, "%{b:02X}").expect("writing to a string");
        }
    }
    Ok(out)
}

fn decode(word: &str) -> Result<PathBuf, Error> {
    let bytes = word.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' {
            let digits = bytes
                .get(i + 1..i + 3)
                .filter(|d| d.iter().all(u8::is_ascii_hexdigit));
            let digits = digits.ok_or_else(|| {
                Error::damaged(format!("bad escape in scene geometry path {word}"))
            })?;
            let text = std::str::from_utf8(digits).expect("hex digits are ASCII");
            out.push(u8::from_str_radix(text, 16).expect("two hex digits"));
            i += 3;
        } else {
            out.push(bytes[i]);
            i += 1;
        }
    }
    if out.is_empty() {
        return Err(Error::damaged("empty scene geometry path"));
    }
    String::from_utf8(out)
        .map(PathBuf::from)
        .map_err(|_| Error::damaged(format!("scene geometry path {word} is not UTF-8")))
}

impl GroundSpec {
    pub fn is_empty(&self) -> bool {
        self.mesh.is_none() && self.surface.is_none() && self.soft.is_none() && self.dock.is_none()
    }

    /// The command's geometry words, each with a leading space; empty when
    /// the scene names none.
    pub fn words(&self) -> Result<String, Error> {
        let mut out = String::new();
        for (key, path) in KEYS.iter().zip([&self.mesh, &self.surface, &self.soft]) {
            if let Some(path) = path {
                write!(out, " {key}={}", encode(path)?).expect("writing to a string");
            }
        }
        if let Some(dock) = &self.dock {
            let [x, y, yaw] = dock.at;
            write!(out, " dock={x},{y},{yaw},{}", encode(&dock.file)?).unwrap();
        }
        Ok(out)
    }

    /// Geometry-only consumers (MCU bench, SIL and duty replay) still
    /// validate the complete command, including AP-only inputs.
    pub fn split(line: &str) -> Result<(&str, Self), Error> {
        SceneExtras::split(line).map(|(grid, extras)| (grid, extras.ground))
    }

    /// Resolve relative paths against `base`, the directory of the file
    /// that named them.
    pub fn resolved(mut self, base: &Path) -> Self {
        if let Some(dock) = &mut self.dock {
            dock.file = base.join(&dock.file);
        }
        for path in [&mut self.mesh, &mut self.surface, &mut self.soft]
            .into_iter()
            .flatten()
        {
            if path.is_relative() {
                *path = base.join(&*path);
            }
        }
        self
    }
}

impl SceneExtras {
    pub fn words_in(self, base: &Path) -> Result<String, Error> {
        let mut out = self.ground.resolved(base).words()?;
        if let Some(field) = self.magnetic_field_ut {
            write!(out, " magneticFieldUt={field}").expect("writing to a string");
        }
        Ok(out)
    }

    pub fn split(line: &str) -> Result<(&str, Self), Error> {
        let mut spec = Self::default();
        let mut rest = line.trim_end();
        loop {
            let start = rest
                .rfind(|c: char| c.is_ascii_whitespace())
                .map_or(0, |i| i + 1);
            let Some((key, value)) = rest[start..].split_once('=') else {
                break;
            };
            let duplicate = || format!("the scene names its {key} twice");
            if key == "magneticFieldUt" {
                if spec.magnetic_field_ut.is_some() {
                    return Err(Error::damaged(duplicate()));
                }
                spec.magnetic_field_ut = Some(value.parse()?);
            } else if key == "dock" {
                if spec.ground.dock.is_some() {
                    return Err(Error::damaged("the scene names its dock twice"));
                }
                let mut fields = value.splitn(4, ',');
                let mut number = || {
                    fields
                        .next()
                        .and_then(|v| v.parse::<f64>().ok())
                        .filter(|v| v.is_finite())
                        .ok_or_else(|| Error::damaged("invalid dock pose"))
                };
                let at = [number()?, number()?, number()?];
                let file = decode(
                    fields
                        .next()
                        .ok_or_else(|| Error::damaged("missing dock file"))?,
                )?;
                spec.ground.dock = Some(crate::dock::Placement { file, at });
            } else {
                let slot = match key {
                    "mesh" => &mut spec.ground.mesh,
                    "surface" => &mut spec.ground.surface,
                    "soft" => &mut spec.ground.soft,
                    _ => return Err(Error::damaged(format!("unknown scene word {key:?}; expected mesh, surface, soft, dock or magneticFieldUt"))),
                };
                if slot.is_some() {
                    return Err(Error::damaged(duplicate()));
                }
                *slot = Some(decode(value)?);
            }
            rest = rest[..start].trim_end();
            if rest.is_empty() {
                break;
            }
        }
        Ok((rest, spec))
    }
}

/// The loaded geometry of one scene attachment.
pub struct Ground {
    /// Map frame.
    pub mesh: Option<Arc<MeshScene>>,
    /// Bound to the attachment's world origin (see [`Surface::parse`]).
    pub relief: Option<Arc<Surface>>,
    /// The mesh's floor regions with a surface of their own, in file order.
    pub regions: Vec<FloorRegion>,
    /// The panes of glass, in the world frame of the attachment.
    pub glass: Vec<crate::scene::floor_relief::Pane>,
    /// The places with a finish, in the same frame.
    pub finishes: Vec<crate::scene::floor_relief::Finish>,
}

/// A floor region resolved against the mesh and the robot model.
#[derive(Clone, Debug, PartialEq)]
pub struct FloorRegion {
    /// The `sim:floor_friction` entry the region names.
    pub surface: String,
    /// That entry's static coefficient: the one the engine gives every
    /// floor (Rapier holds a single Coulomb coefficient per contact; the
    /// kinetic value is kept in the model for a slip model).
    pub friction: f64,
    /// Indices of the mesh's floor-layer triangles that belong to it.
    pub triangles: Vec<u32>,
}

impl Ground {
    #[cfg(test)]
    pub fn load(
        spec: &GroundSpec,
        width: usize,
        height: usize,
        cell: f64,
        grid: &str,
        start: [f64; 3],
    ) -> Result<Option<Arc<Self>>, Error> {
        Self::load_for(
            spec,
            width,
            height,
            cell,
            grid,
            start,
            crate::description::s50(),
        )
    }

    /// Read what `spec` names for this grid, with the world origin at the
    /// map pose `start`. Nothing named, nothing loaded.
    ///
    /// With both a mesh and a surface the mesh owns every surface the robot
    /// can touch, and the relief only raises or lowers the level floor of
    /// the mesh's floor layer (see `dynamics`): a surface with platforms,
    /// thresholds or skirting is refused, since the mesh has its own levels
    /// and edges, and so is a rug or a drain within reach of a floor face
    /// that is not level (a riser or a ramp of the floor layer), which the
    /// floor's shift towards the relief would raise or lower with it.
    pub(crate) fn load_for(
        spec: &GroundSpec,
        width: usize,
        height: usize,
        cell: f64,
        grid: &str,
        start: [f64; 3],
        robot: &crate::description::Robot,
    ) -> Result<Option<Arc<Self>>, Error> {
        if spec.is_empty() {
            return Ok(None);
        }
        let mesh = spec
            .mesh
            .as_deref()
            .map(|p| MeshScene::load(p, width, height, cell, grid))
            .transpose()?;
        let mut relief = spec
            .surface
            .as_deref()
            .map(|p| Surface::load(p, width, height, cell, grid, start))
            .transpose()?;
        let declared = relief
            .as_mut()
            .map(|s| std::mem::take(&mut s.regions))
            .unwrap_or_default();
        let glass = relief
            .as_mut()
            .map(|s| std::mem::take(&mut s.glass))
            .unwrap_or_default();
        let finishes = relief
            .as_mut()
            .map(|s| std::mem::take(&mut s.finishes))
            .unwrap_or_default();
        let regions = match (&spec.surface, &mesh) {
            (_, _) if declared.is_empty() => Vec::new(),
            (Some(path), None) => {
                return Err(Error::damaged(format!(
                    "surface {}: floor regions need a mesh floor (a grid scene's floor is one plane or its \
                     boxes, with the robot model's first floor surface everywhere): give the scene a mesh",
                    path.display()
                )))
            }
            (Some(path), Some(mesh)) => {
                let table = &robot.model.floor_friction;
                Self::resolve_regions(mesh, &declared, table).context(format!("surface {}", path.display()))?
            }
            (None, _) => unreachable!("regions come from a surface file"),
        };
        // A file of regions, panes or finishes alone is no relief: the floor keeps its
        // colliders, flags, rays and heights as without it.
        let relief = relief.filter(|s| {
            s.has_relief() || (declared.is_empty() && glass.is_empty() && finishes.is_empty())
        });
        if let (Some(mesh), Some(relief)) = (&mesh, &relief) {
            Self::check_relief(mesh, relief, robot.radius)?;
        }
        Ok(Some(Arc::new(Self {
            mesh: mesh.map(Arc::new),
            relief: relief.map(Arc::new),
            regions,
            glass,
            finishes,
        })))
    }

    /// The floor-layer triangles of each region and the friction of the
    /// surface it names, from `table` (the robot model's
    /// `sim:floor_friction`: name, static and kinetic coefficients). A
    /// triangle belongs to a region when all three of its corners, in
    /// plan, lie inside the outline or within [`REGION_TOLERANCE`] of it:
    /// the top of a slab drawn by its edges and the slab's risers, never a
    /// triangle that reaches beyond the outline (friction is held per
    /// triangle, so a triangle cannot be shared). A triangle in two regions
    /// takes the later one. A name the table does not list, or a region
    /// that takes no triangle, is an error.
    pub(crate) fn resolve_regions(
        mesh: &MeshScene,
        regions: &[Region],
        table: &[(String, [f64; 2])],
    ) -> Result<Vec<FloorRegion>, Error> {
        let mut out = Vec::with_capacity(regions.len());
        for (i, region) in regions.iter().enumerate() {
            let Some((_, [friction, _])) = table.iter().find(|(name, _)| *name == region.surface)
            else {
                let names: Vec<&str> = table.iter().map(|(name, _)| name.as_str()).collect();
                return Err(Error::damaged(format!(
                    "region {} names the floor surface {:?}, which the robot model's sim:floor_friction does not list \
                     (it lists {})",
                    i + 1,
                    region.surface,
                    names.join(", ")
                )));
            };
            let taken = Self::region_triangles(mesh, i, region)?;
            out.push(FloorRegion {
                surface: region.surface.clone(),
                friction: *friction,
                triangles: taken,
            });
        }
        Ok(out)
    }

    /// The floor-layer triangles region number `i` (from 0) holds whole; an
    /// error when it holds none.
    pub(crate) fn region_triangles(
        mesh: &MeshScene,
        i: usize,
        region: &Region,
    ) -> Result<Vec<u32>, Error> {
        let floor = mesh
            .layers()
            .find(|(layer, _)| *layer == Layer::Floor)
            .expect("a mesh has a floor")
            .1;
        let triangles = floor
            .as_trimesh()
            .expect("the floor layer is a triangle mesh");
        let taken: Vec<u32> = triangles
            .triangles()
            .enumerate()
            .filter(|(_, t)| {
                [t.a, t.b, t.c]
                    .iter()
                    .all(|p| region.covers([p.x, p.y], REGION_TOLERANCE))
            })
            .map(|(index, _)| index as u32)
            .collect();
        if taken.is_empty() {
            return Err(Error::damaged(format!(
                "region {} ({}) holds no floor triangle of the mesh whole: draw its outline along the floor's \
                 edges (a triangle belongs to it when its three corners lie inside or within {} mm)",
                i + 1,
                region.surface,
                REGION_TOLERANCE * 1e3
            )));
        }
        Ok(taken)
    }

    /// Each floor triangle of a region with its friction, a later region
    /// winning over an earlier one; empty without regions.
    pub fn region_friction(&self) -> Vec<(u32, f64)> {
        self.regions
            .iter()
            .flat_map(|r| r.triangles.iter().map(|&t| (t, r.friction)))
            .collect()
    }

    /// The rules of a relief over a mesh; `reach` is how far from its centre
    /// the robot touches the floor.
    pub(crate) fn check_relief(
        mesh: &MeshScene,
        relief: &Surface,
        reach: f64,
    ) -> Result<(), Error> {
        let solids = relief.solids();
        if !solids.is_empty() {
            return Err(Error::damaged(format!(
                "the surface brings {} over a mesh, which has its own levels and edges: \
                 keep only tiles, rug and drain in a surface used with a mesh",
                solids.join(", ")
            )));
        }
        let regions = relief.shift_regions(reach);
        if regions.is_empty() {
            return Ok(());
        }
        let floor = mesh
            .layers()
            .find(|(layer, _)| *layer == Layer::Floor)
            .expect("a mesh has a floor")
            .1;
        let triangles = floor
            .as_trimesh()
            .expect("the floor layer is a triangle mesh");
        for triangle in triangles.triangles() {
            let Some(normal) = triangle.normal() else {
                continue;
            };
            if normal.z.abs() >= LEVEL {
                continue;
            }
            let [a, b, c] = [triangle.a, triangle.b, triangle.c];
            let lo = [a.x.min(b.x).min(c.x), a.y.min(b.y).min(c.y)];
            let hi = [a.x.max(b.x).max(c.x), a.y.max(b.y).max(c.y)];
            for (name, [min, max]) in &regions {
                if lo[0] <= max[0] && hi[0] >= min[0] && lo[1] <= max[1] && hi[1] >= min[1] {
                    return Err(Error::damaged(format!(
                        "the surface's {name} lies within {:.2} m of a floor face of the mesh that is not level, \
                         near x {:.3} y {:.3}: move the {name} or model it in the mesh",
                        crate::scene::floor_relief::ENVELOPE_RADIUS + reach,
                        (lo[0] + hi[0]) / 2.0,
                        (lo[1] + hi[1]) / 2.0
                    )));
                }
            }
        }
        Ok(())
    }
}

/// Uniform field in scene axes (+Z up), in microtesla. Keep full precision
/// through the scene command, the run banner and the recording header.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MagneticField(pub(crate) [f64; 3]);

impl std::str::FromStr for MagneticField {
    type Err = Error;

    fn from_str(text: &str) -> Result<Self, Error> {
        let bad = "magneticFieldUt expects three finite components X,Y,Z in microtesla";
        let mut parts = text.split(',');
        let mut xyz = [0.0; 3];
        for component in &mut xyz {
            *component = parts
                .next()
                .and_then(|v| v.trim().parse::<f64>().ok())
                .filter(|v| v.is_finite())
                .ok_or_else(|| Error::damaged(bad))?;
        }
        if parts.next().is_some() {
            return Err(Error::damaged(bad));
        }
        Ok(Self(xyz))
    }
}

impl std::fmt::Display for MagneticField {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let [x, y, z] = self.0;
        write!(f, "{x},{y},{z}")
    }
}

#[cfg(test)]
mod tests;
