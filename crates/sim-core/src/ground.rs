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
//! to the JSON file before they become words. See `docs/surface.md`.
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

use crate::mesh_scene::{Layer, MeshScene};
use crate::scene::MagneticField;
use crate::surface::{Region, Surface, LEVEL, REGION_TOLERANCE};
use std::fmt::Write;
use std::path::{Path, PathBuf};
use std::sync::Arc;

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
pub fn encode(path: &Path) -> Result<String, String> {
    let text = path.to_str().ok_or_else(|| format!("scene geometry path {} is not UTF-8", path.display()))?;
    if text.is_empty() {
        return Err("empty scene geometry path".into());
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

fn decode(word: &str) -> Result<PathBuf, String> {
    let bytes = word.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' {
            let digits = bytes.get(i + 1..i + 3).filter(|d| d.iter().all(u8::is_ascii_hexdigit));
            let digits = digits.ok_or_else(|| format!("bad escape in scene geometry path {word}"))?;
            let text = std::str::from_utf8(digits).expect("hex digits are ASCII");
            out.push(u8::from_str_radix(text, 16).expect("two hex digits"));
            i += 3;
        } else {
            out.push(bytes[i]);
            i += 1;
        }
    }
    if out.is_empty() {
        return Err("empty scene geometry path".into());
    }
    String::from_utf8(out).map(PathBuf::from).map_err(|_| format!("scene geometry path {word} is not UTF-8"))
}

impl GroundSpec {
    pub fn is_empty(&self) -> bool {
        self.mesh.is_none() && self.surface.is_none() && self.soft.is_none() && self.dock.is_none()
    }

    /// The command's geometry words, each with a leading space; empty when
    /// the scene names none.
    pub fn words(&self) -> Result<String, String> {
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
    pub fn split(line: &str) -> Result<(&str, Self), String> {
        SceneExtras::split(line).map(|(grid, extras)| (grid, extras.ground))
    }

    /// Resolve relative paths against `base`, the directory of the file
    /// that named them.
    pub fn resolved(mut self, base: &Path) -> Self {
        if let Some(dock) = &mut self.dock {
            dock.file = base.join(&dock.file);
        }
        for path in [&mut self.mesh, &mut self.surface, &mut self.soft].into_iter().flatten() {
            if path.is_relative() {
                *path = base.join(&*path);
            }
        }
        self
    }
}

impl SceneExtras {
    pub fn words_in(self, base: &Path) -> Result<String, String> {
        let mut out = self.ground.resolved(base).words()?;
        if let Some(field) = self.magnetic_field_ut {
            write!(out, " magneticFieldUt={field}").expect("writing to a string");
        }
        Ok(out)
    }

    pub fn split(line: &str) -> Result<(&str, Self), String> {
        let mut spec = Self::default();
        let mut rest = line.trim_end();
        loop {
            let start = rest.rfind(|c: char| c.is_ascii_whitespace()).map_or(0, |i| i + 1);
            let Some((key, value)) = rest[start..].split_once('=') else { break };
            let duplicate = || format!("the scene names its {key} twice");
            if key == "magneticFieldUt" {
                if spec.magnetic_field_ut.is_some() {
                    return Err(duplicate());
                }
                spec.magnetic_field_ut = Some(value.parse()?);
            } else if key == "dock" {
                if spec.ground.dock.is_some() {
                    return Err("the scene names its dock twice".into());
                }
                let mut fields = value.splitn(4, ',');
                let mut number = || fields.next().and_then(|v| v.parse::<f64>().ok())
                    .filter(|v| v.is_finite()).ok_or("invalid dock pose");
                let at = [number()?, number()?, number()?];
                let file = decode(fields.next().ok_or("missing dock file")?)?;
                spec.ground.dock = Some(crate::dock::Placement { file, at });
            } else {
                let slot = match key {
                    "mesh" => &mut spec.ground.mesh,
                    "surface" => &mut spec.ground.surface,
                    "soft" => &mut spec.ground.soft,
                    _ => return Err(format!("unknown scene word {key:?}; expected mesh, surface, soft, dock or magneticFieldUt")),
                };
                if slot.is_some() {
                    return Err(duplicate());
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
    #[cfg(test)]
    pub fn load(
        spec: &GroundSpec,
        width: usize,
        height: usize,
        cell: f64,
        grid: &str,
        start: [f64; 3],
    ) -> Result<Option<Arc<Self>>, String> {
        Self::load_for(spec, width, height, cell, grid, start, crate::robot::active())
    }

    pub(crate) fn load_for(
        spec: &GroundSpec, width: usize, height: usize, cell: f64, grid: &str,
        start: [f64; 3], robot: &crate::robot::Robot,
    ) -> Result<Option<Arc<Self>>, String> {
        if spec.is_empty() {
            return Ok(None);
        }
        let mesh = spec.mesh.as_deref().map(|p| MeshScene::load(p, width, height, cell, grid)).transpose()?;
        let mut relief = spec.surface.as_deref().map(|p| Surface::load(p, width, height, cell, grid, start)).transpose()?;
        let declared = relief.as_mut().map(|s| std::mem::take(&mut s.regions)).unwrap_or_default();
        let regions = match (&spec.surface, &mesh) {
            (_, _) if declared.is_empty() => Vec::new(),
            (Some(path), None) => {
                return Err(format!(
                    "surface {}: floor regions need a mesh floor (a grid scene's floor is one plane or its \
                     boxes, with the robot model's first floor surface everywhere): give the scene a mesh",
                    path.display()
                ))
            }
            (Some(path), Some(mesh)) => {
                let table = &robot.model.floor_friction;
                Self::resolve_regions(mesh, &declared, table).map_err(|e| format!("surface {}: {e}", path.display()))?
            }
            (None, _) => unreachable!("regions come from a surface file"),
        };
        // A file of regions alone is no relief: the floor keeps its
        // colliders, flags, rays and heights as without it.
        let relief = relief.filter(|s| s.has_relief() || declared.is_empty());
        if let (Some(mesh), Some(relief)) = (&mesh, &relief) {
            Self::check_relief(mesh, relief, robot.radius)?;
        }
        Ok(Some(Arc::new(Self { mesh: mesh.map(Arc::new), relief: relief.map(Arc::new), regions })))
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
    ) -> Result<Vec<FloorRegion>, String> {
        let floor = mesh.layers().find(|(layer, _)| *layer == Layer::Floor).expect("a mesh has a floor").1;
        let triangles = floor.as_trimesh().expect("the floor layer is a triangle mesh");
        let mut out = Vec::with_capacity(regions.len());
        for (i, region) in regions.iter().enumerate() {
            let Some((_, [friction, _])) = table.iter().find(|(name, _)| *name == region.surface) else {
                let names: Vec<&str> = table.iter().map(|(name, _)| name.as_str()).collect();
                return Err(format!(
                    "region {} names the floor surface {:?}, which the robot model's sim:floor_friction does not list \
                     (it lists {})",
                    i + 1,
                    region.surface,
                    names.join(", ")
                ));
            };
            let taken: Vec<u32> = triangles
                .triangles()
                .enumerate()
                .filter(|(_, t)| [t.a, t.b, t.c].iter().all(|p| region.covers([p.x, p.y], REGION_TOLERANCE)))
                .map(|(index, _)| index as u32)
                .collect();
            if taken.is_empty() {
                return Err(format!(
                    "region {} ({}) holds no floor triangle of the mesh whole: draw its outline along the floor's \
                     edges (a triangle belongs to it when its three corners lie inside or within {} mm)",
                    i + 1,
                    region.surface,
                    REGION_TOLERANCE * 1e3
                ));
            }
            out.push(FloorRegion { surface: region.surface.clone(), friction: *friction, triangles: taken });
        }
        Ok(out)
    }

    /// Each floor triangle of a region with its friction, a later region
    /// winning over an earlier one; empty without regions.
    pub fn region_friction(&self) -> Vec<(u32, f64)> {
        self.regions.iter().flat_map(|r| r.triangles.iter().map(|&t| (t, r.friction))).collect()
    }

    /// The rules of a relief over a mesh; `reach` is how far from its centre
    /// the robot touches the floor.
    pub(crate) fn check_relief(mesh: &MeshScene, relief: &Surface, reach: f64) -> Result<(), String> {
        let solids = relief.solids();
        if !solids.is_empty() {
            return Err(format!(
                "the surface brings {} over a mesh, which has its own levels and edges: \
                 keep only tiles, rug and drain in a surface used with a mesh",
                solids.join(", ")
            ));
        }
        let regions = relief.shift_regions(reach);
        if regions.is_empty() {
            return Ok(());
        }
        let floor = mesh.layers().find(|(layer, _)| *layer == Layer::Floor).expect("a mesh has a floor").1;
        let triangles = floor.as_trimesh().expect("the floor layer is a triangle mesh");
        for triangle in triangles.triangles() {
            let Some(normal) = triangle.normal() else { continue };
            if normal.z.abs() >= LEVEL {
                continue;
            }
            let [a, b, c] = [triangle.a, triangle.b, triangle.c];
            let lo = [a.x.min(b.x).min(c.x), a.y.min(b.y).min(c.y)];
            let hi = [a.x.max(b.x).max(c.x), a.y.max(b.y).max(c.y)];
            for (name, [min, max]) in &regions {
                if lo[0] <= max[0] && hi[0] >= min[0] && lo[1] <= max[1] && hi[1] >= min[1] {
                    return Err(format!(
                        "the surface's {name} lies within {:.2} m of a floor face of the mesh that is not level, \
                         near x {:.3} y {:.3}: move the {name} or model it in the mesh",
                        crate::surface::ENVELOPE_RADIUS + reach,
                        (lo[0] + hi[0]) / 2.0,
                        (lo[1] + hi[1]) / 2.0
                    ));
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh_scene::tests::{patch, square};

    #[test]
    fn geometry_words_round_trip_paths_with_spaces() {
        let spec = GroundSpec {
            mesh: Some("/Volumes/Some Disk/scène 2/room.mesh".into()),
            surface: Some("rel/a%b=c.xml".into()),
            soft: None,
            dock: None,
        };
        let words = spec.words().unwrap();
        assert_eq!(words, " mesh=/Volumes/Some%20Disk/sc%C3%A8ne%202/room.mesh surface=rel/a%25b%3Dc.xml");
        let line = format!("lidar 1 1 1 0 0 0 . 0 0 0 0{words}");
        let (rest, back) = GroundSpec::split(&line).unwrap();
        assert_eq!(rest, "lidar 1 1 1 0 0 0 . 0 0 0 0");
        assert_eq!(back, spec);
        // Any order, and none at all.
        let (rest, back) = GroundSpec::split("lidar 1 1 1 0 0 0 . surface=b mesh=a  ").unwrap();
        assert_eq!((rest, back.mesh.unwrap(), back.surface.unwrap()), ("lidar 1 1 1 0 0 0 .", "a".into(), "b".into()));
        let (rest, back) = GroundSpec::split("lidar 1 1 1 0 0 0 .\n").unwrap();
        assert_eq!((rest, back.is_empty()), ("lidar 1 1 1 0 0 0 .", true));
        assert_eq!(GroundSpec::default().words().unwrap(), "");
    }

    #[test]
    fn bad_geometry_words_are_refused() {
        for (line, error) in [
            ("lidar 1 1 1 0 0 0 . mesh=a mesh=b", "twice"),
            ("lidar 1 1 1 0 0 0 . view=a", "unknown"),
            ("lidar 1 1 1 0 0 0 . mesh=", "empty"),
            ("lidar 1 1 1 0 0 0 . mesh=a%2", "bad escape"),
            ("lidar 1 1 1 0 0 0 . mesh=a%+1", "bad escape"),
            ("lidar 1 1 1 0 0 0 . mesh=%FF", "not UTF-8"),
        ] {
            let got = GroundSpec::split(line).err().unwrap_or_default();
            assert!(got.contains(error), "{line}: {got:?}");
        }
        // A geometry word before the grid stays in the command, where the
        // grid parsers refuse it.
        let (rest, spec) = GroundSpec::split("lidar 1 1 1 0 0 0 mesh=a .").unwrap();
        assert_eq!((rest, spec.is_empty()), ("lidar 1 1 1 0 0 0 mesh=a .", true));
    }

    #[test]
    fn relative_paths_resolve_against_the_naming_file() {
        let spec = GroundSpec { mesh: Some("../m/room.mesh".into()), surface: Some("/abs/s.xml".into()), soft: None, dock: None };
        let spec = spec.resolved(Path::new("/data/scenes"));
        assert_eq!(spec.mesh.unwrap(), Path::new("/data/scenes/../m/room.mesh"));
        assert_eq!(spec.surface.unwrap(), Path::new("/abs/s.xml"));
    }

    fn relief(elements: &str) -> Result<Surface, String> {
        let xml = format!(r#"<surface width="4" height="4" cell="1">{elements}</surface>"#);
        Surface::parse(&xml, 4, 4, 1.0, &".".repeat(16), [0.0; 3])
    }

    /// A 4 m floor with a 10 mm riser along x = 3 m.
    fn stepped() -> MeshScene {
        let mut rows = square(3., 0.).to_vec();
        rows.extend([
            [3., 0., 0., 3., 4., 0., 3., 4., 0.01],
            [3., 0., 0., 3., 4., 0.01, 3., 0., 0.01],
            [3., 0., 0.01, 4., 0., 0.01, 4., 4., 0.01],
            [3., 0., 0.01, 4., 4., 0.01, 3., 4., 0.01],
        ]);
        MeshScene::new(patch(&rows), None, None)
    }

    #[test]
    fn a_relief_over_a_mesh_brings_no_surfaces_of_its_own() {
        let mesh = stepped();
        let tiles = r#"<tiles zones="A" x="0" y="0" dx=".6" dy=".6" depth=".00006" span=".018" stagger="0"/>"#;
        let rug = |x: f64| format!(r#"<rug x="{x}" y="1" width="1" height="1" rise=".007" edge=".025" texture="0"/>"#);
        // Tiles anywhere, a rug well away from the riser.
        Ground::check_relief(&mesh, &relief(&format!("{tiles}{}", rug(1.0))).unwrap(), 0.18).unwrap();
        // A rug whose floor shift would reach the riser.
        let near = Ground::check_relief(&mesh, &relief(&rug(1.7)).unwrap(), 0.18).unwrap_err();
        assert!(near.contains("rug lies within 0.38 m"), "{near}");
        let drain = r#"<drain x="2.5" y="2" drop=".02" polygon="2 1 2.9 1 2.9 3 2 3"/>"#;
        assert!(Ground::check_relief(&mesh, &relief(drain).unwrap(), 0.18).unwrap_err().contains("drain"));
        for solid in [
            r#"<platform x="1" y="0" width="1" height="1" rise=".01"/>"#,
            r#"<skirting x="1" y="0" x2="1" y2="2" width=".012" height=".06" friction=".4"/>"#,
            r#"<threshold x="1" y="2" x2="2" y2="2" width=".045" height=".010" bevel=".015" friction=".28"/>"#,
        ] {
            let got = Ground::check_relief(&mesh, &relief(solid).unwrap(), 0.18).unwrap_err();
            assert!(got.contains("has its own levels"), "{got}");
        }
    }

    /// The `stepped` mesh's floor triangles: the low floor 0–1, the riser
    /// 2–3, the high floor 4–5. A 7 mm slab with square edges from (1, 1)
    /// to (2, 2) on the low floor: 6 onwards.
    fn slabbed() -> (MeshScene, std::ops::Range<u32>) {
        let mut rows = square(3., 0.).to_vec();
        rows.extend([
            [3., 0., 0., 3., 4., 0., 3., 4., 0.01],
            [3., 0., 0., 3., 4., 0.01, 3., 0., 0.01],
            [3., 0., 0.01, 4., 0., 0.01, 4., 4., 0.01],
            [3., 0., 0.01, 4., 4., 0.01, 3., 4., 0.01],
        ]);
        let first = rows.len() as u32;
        crate::dynamics::rug_rig::prism(&mut rows, [1., 1.5], 0., &crate::dynamics::rug_rig::rug_profile(0.007, 1., 0.), [-0.5, 0.5]);
        let end = rows.len() as u32;
        (MeshScene::new(patch(&rows), None, None), first..end)
    }

    fn table() -> Vec<(String, [f64; 2])> {
        vec![("laminate_wood".into(), [0.7, 0.6]), ("low_pile_carpet".into(), [0.88, 0.78]), ("dry_tile".into(), [0.8, 0.65])]
    }

    #[test]
    fn a_region_takes_the_floor_triangles_wholly_inside_its_outline() {
        let (mesh, slab) = slabbed();
        let surface = relief(
            r#"<region surface="low_pile_carpet" x="1" y="1" width="1" height="1"/>
               <region surface="dry_tile" polygon="2.999 -1 5 -1 5 5 2.999 5"/>"#,
        )
        .unwrap();
        assert!(!surface.has_relief());
        let regions = Ground::resolve_regions(&mesh, &surface.regions, &table()).unwrap();
        // The slab's top, risers and bottom, drawn by its edges (within the
        // 1 mm tolerance), at the carpet's static coefficient; not the low
        // floor's two triangles that run under and beyond it.
        assert_eq!(regions[0].surface, "low_pile_carpet");
        assert_eq!(regions[0].friction, 0.88);
        assert_eq!(regions[0].triangles, slab.collect::<Vec<_>>());
        // The high floor and its riser, on the outline's edge.
        assert_eq!(regions[1].triangles, vec![2, 3, 4, 5]);
        let ground = Ground { mesh: None, relief: None, regions };
        assert_eq!(ground.region_friction()[0], (6, 0.88));
        assert_eq!(ground.region_friction().last(), Some(&(5, 0.8)));
        // A triangle in two regions takes the later one.
        let both = relief(r#"<region surface="dry_tile" x="0.9" y="0.9" width="1.2" height="1.2"/><region surface="low_pile_carpet" x="1" y="1" width="1" height="1"/>"#)
            .unwrap();
        let regions = Ground::resolve_regions(&mesh, &both.regions, &table()).unwrap();
        let friction: std::collections::HashMap<u32, f64> = Ground { mesh: None, relief: None, regions }.region_friction().into_iter().collect();
        assert_eq!(friction[&6], 0.88);
    }

    #[test]
    fn regions_naming_no_listed_surface_or_no_triangle_are_refused() {
        let (mesh, _) = slabbed();
        let unknown = relief(r#"<region surface="shag_pile" x="1" y="1" width="1" height="1"/>"#).unwrap();
        let got = Ground::resolve_regions(&mesh, &unknown.regions, &table()).unwrap_err();
        assert!(got.contains("region 1 names the floor surface \"shag_pile\"") && got.contains("laminate_wood, low_pile_carpet, dry_tile"), "{got}");
        // A rectangle that cuts every triangle it reaches.
        let none = relief(r#"<region surface="dry_tile" x="0.5" y="0.5" width="0.2" height="0.2"/>"#).unwrap();
        let got = Ground::resolve_regions(&mesh, &none.regions, &table()).unwrap_err();
        assert!(got.contains("region 1 (dry_tile) holds no floor triangle"), "{got}");
        for (element, error) in [
            (r#"<region x="1" y="1" width="1" height="1"/>"#, "surface name"),
            (r#"<region surface="dry_tile" x="1" y="1" width="0" height="1"/>"#, "positive"),
            (r#"<region surface="dry_tile" x="1" y="1" height="1"/>"#, "polygon or width"),
            (r#"<region surface="dry_tile" polygon="0 0 1 0 1"/>"#, "three"),
            (r#"<region surface="dry_tile" polygon="0 0 1 1 2 2"/>"#, "no area"),
        ] {
            let got = relief(element).err().unwrap_or_default();
            assert!(got.contains(error), "{element}: {got}");
        }
    }

    /// A scene's geometry written to a directory of its own: the mesh
    /// `slabbed` (when `mesh`) and a surface file of `elements`.
    fn files(name: &str, mesh: bool, elements: &str) -> GroundSpec {
        let dir = std::env::temp_dir().join(format!("ground-regions-{}-{name}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let surface = dir.join("surface.xml");
        std::fs::write(&surface, format!(r#"<surface width="4" height="4" cell="1">{elements}</surface>"#)).unwrap();
        let mesh = mesh.then(|| {
            let (scene, _) = slabbed();
            let floor = scene.layers().next().unwrap().1;
            let rows: Vec<String> = floor
                .as_trimesh()
                .unwrap()
                .triangles()
                .map(|t| [t.a, t.b, t.c].iter().flat_map(|p| [p.x, p.y, p.z]).map(|v| v.to_string()).collect::<Vec<_>>().join(" "))
                .collect();
            let path = dir.join("room.mesh");
            std::fs::write(&path, format!("mesh1 4 4 1 {}\n{}\n{}\n0\n0\n", ".".repeat(16), rows.len(), rows.join("\n"))).unwrap();
            path
        });
        GroundSpec { mesh, surface: Some(surface), soft: None, dock: None }
    }

    #[test]
    fn floor_regions_load_with_the_scene_and_are_no_relief() {
        let load = |spec: &GroundSpec| Ground::load(spec, 4, 4, 1.0, &".".repeat(16), [0.5, 0.5, 0.0]);
        let carpet = r#"<region surface="low_pile_carpet" x="1" y="1" width="1" height="1"/>"#;
        // Regions alone: the floor regions, and no relief to carry.
        let ground = load(&files("alone", true, carpet)).unwrap().unwrap();
        assert!(ground.relief.is_none());
        assert_eq!(ground.regions.len(), 1);
        assert_eq!(ground.regions[0].friction, crate::robot::active().model.floor_friction.iter().find(|s| s.0 == "low_pile_carpet").unwrap().1[0]);
        // With relief beside them, the relief as before.
        let tiles = r#"<tiles zones="A" x="0" y="0" dx=".6" dy=".6" depth=".00006" span=".018" stagger="0"/>"#;
        let ground = load(&files("tiles", true, &format!("{tiles}{carpet}"))).unwrap().unwrap();
        assert!(ground.relief.as_ref().is_some_and(|r| r.regions.is_empty()));
        assert_eq!(ground.regions.len(), 1);
        // An unknown name, and regions over a grid scene, refuse the scene.
        let got = load(&files("unknown", true, r#"<region surface="shag_pile" x="1" y="1" width="1" height="1"/>"#)).err().unwrap();
        assert!(got.starts_with("surface ") && got.contains("surface.xml: region 1 names the floor surface \"shag_pile\""), "{got}");
        let got = load(&files("grid", false, carpet)).err().unwrap();
        assert!(got.contains("floor regions need a mesh floor"), "{got}");
        // An empty surface file stays the relief it always was.
        assert!(load(&files("empty", true, "")).unwrap().unwrap().relief.is_some());
    }
}
