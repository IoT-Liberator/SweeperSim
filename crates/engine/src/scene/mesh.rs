// SPDX-License-Identifier: Apache-2.0
//! Static triangle scene in map coordinates: metres, +X right, +Y up as in
//! the occupancy grid (bottom-up), +Z up. Three layers: the floor the robot
//! stands on, obstacles, and an optional trim layer, which is an obstacle
//! layer of its own so that contacts with it can be told apart. The file
//! names the grid it belongs to; the grid stays the map's coordinate
//! reference. See `docs/scene-format.md`, "Static mesh".
use rapier3d_f64::prelude::*;
use std::path::Path;
use sweepersim_error::{Context, Error};

/// Largest mesh file read, bytes.
const MAX_FILE: u64 = 256 << 20;

pub struct MeshScene {
    pub floor: SharedShape,
    pub walls: Option<SharedShape>,
    pub trim: Option<SharedShape>,
    /// Lowest and highest point of the floor layer, m.
    floor_span: [f64; 2],
}

/// One layer: a triangle count line, then that many lines of nine
/// coordinates (three XYZ corners). A count of zero is an empty layer.
fn layer(lines: &mut std::str::Lines<'_>, name: &str) -> Result<Option<SharedShape>, Error> {
    let n = lines
        .next()
        .and_then(|s| s.trim().parse::<usize>().ok())
        .ok_or_else(|| Error::damaged(format!("missing {name} triangle count")))?;
    if n == 0 {
        return Ok(None);
    }
    // Room is made as the triangles come: the count is only the file's word.
    let mut vertices = Vec::new();
    let mut faces = Vec::new();
    for k in 0..n {
        let v = lines
            .next()
            .ok_or_else(|| Error::damaged(format!("{name} has fewer than {n} triangles")))?
            .split_whitespace()
            .map(str::parse::<f64>)
            .collect::<Result<Vec<_>, _>>()
            .context(format!("{name} triangle {k}"))?;
        if v.len() != 9 || !v.iter().all(|x| x.is_finite()) {
            return Err(Error::damaged(format!(
                "{name} triangle {k}: expected nine finite coordinates"
            )));
        }
        let i = vertices.len() as u32;
        for p in v.chunks_exact(3) {
            vertices.push(Vector::new(p[0], p[1], p[2]))
        }
        faces.push([i, i + 1, i + 2]);
    }
    SharedShape::trimesh_with_flags(
        vertices,
        faces,
        TriMeshFlags::MERGE_DUPLICATE_VERTICES | TriMeshFlags::FIX_INTERNAL_EDGES,
    )
    .map(Some)
    .context(name)
}

impl MeshScene {
    /// Read a `mesh1` file. Its header must name exactly this grid.
    pub fn load(
        path: &Path,
        width: usize,
        height: usize,
        cell: f64,
        grid: &str,
    ) -> Result<Self, Error> {
        let file = std::fs::File::open(path)
            .map_err(|e| Error::io(format!("mesh {}: {e}", path.display()), e))?;
        let mut text = String::new();
        std::io::Read::read_to_string(&mut std::io::Read::take(file, MAX_FILE + 1), &mut text)
            .map_err(|e| Error::io(format!("mesh {}: {e}", path.display()), e))?;
        if text.len() as u64 > MAX_FILE {
            return Err(Error::damaged(format!(
                "mesh {}: larger than {MAX_FILE} bytes",
                path.display()
            )));
        }
        Self::parse(&text, width, height, cell, grid).context(format!("mesh {}", path.display()))
    }

    /// The text format: `mesh1 W H CELL GRID` on the first line (`CELL` as
    /// Rust prints the scene's cell size), then the floor, obstacle and trim
    /// layers. The floor may not be empty.
    pub fn parse(
        text: &str,
        width: usize,
        height: usize,
        cell: f64,
        grid: &str,
    ) -> Result<Self, Error> {
        let mut lines = text.lines();
        let header = lines.next().unwrap_or_default();
        if !header.starts_with("mesh1 ") {
            return Err(Error::damaged("not a mesh1 file"));
        }
        if header != format!("mesh1 {width} {height} {cell} {grid}") {
            return Err(Error::damaged("made for another grid than the scene's"));
        }
        let floor = layer(&mut lines, "floor")?
            .ok_or_else(|| Error::damaged("the floor layer is empty"))?;
        let walls = layer(&mut lines, "obstacle layer")?;
        let trim = layer(&mut lines, "trim layer")?;
        if lines.any(|l| !l.trim().is_empty()) {
            return Err(Error::damaged("text after the trim layer"));
        }
        Ok(Self::new(floor, walls, trim))
    }

    pub fn new(floor: SharedShape, walls: Option<SharedShape>, trim: Option<SharedShape>) -> Self {
        let aabb = floor.compute_local_aabb();
        Self {
            floor,
            walls,
            trim,
            floor_span: [aabb.mins.z, aabb.maxs.z],
        }
    }

    /// Floor, obstacles and trim, in this order, the empty ones left out.
    pub fn layers(&self) -> impl Iterator<Item = (Layer, &SharedShape)> {
        std::iter::once((Layer::Floor, &self.floor))
            .chain(self.walls.iter().map(|s| (Layer::Obstacle, s)))
            .chain(self.trim.iter().map(|s| (Layer::Trim, s)))
    }

    /// Height of the highest floor surface at `(x, y)`, map frame; none
    /// where the floor layer has no triangle.
    pub fn floor_height(&self, x: f64, y: f64) -> Option<f64> {
        // Look down from 1 m, or from 1 m above the floor layer's top when
        // that is higher.
        let [low, high] = self.floor_span;
        let top = if high < 1.0 { 1.0 } else { high + 1.0 };
        let ray = Ray::new(Vector::new(x, y, top), -Vector::Z);
        self.floor
            .cast_local_ray(&ray, top - low + 1.0, false)
            .map(|d| top - d)
    }

    /// Whether a vertical cylinder of `radius` about `(x, y)`, from `band[0]`
    /// to `band[1]` above the floor there, is clear of every layer. False
    /// where there is no floor.
    pub fn clear(&self, x: f64, y: f64, radius: f64, band: [f64; 2]) -> bool {
        let Some(z) = self.floor_height(x, y) else {
            return false;
        };
        let half = (band[1] - band[0]) / 2.0;
        if !(radius > 0.0 && half > 0.0) {
            return false;
        }
        let shape = SharedShape::cylinder(half, radius);
        // Parry's cylinder stands along Y; a quarter turn about X stands it up.
        let pose = Pose::from_parts(
            Vector::new(x, y, z + band[0] + half),
            Rotation::from_rotation_x(std::f64::consts::FRAC_PI_2),
        );
        self.layers().all(|(_, s)| {
            rapier3d_f64::parry::query::intersection_test(&Pose::IDENTITY, &**s, &pose, &*shape)
                .is_ok_and(|hit| !hit.intersecting)
        })
    }

    /// Distance along a ray to the first surface of any layer within `max`,
    /// map frame. `dir` is a unit vector: distances count in its length.
    pub fn ray(&self, origin: [f64; 3], dir: [f64; 3], max: f64) -> Option<f64> {
        let ray = Ray::new(Vector::from(origin), Vector::from(dir));
        self.layers()
            .filter_map(|(_, s)| s.cast_local_ray(&ray, max, false))
            .reduce(f64::min)
    }
}

/// What a layer is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layer {
    Floor,
    Obstacle,
    Trim,
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A layer from `x0 y0 z0 x1 y1 z1 x2 y2 z2` rows.
    pub(crate) fn patch(rows: &[[f64; 9]]) -> SharedShape {
        let text: String = std::iter::once(rows.len().to_string())
            .chain(rows.iter().map(|r| r.map(|v| v.to_string()).join(" ")))
            .collect::<Vec<_>>()
            .join("\n");
        layer(&mut text.lines(), "test").unwrap().unwrap()
    }

    /// A square of floor from (0, 0) to (s, s) at height z.
    pub(crate) fn square(s: f64, z: f64) -> [[f64; 9]; 2] {
        [
            [0., 0., z, s, 0., z, s, s, z],
            [0., 0., z, s, s, z, 0., s, z],
        ]
    }

    #[test]
    fn a_count_that_the_file_does_not_hold_is_refused() {
        let text = "1000000000000000000\n0 0 0 1 0 0 1 1 0";
        let refused = layer(&mut text.lines(), "floor").map(|_| ()).unwrap_err();
        assert_eq!(
            refused.to_string(),
            "floor has fewer than 1000000000000000000 triangles"
        );
    }

    #[test]
    fn low_trim_is_below_a_level_laser_but_met_by_lower_rays_and_the_body() {
        let scene = MeshScene::new(
            patch(&square(3., 0.)),
            Some(patch(&[
                [2., 0., 0., 2., 3., 0., 2., 3., 1.],
                [2., 0., 0., 2., 3., 1., 2., 0., 1.],
            ])),
            Some(patch(&[
                [1., 0., 0., 1., 3., 0., 1., 3., 0.02],
                [1., 0., 0., 1., 3., 0.02, 1., 0., 0.02],
            ])),
        );
        let band = [0.009, 0.091];
        assert!(scene.clear(0.5, 1., 0.17, band));
        assert!(!scene.clear(0.95, 1., 0.17, band));
        // A band above the trim clears it.
        assert!(scene.clear(0.95, 1., 0.17, [0.03, 0.09]));
        // No floor, no place.
        assert!(!scene.clear(3.5, 1., 0.17, band));
        for (height, distance) in [(0.088, 1.5), (0.01, 0.5)] {
            let d = scene.ray([0.5, 1., height], [1., 0., 0.], 4.).unwrap();
            assert!((d - distance).abs() < 1e-8, "{d}");
        }
        // Looking down sees the floor.
        assert!((scene.ray([0.5, 1., 0.088], [0., 0., -1.], 4.).unwrap() - 0.088).abs() < 1e-12);
        assert_eq!(scene.floor_height(1.5, 2.5), Some(0.));
        assert_eq!(scene.floor_height(-0.5, 2.5), None);
    }

    #[test]
    fn the_file_names_its_grid_and_has_three_layers() {
        let grid = "..#.";
        let floor = "2\n0 0 0 1 0 0 1 1 0\n0 0 0 1 1 0 0 1 0";
        let good = format!("mesh1 2 2 0.5 {grid}\n{floor}\n0\n0\n");
        let scene = MeshScene::parse(&good, 2, 2, 0.5, grid).unwrap();
        assert!(scene.walls.is_none() && scene.trim.is_none());
        assert_eq!(scene.layers().count(), 1);
        for (text, error) in [
            (
                format!("mesh1 2 2 0.5 .#..\n{floor}\n0\n0\n"),
                "another grid",
            ),
            (
                format!("mesh1 2 2 0.50 {grid}\n{floor}\n0\n0\n"),
                "another grid",
            ),
            (
                format!("mesh2 2 2 0.5 {grid}\n{floor}\n0\n0\n"),
                "not a mesh1",
            ),
            (
                format!("mesh1 2 2 0.5 {grid}\n0\n0\n0\n"),
                "floor layer is empty",
            ),
            (
                format!("mesh1 2 2 0.5 {grid}\n{floor}\n0\n"),
                "missing trim",
            ),
            (
                format!("mesh1 2 2 0.5 {grid}\n3\n0 0 0 1 0 0 1 1 0\n"),
                "fewer than 3",
            ),
            (
                format!("mesh1 2 2 0.5 {grid}\n1\n0 0 0 1 0 0 1 1\n0\n0\n"),
                "nine finite",
            ),
            (
                format!("mesh1 2 2 0.5 {grid}\n1\n0 0 0 1 0 0 1 1 inf\n0\n0\n"),
                "nine finite",
            ),
            (
                format!("mesh1 2 2 0.5 {grid}\n{floor}\n0\n0\n1\n"),
                "after the trim",
            ),
        ] {
            let got = MeshScene::parse(&text, 2, 2, 0.5, grid)
                .err()
                .map_or_else(String::new, |e| e.to_string());
            assert!(got.contains(error), "{got:?} lacks {error:?}");
        }
    }
}
