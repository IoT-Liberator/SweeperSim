// SPDX-License-Identifier: Apache-2.0
//! Whether a robot's body finds room at a place in the scene.

use super::*;

impl Lidar {
    #[cfg(test)]
    pub fn can_place(&self, pose: [f64; 3], radius: f64) -> bool {
        self.can_place_for(pose, radius, &crate::description::s50().model)
    }

    /// Check a circular footprint centred on the world axle. The map edge,
    /// unknown cells and occupied cells exclude overlap. Tangency is allowed.
    pub(crate) fn can_place_for(
        &self,
        pose: [f64; 3],
        radius: f64,
        model: &crate::description::Model,
    ) -> bool {
        let [x, y, _] = map_pose(self.start, pose);
        if let Some(dock) = &self.dock {
            // The caster rides onto the plate. Only the walls block the
            // shell, so the seated pose remains a legal placement.
            for block in &dock.walls {
                let p = block
                    .pose
                    .inverse_transform_point([pose[0], pose[1], 0.].into());
                let dx = p.x.abs() - block.size[0] * 0.5;
                let dy = p.y.abs() - block.size[1] * 0.5;
                if dx.max(0.).hypot(dy.max(0.)) < radius || (dx < 0. && dy < 0.) {
                    return false;
                }
            }
        }
        let band = body_band(model);
        if !self.furnishings.is_empty() {
            let z = self.mesh().and_then(|m| m.floor_height(x, y)).unwrap_or(0.);
            if self
                .furnishings
                .iter()
                .any(|b| b.overlaps(x, y, z, band, radius))
            {
                return false;
            }
        }
        if self.panes().iter().map(|p| &p.block).any(|p| {
            let in_band = p.center[2] - p.half[2] < band[1] && p.center[2] + p.half[2] > band[0];
            in_band && overlaps_disc(p, [pose[0], pose[1]], radius)
        }) {
            return false;
        }
        if let Some(mesh) = self.ground.as_ref().and_then(|g| g.mesh.as_ref()) {
            // The body's own volume against every layer of the mesh.
            return mesh.clear(x, y, radius, body_band(model));
        }
        // Low strips of a relief stop the body but not the laser.
        if let Some(surface) = self.ground.as_ref().and_then(|g| g.relief.as_ref()) {
            if surface
                .fixtures
                .iter()
                .any(|strip| overlaps_disc(strip, [pose[0], pose[1]], radius))
            {
                return false;
            }
        }
        if radius < 0.0
            || x - radius < 0.0
            || y - radius < 0.0
            || x + radius > self.width as f64 * self.cell
            || y + radius > self.height as f64 * self.cell
        {
            return false;
        }
        let span = |p: f64| {
            ((p - radius) / self.cell).floor() as isize
                ..=((p + radius) / self.cell).floor() as isize
        };
        for j in span(y) {
            for i in span(x) {
                if matches!(self.tile(i, j), b'#' | b'?') {
                    let left = i as f64 * self.cell;
                    let bottom = j as f64 * self.cell;
                    let dx = x - x.clamp(left, left + self.cell);
                    let dy = y - y.clamp(bottom, bottom + self.cell);
                    if radius == 0.0 || dx * dx + dy * dy < radius * radius {
                        return false;
                    }
                }
            }
        }
        true
    }
}

/// Whether a disc in plan reaches into a box standing on the floor.
fn overlaps_disc(block: &crate::physics::dynamics::Block, [x, y]: [f64; 2], radius: f64) -> bool {
    let (s, c) = block.yaw.sin_cos();
    let (dx, dy) = (x - block.center[0], y - block.center[1]);
    let u = (dx * c + dy * s).abs() - block.half[0];
    let v = (dy * c - dx * s).abs() - block.half[1];
    u.max(0.0).hypot(v.max(0.0)) < radius || (u < 0.0 && v < 0.0)
}

/// Heights above the floor between which the chassis link's collision
/// shapes lie, m: the band a mesh scene checks for room at a placement.
pub(super) fn body_band(model: &crate::description::Model) -> [f64; 2] {
    use crate::description::Shape;
    let link = &model.links[0];
    let mut band = [f64::INFINITY, f64::NEG_INFINITY];
    for c in &link.collisions {
        let z = link.pose[2] + c.pose[2];
        let half = match c.shape {
            Shape::Cylinder { length, .. } if c.pose[3] == 0.0 && c.pose[4] == 0.0 => length / 2.0,
            Shape::Cylinder { radius, length } => radius.max(length / 2.0),
            Shape::Sphere { radius } => radius,
            // A tilted box reaches as far up and down as its turned edges do.
            Shape::Box { size } => {
                let up = crate::description::rotation(c.pose)[2];
                (0..3).map(|i| up[i].abs() * size[i] / 2.0).sum()
            }
        };
        band = [band[0].min(z - half), band[1].max(z + half)];
    }
    band
}
