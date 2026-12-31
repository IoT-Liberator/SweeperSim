// SPDX-License-Identifier: Apache-2.0
//! The scene's soft furniture: that it stands clear of the solid scene, and
//! its skins from one physics span to the next.

use super::*;
use sweepersim_error::Error;

impl Lidar {
    /// Match the static geometry installed by the physics worker. A mesh
    /// replaces the grid, including its invisible frame. Surface strips
    /// are in the worker's world coordinates, all other tests in map space.
    pub(super) fn check_furnishings(&self) -> Result<(), Error> {
        use rapier3d_f64::prelude::{Cuboid, Pose, Rotation, Vector};
        let grid = if self.mesh().is_none() {
            Some(crate::scene::grid_boxes::build(
                self.width,
                self.height,
                self.cell,
                &self.grid,
                None,
                crate::scene::grid_boxes::Options::default(),
            )?)
        } else {
            None
        };
        for (i, body) in self.furnishings.iter().enumerate() {
            let label = format!("<{}> #{}", body.element(), i + 1);
            for pane in self.panes().iter().map(|p| &p.block) {
                let turn = Rotation::from_rotation_z(pane.yaw);
                let pose = self.world_in_map() * Pose::from_parts(Vector::from(pane.center), turn);
                if body.penetrates(&pose, &Cuboid::new(Vector::from(pane.half))) {
                    return Err(Error::fault(format!("{label} overlaps surface glass")));
                }
            }
            if let Some(mesh) = self.mesh() {
                body.check_mesh(mesh)
                    .map_err(|e| Error::fault(format!("{label} {e}")).caused_by(e))?;
                continue;
            }
            if let Some(plan) = &grid {
                for slab in &plan.slabs {
                    if !matches!(
                        slab.kind,
                        crate::scene::grid_boxes::Kind::Wall
                            | crate::scene::grid_boxes::Kind::Unknown
                    ) {
                        continue;
                    }
                    let pose = Pose::from_translation(Vector::from(slab.center));
                    if body.penetrates(&pose, &Cuboid::new(Vector::from(slab.half))) {
                        return Err(Error::fault(format!(
                            "{label} overlaps grid {:?}",
                            slab.kind
                        )));
                    }
                }
                // The worker installs a single thick support block under
                // the grid. A thin per-cell slab misses a buried box.
                let floor = crate::physics::dynamics::DEFAULT_FLOOR;
                let pose = self.world_in_map() * Pose::from_translation(Vector::from(floor.center));
                if body.penetrates(&pose, &Cuboid::new(Vector::from(floor.half))) {
                    return Err(Error::fault(format!("{label} overlaps the grid floor")));
                }
            }
            if let Some(surface) = self.relief() {
                for ([x, y], [u, v], z) in surface.platform_bounds() {
                    let half = Vector::new(u - x, v - y, z) * 0.5;
                    let pose = Pose::from_translation(Vector::new(x, y, 0.) + half);
                    if body.penetrates(&pose, &Cuboid::new(half)) {
                        return Err(Error::fault(format!("{label} overlaps surface platform")));
                    }
                }
                let pose = |block: &crate::physics::dynamics::Block| {
                    self.world_in_map()
                        * Pose::from_parts(
                            Vector::from(block.center),
                            Rotation::from_rotation_z(block.yaw),
                        )
                };
                for block in &surface.fixtures {
                    if body.penetrates(&pose(block), &Cuboid::new(Vector::from(block.half))) {
                        return Err(Error::fault(format!("{label} overlaps surface skirting")));
                    }
                }
                for &(block, run, high_right) in &surface.thresholds {
                    let threshold = block.threshold_shape(run, high_right);
                    let shape = threshold
                        .as_ref()
                        .and_then(|s| s.as_support_map())
                        .ok_or_else(|| {
                            Error::fault(format!("{label} cannot check a degenerate threshold"))
                        })?;
                    if body.penetrates(&pose(&block), shape) {
                        return Err(Error::fault(format!("{label} overlaps surface threshold")));
                    }
                }
            }
        }
        Ok(())
    }

    pub(crate) fn begin_skin_span(&mut self, start: Option<u64>) {
        if let Some(tick) = start {
            self.skin_start = tick;
            std::mem::swap(&mut self.before, &mut self.skins);
        } else {
            self.before.clear();
        }
        self.skins.clear();
    }
}
