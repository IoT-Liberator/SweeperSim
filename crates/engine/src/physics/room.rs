// SPDX-License-Identifier: Apache-2.0
//! Building the static world from the scene and placing the robot in it.

use super::*;

impl Worker {
    /// Put the axle at a scene-independent world pose, chassis at `z`.
    pub(super) fn set_down(&mut self, [x, y, yaw]: [f64; 3], z: f64) {
        let [fx, fy] = self.frame_of([x, y, yaw]);
        self.dynamics.hold(fx, fy, yaw, z);
    }

    /// Where the model frame is when the axle is at a world pose.
    pub(super) fn frame_of(&self, [x, y, yaw]: [f64; 3]) -> [f64; 2] {
        let (s, c) = yaw.sin_cos();
        let [ax, ay, _] = self.fit.axle;
        [x - c * ax + s * ay, y - s * ax - c * ay]
    }

    /// Build the static world from the floor plan and the stair edge: the
    /// infinite floor without a plan. A scene with a mesh takes the mesh's
    /// floor and obstacles instead of the grid's, the stair edge with them;
    /// a relief changes the floor's height under the wheels, and floor
    /// regions of a mesh their friction (see `scene::geometry_files`).
    pub(super) fn build_scene(&mut self) {
        self.build_static_scene();
        if let Some(scan) = &self.lidar {
            self.dynamics
                .set_soft(&scan.furnishings, scan.world_in_map().inverse());
            if !scan.furnishings.is_empty() {
                self.update_skins(None);
            }
        } else if !self.dynamics.furnishings.is_empty() {
            self.dynamics
                .set_soft(&[], rapier3d_f64::prelude::Pose::IDENTITY);
        }
        // A bench can change scene while paused, with no following step.
        if let Some(v) = &self.viewer {
            let (run, epoch) = self.truth.identity();
            let skins = self
                .lidar
                .as_ref()
                .map_or(&[][..], |scan| scan.skins.as_slice());
            v.readouts.skin.publish(run, epoch, skins);
        }
    }

    pub(super) fn update_skins(&mut self, start: Option<u64>) {
        if let Some(scan) = &mut self.lidar {
            let to_map = scan.world_in_map();
            scan.begin_skin_span(start);
            for body in &self.dynamics.furnishings {
                let mut skin = body.skin.clone();
                skin.pose = to_map * skin.pose;
                scan.skins.push(skin);
            }
        }
    }

    pub(super) fn build_static_scene(&mut self) {
        self.build_scene_layers();
        if let Some(dock) = self.lidar.as_ref().and_then(|scan| scan.dock.as_ref()) {
            self.dynamics.add_dock(dock, WALL_FRICTION);
        }
    }

    pub(super) fn build_scene_layers(&mut self) {
        let relief = self.lidar.as_ref().and_then(|scan| scan.relief());
        self.dynamics.set_surface(relief.clone());
        self.mesh = None;
        let Some(scan) = &self.lidar else {
            self.dynamics.set_floor(None);
            self.dynamics.set_obstacles(&[]);
            self.walls.clear();
            return;
        };
        if let Some((mesh, map_to_world)) = scan.mesh_frame() {
            self.walls.clear();
            self.dynamics
                .install_mesh(&mesh, map_to_world, WALL_FRICTION);
            // The floor layer has the first named surface's friction; the
            // triangles of floor regions have their own surface's for the
            // rolling parts. Without regions nothing is set.
            self.dynamics.set_floor_regions(&scan.region_friction());
            self.mesh = Some((mesh, map_to_world.inverse()));
            scan.panes()
                .iter()
                .for_each(|pane| self.dynamics.add_box(pane.block));
            return;
        }
        let (width, height, cell, grid, start) = scan.plan();
        let options = grid_boxes::Options::default();
        // A degenerate edge cuts no floor.
        let edge = self
            .edge
            .filter(|e| grid_boxes::open_floor(*e, options).is_ok());
        let plan = grid_boxes::build(width, height, cell, grid, edge, options)
            .expect("Lidar::new checked the floor plan")
            .to_world(start);
        let friction = |kind: grid_boxes::Kind| match kind {
            grid_boxes::Kind::Wall | grid_boxes::Kind::Unknown => WALL_FRICTION,
            // Grid floors and pits share the first named surface's friction.
            grid_boxes::Kind::Floor { .. } | grid_boxes::Kind::Pit => self.fit.floor_friction,
        };
        let block = |slab: &grid_boxes::Slab| dynamics::Block {
            center: slab.center,
            half: slab.half,
            yaw: slab.yaw,
            friction: friction(slab.kind),
        };
        let mut obstacles: Vec<_> = plan
            .slabs
            .iter()
            .filter(|s| matches!(s.kind, grid_boxes::Kind::Wall | grid_boxes::Kind::Unknown))
            .map(block)
            .collect();
        if let Some(surface) = &relief {
            obstacles.extend_from_slice(&surface.fixtures);
        }
        self.dynamics.set_obstacles(&obstacles);
        if let Some(surface) = &relief {
            for &(block, run, high_right) in &surface.thresholds {
                self.dynamics.add_threshold(block, run, high_right);
            }
        }
        // Panes stop the body. Not among the walls: the infrared of the
        // wall sensor goes through them.
        scan.panes()
            .iter()
            .for_each(|pane| self.dynamics.add_box(pane.block));
        self.walls = obstacles;
        let floors: Vec<_> = plan
            .slabs
            .iter()
            .filter(|s| {
                matches!(
                    s.kind,
                    grid_boxes::Kind::Floor { .. } | grid_boxes::Kind::Pit
                )
            })
            .collect();
        let uniform = floors
            .windows(2)
            .all(|w| friction(w[0].kind) == friction(w[1].kind));
        match edge {
            // A uniform floor without an open edge uses one plane collider.
            None if uniform => self.dynamics.set_floor(None),
            Some(edge) if uniform => {
                let open = grid_boxes::Scene {
                    slabs: grid_boxes::open_floor(edge, options).expect("checked above"),
                }
                .to_world(start);
                let blocks: Vec<_> = open.slabs.iter().map(block).collect();
                self.dynamics.set_floor(Some(&blocks));
            }
            // Zones of different friction need their own boxes, seams and
            // all.
            _ => {
                let blocks: Vec<_> = floors.into_iter().map(block).collect();
                self.dynamics.set_floor(Some(&blocks));
            }
        }
    }
}
