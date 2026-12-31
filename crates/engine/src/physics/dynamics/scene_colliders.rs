// SPDX-License-Identifier: Apache-2.0
//! The static world around the robot: mesh, boxes, floor and placement.

use super::*;

impl Dynamics {
    /// Replaces the floor and the obstacles by a mesh's layers, placed in
    /// the world by `map_to_world`: the floor layer with the floor's
    /// friction (the robot model's first named surface; floor regions are
    /// set after, see [`Self::set_floor_regions`]), the obstacle and trim
    /// layers as obstacles of `friction`, which floor rays meet too. With a
    /// relief set (see [`Self::set_surface`]), the floor layer carries it.
    pub fn install_mesh(
        &mut self,
        mesh: &crate::scene::mesh::MeshScene,
        map_to_world: Pose,
        friction: f64,
    ) {
        use crate::scene::mesh::Layer;
        self.set_obstacles(&[]);
        self.set_floor(Some(&[]));
        for (layer, shape) in mesh.layers() {
            let floor = layer == Layer::Floor;
            let mut collider = ColliderBuilder::new(shape.clone())
                .position(map_to_world)
                .friction(if floor { self.floor_friction } else { friction })
                .friction_combine_rule(CoefficientCombineRule::Min)
                .collision_groups(SCENE)
                .user_data(if floor { 0 } else { OBSTACLE });
            if floor && self.hooks.surface.is_some() {
                collider = collider.active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS);
            }
            let handle = self.colliders.insert(collider.build());
            if floor {
                self.floor.push(handle);
                if self.hooks.surface.is_some() {
                    self.mesh_floor = Some((handle, map_to_world.translation.z));
                }
            } else {
                self.obstacles.push(handle);
                self.ramps.push(handle);
                if layer == Layer::Trim {
                    self.mesh_trim = Some(handle);
                }
            }
        }
    }

    /// Adds a wall or another box that stands on the floor.
    pub fn add_box(&mut self, block: Block) {
        let handle = self.add_static(block, OBSTACLE);
        self.obstacles.push(handle);
    }

    /// All its pieces are removed on the next scene change, even for a mesh.
    /// The low plate supports the caster and reflects cliff rays, without
    /// counting as a wall contact when a wheel runs over it.
    pub(crate) fn add_dock(&mut self, dock: &crate::dock::Dock, wall_friction: f64) {
        let walls = dock.walls.iter().map(|wall| (wall, false));
        for (block, floor) in walls.chain([(&dock.plate, true)]) {
            let [x, y, z] = block.size.map(|v| v * 0.5);
            let collider = ColliderBuilder::cuboid(x, y, z)
                .position(block.pose)
                .friction(if floor {
                    self.floor_friction
                } else {
                    wall_friction
                })
                .friction_combine_rule(CoefficientCombineRule::Min)
                .collision_groups(SCENE)
                .user_data(if floor { 0 } else { OBSTACLE })
                .build();
            let handle = self.colliders.insert(collider);
            self.obstacles.push(handle);
            self.ramps.push(handle);
        }
    }

    /// Adds a threshold strip: a convex trapezoid in its section, `block`'s
    /// size, with a bevel of horizontal `run` on both long sides, or with
    /// `high_right` on the left one only (the strip's local -Y is the right
    /// side looking along it, +X). Floor rays meet it.
    pub fn add_threshold(&mut self, block: Block, run: f64, high_right: bool) {
        let shape = block
            .threshold_shape(run, high_right)
            .expect("positive strip dimensions");
        let handle = self.add_static(block, OBSTACLE);
        self.colliders[handle].set_shape(shape);
        self.ramps.push(handle);
        self.obstacles.push(handle);
    }

    /// Replaces every box added with [`Self::add_box`], and a mesh's
    /// obstacle layers, by these.
    pub fn set_obstacles(&mut self, blocks: &[Block]) {
        self.ramps.clear();
        self.mesh_trim = None;
        for handle in std::mem::take(&mut self.obstacles) {
            self.remove_static(handle);
        }
        for &block in blocks {
            self.add_box(block);
        }
    }

    /// Replaces the floor by the given boxes, or with `None` by the default
    /// infinite floor. The default floor, once in place, stays the same
    /// collider: a scene without a stair edge leaves the robot's floor
    /// contacts exactly as they were.
    pub fn set_floor(&mut self, blocks: Option<&[Block]>) {
        // Regions belong to the floor collider being replaced.
        self.set_floor_regions(&[]);
        if blocks.is_none() && self.default_floor {
            return;
        }
        self.mesh_floor = None;
        for handle in std::mem::take(&mut self.floor) {
            self.remove_static(handle);
        }
        self.default_floor = blocks.is_none();
        let default = [Block {
            friction: self.floor_friction,
            ..DEFAULT_FLOOR
        }];
        for &block in blocks.unwrap_or(&default) {
            let handle = self.add_static(block, 0);
            if self.hooks.surface.is_some() && (block.center[2] + block.half[2]).abs() < 1e-9 {
                self.colliders[handle].set_active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS);
            }
            self.floor.push(handle);
        }
    }

    /// Gives triangles of the mesh's floor layer (by index, with their
    /// coefficient) a friction of their own for the rolling parts (see
    /// [`Hooks::grip`]); empty clears them. With regions the shoulders join
    /// the treads in the contact-modification hook; without, no collider's
    /// flags change. The floor collider's own flag is never touched: it
    /// marks a floor that carries the relief (`relieve`, `step`,
    /// `floor_ray`). Call after `install_mesh`; replacing the floor clears
    /// the regions.
    pub fn set_floor_regions(&mut self, friction: &[(u32, f64)]) {
        if self.hooks.regions.take().is_some() {
            for &shoulder in &self.hooks.shoulders {
                let hooks =
                    self.colliders[shoulder].active_hooks() - ActiveHooks::MODIFY_SOLVER_CONTACTS;
                self.colliders[shoulder].set_active_hooks(hooks);
            }
        }
        if friction.is_empty() {
            return;
        }
        let floor = *self
            .floor
            .iter()
            .find(|&&handle| self.colliders[handle].shape().as_trimesh().is_some())
            .expect("floor regions need a mesh floor");
        for &shoulder in &self.hooks.shoulders {
            let hooks =
                self.colliders[shoulder].active_hooks() | ActiveHooks::MODIFY_SOLVER_CONTACTS;
            self.colliders[shoulder].set_active_hooks(hooks);
        }
        self.hooks.regions = Some(FloorRegions {
            floor,
            friction: friction.iter().copied().collect(),
        });
    }

    /// Sets the scene's floor relief, before its floor is built: the floor
    /// built after it carries it. A relief that appears under a robot
    /// standing on bare floor lifts the robot by the relief's height under
    /// the model origin.
    pub fn set_surface(
        &mut self,
        surface: Option<std::sync::Arc<crate::scene::floor_relief::Surface>>,
    ) {
        if self.hooks.surface.is_some() || surface.is_some() {
            // Recreate even the cached infinite floor when changing profiles.
            self.default_floor = false;
        }
        if self.hooks.surface.is_none() {
            if let Some(profile) = &surface {
                let [x, y, _] = self.state.origin;
                let dz = profile.profile(x, y)[0];
                if dz != 0.0 {
                    for &handle in &self.links {
                        let body = &mut self.bodies[handle];
                        body.set_translation(body.translation() + Vector::Z * dz, true);
                    }
                    self.state = self.state_with_contacts(self.state.attitude[2]);
                }
            }
        }
        self.hooks.surface = surface;
        self.hooks.shift = 0.0;
    }

    pub(super) fn add_static(&mut self, block: Block, kind: u128) -> ColliderHandle {
        let [x, y, z] = block.half;
        self.colliders.insert(
            ColliderBuilder::cuboid(x, y, z)
                .position(Pose::from_parts(
                    Vector::from(block.center),
                    Rotation::from_rotation_z(block.yaw),
                ))
                .friction(block.friction)
                .friction_combine_rule(CoefficientCombineRule::Min)
                .collision_groups(SCENE)
                .user_data(kind)
                .build(),
        )
    }

    pub(super) fn remove_static(&mut self, handle: ColliderHandle) {
        self.colliders.remove(
            handle,
            &mut self.islands,
            &mut self.bodies,
            &mut self.soft_bodies,
            false,
        );
    }

    /// Moves the robot so that its model frame stands at `(x, y)` with
    /// heading `yaw`, keeping its height, roll and pitch and its joint
    /// positions and clearing its velocities. Meant for the start of a run.
    pub fn place(&mut self, x: f64, y: f64, yaw: f64) {
        let frame = self.frame();
        let (_, pitch, roll) = frame.rotation.to_euler(EulerRot::ZYX);
        let target = Pose::from_parts(
            Vector::new(x, y, frame.translation.z),
            Rotation::from_euler(EulerRot::ZYX, yaw, pitch, roll),
        );
        let shift = target * self.frame().inverse();
        for &handle in &self.links {
            let body = &mut self.bodies[handle];
            body.set_position(shift * *body.position(), true);
            body.set_linvel(Vector::ZERO, true);
            body.set_angvel(Vector::ZERO, true);
        }
        if let Some((multibody, _)) = self.multibody_joints.get_mut(self.swivel) {
            multibody.generalized_velocity_mut().fill(0.0);
        }
        self.velocities.fill((Vector::ZERO, Vector::ZERO));
        self.state = self.state_with_contacts(yaw);
    }
}
