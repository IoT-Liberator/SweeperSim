// SPDX-License-Identifier: Apache-2.0
//! Faults, pushes and test rigs that act on the mechanics from outside.

use super::*;

impl Dynamics {
    pub(crate) fn open_wheel(&mut self, side: usize, open: bool) {
        self.open[side] = open;
    }

    pub(crate) fn push(&mut self, force: [f64; 2]) {
        self.push = Vector::new(force[0], force[1], 0.);
    }

    /// Take the chassis to a level pose of the model frame and keep it there,
    /// as a hand does: a critically damped pull that also carries the weight.
    /// The wheels hang and turn freely. `None` lets go.
    pub(crate) fn hand(&mut self, at: Option<[f64; 4]>) {
        self.held = at.map(|[x, y, yaw, z]| {
            Pose::from_parts(
                Vector::new(x, y, z),
                Rotation::from_euler(EulerRot::ZYX, yaw, 0., 0.),
            )
        });
    }

    /// The push and the hand, on the chassis, for the coming step.
    pub(super) fn external_forces(&mut self) {
        /// How fast the hand corrects, rad/s.
        const STIFFNESS: f64 = 10.0;
        /// Radius of gyration of the robot, m.
        const GYRATION: f64 = 0.11;
        if self.push == Vector::ZERO && self.held.is_none() {
            if self.forced {
                let chassis = &mut self.bodies[self.links[0]];
                chassis.reset_forces(true);
                chassis.reset_torques(true);
                self.forced = false;
            }
            return;
        }
        let (mut force, mut torque) = (self.push, Vector::ZERO);
        if let Some(target) = self.held {
            let mass: f64 = self.links.iter().map(|&l| self.bodies[l].mass()).sum();
            let frame = self.frame();
            let velocity = self.velocity_at(0, frame.translation);
            let spin = self.velocities[0].1;
            let pull = STIFFNESS * STIFFNESS * (target.translation - frame.translation)
                - 2. * STIFFNESS * velocity;
            force += mass * (pull + Vector::new(0., 0., GRAVITY));
            let (axis, angle) = (target.rotation * frame.rotation.inverse()).to_axis_angle();
            let angle = if angle > std::f64::consts::PI {
                angle - std::f64::consts::TAU
            } else {
                angle
            };
            torque += mass
                * GYRATION
                * GYRATION
                * (STIFFNESS * STIFFNESS * angle * axis - 2. * STIFFNESS * spin);
        }
        let chassis = &mut self.bodies[self.links[0]];
        chassis.reset_forces(true);
        chassis.reset_torques(true);
        chassis.add_force(force, true);
        chassis.add_torque(torque, true);
        self.forced = true;
    }

    /// Set the robot at a level pose of its model frame with the chassis at
    /// rest, as a hand does. The wheels keep turning.
    pub(crate) fn hold(&mut self, x: f64, y: f64, yaw: f64, z: f64) {
        let target = Pose::from_parts(
            Vector::new(x, y, z),
            Rotation::from_euler(EulerRot::ZYX, yaw, 0., 0.),
        );
        let shift = target * self.frame().inverse();
        for &handle in &self.links {
            let body = &mut self.bodies[handle];
            body.set_position(shift * *body.position(), true);
            body.set_linvel(Vector::ZERO, true);
            body.set_angvel(Vector::ZERO, true);
        }
        let root = self
            .multibody_joints
            .rigid_body_link(self.links[0])
            .map(|r| r.multibody);
        if let Some(multibody) = root.and_then(|i| self.multibody_joints.get_multibody_mut(i)) {
            multibody
                .generalized_velocity_mut()
                .rows_mut(0, 6)
                .fill(0.0);
        }
        self.velocities.fill((Vector::ZERO, Vector::ZERO));
        self.state = self.state_with_contacts(yaw);
    }

    /// A bench clamp at the gearbox output. Ten N·m of static friction
    /// overwhelms the motor and tyre torques, including during reversal.
    /// The joint remains in the solve and still reacts against the chassis.
    pub(crate) fn block_wheel(&mut self, side: usize, blocked: bool) {
        let wheel = &self.wheels[side];
        let (body, id) = self.multibody_joints.get_mut(wheel.joint).unwrap();
        let dof = body.link(id).unwrap().assembly_id();
        body.frictions_mut()[dof] = if blocked { 10. } else { wheel.friction };
    }

    /// Bench probe on the physical cap, independent of the commanded switch.
    /// Two newtons exceed the S50 spring's force at the estimated trigger.
    #[cfg(test)]
    pub(crate) fn press_cap(&mut self, pressed: bool) {
        let cap = crate::description::s50()
            .model
            .links
            .iter()
            .position(|l| l.name == "lds_cap")
            .unwrap();
        let body = &mut self.bodies[self.links[cap]];
        body.reset_forces(true);
        if pressed {
            body.add_force(-2. * Vector::Z, true);
        }
    }
}
