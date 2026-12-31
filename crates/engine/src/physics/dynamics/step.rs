// SPDX-License-Identifier: Apache-2.0
//! One step of the dynamics: the motors, stops, springs and floor are set as
//! the step starts, the solver runs, and the state is read back.

use super::*;

impl Dynamics {
    /// Advance [`DT`] with each wheel's motor given as target speed and
    /// damping, its torque at most `torque_limit`.
    pub(super) fn integrate(&mut self, motors: [(f64, f64); 2], torque_limit: f64) {
        // Rapier engages a stop only in a substep that starts past it, so a
        // joint running into its stop overshoots by up to a substep's
        // travel: 0.24 mm for the bumper shell meeting a post off its
        // centre line at 0.3 m/s, 0.35 mm at 0.42 m/s. The stop a joint
        // runs towards is moved in by a substep's travel at its speed at
        // the start of the step; the joint stops on its limit and the stop
        // goes back out as it slows. A joint resting on its stop keeps a
        // small speed into it (see STOP_FREQUENCY), a hanging wheel 0.3 mm/s,
        // which moves the stop in by a fifth of a micrometre.
        let substep = DT / self.params.num_solver_iterations as f64;
        for stop in &self.stops {
            let (_, speed) = self.joint(stop.joint);
            let [lo, hi] = stop.limits;
            let reach = (speed.abs() * substep).min((hi - lo) / 2.0);
            let limits = if speed < 0.0 {
                [lo + reach, hi]
            } else {
                [lo, hi - reach]
            };
            let (multibody, id) = self
                .multibody_joints
                .get_mut(stop.joint)
                .expect("built in new");
            let link = multibody.link_mut(id).expect("built in new");
            link.joint.data.set_limits(stop.axis, limits);
        }
        for ((wheel, (target, damping)), open) in self.wheels.iter().zip(motors).zip(self.open) {
            let torque_limit = if open { 0. } else { torque_limit };
            let (multibody, id) = self
                .multibody_joints
                .get_mut(wheel.joint)
                .expect("built in new");
            let joint = &mut multibody.link_mut(id).expect("built in new").joint.data;
            // A connected motor can brake against the direction of drive.
            // There is no measured driver current limit.
            joint.set_motor_model(JointAxis::AngX, MotorModel::ForceBased);
            joint.set_motor_velocity(JointAxis::AngX, target, damping);
            joint.set_motor_max_force(JointAxis::AngX, torque_limit);
        }
        // A spring preloaded against a stop, as the bumper shell's 0.5 N
        // forward, would rest on the stop. Rapier holds a joint on a stop as
        // a soft constraint that lets the robot creep while it carries a
        // load: 1.2 µm/s standing still with the S50's preload on its 2 kHz
        // stop, 0.3 µm/s on a 4 kHz one, and from 10 kHz the shell chatters.
        // The spring force instead follows the model's line from
        // PRELOAD_RAMP of travel in, and over that first stretch a line
        // from zero at the stop up to it: a load below the preload moves the
        // shell by up to PRELOAD_RAMP (20 µm), where the real shell would not
        // move at all, and the stop carries nothing at rest. Each line is a
        // Rapier spring, integrated implicitly; the step takes the steep one
        // only while the joint stays on it for the whole step at its speed.
        for preload in &self.preloads {
            let (position, speed) = self.joint(preload.joint);
            if let Some(lever) = preload.loaded {
                // The stop is a stiff spring from the model position on, on
                // top of the joint's own: unlike a limit under load it does
                // not let the robot creep or the wheel chatter.
                let past = -preload.reference.signum();
                let on = (position * past).max((position + speed * DT) * past) >= 0.0;
                let extra = if on {
                    LOADED_STOP_STIFFNESS * lever * lever
                } else {
                    0.0
                };
                let stiffness = preload.stiffness + extra;
                let reference = preload.stiffness * preload.reference / stiffness;
                let (multibody, id) = self
                    .multibody_joints
                    .get_mut(preload.joint)
                    .expect("built in new");
                let link = multibody.link_mut(id).expect("built in new");
                link.joint.set_spring(preload.axis, stiffness, reference);
                continue;
            }
            let away = preload.reference.signum();
            // Travel away from the stop, now and at the end of the step.
            let travel = (-position * away).max(-(position + speed * DT) * away);
            let (stiffness, reference) = if travel <= PRELOAD_RAMP {
                (
                    preload.stiffness * (1.0 + preload.reference.abs() / PRELOAD_RAMP),
                    0.0,
                )
            } else {
                (preload.stiffness, preload.reference)
            };
            let (multibody, id) = self
                .multibody_joints
                .get_mut(preload.joint)
                .expect("built in new");
            multibody
                .link_mut(id)
                .expect("built in new")
                .joint
                .set_spring(preload.axis, stiffness, reference);
        }
        if let Some(surface) = &self.hooks.surface {
            // The floor colliders that carry the relief follow its upper
            // bound near the robot (see `Hooks::relieve`).
            let [x, y, _] = self.state.origin;
            let ceiling = surface.envelope(x, y);
            for &handle in &self.floor {
                let floor = &mut self.colliders[handle];
                let Some(cuboid) = floor.shape().as_cuboid() else {
                    continue;
                };
                if floor
                    .active_hooks()
                    .contains(ActiveHooks::MODIFY_SOLVER_CONTACTS)
                {
                    let mut pos = floor.translation();
                    let z = ceiling - cuboid.half_extents.z;
                    if pos.z != z {
                        pos.z = z;
                        floor.set_translation(pos);
                    }
                }
            }
            if let Some((handle, base)) = self.mesh_floor {
                let floor = &mut self.colliders[handle];
                let mut pos = floor.translation();
                if pos.z != base + ceiling {
                    pos.z = base + ceiling;
                    floor.set_translation(pos);
                }
                self.hooks.shift = ceiling;
            }
        }
        if !self.furnishings.is_empty() {
            self.press_soft();
        }
        self.external_forces();
        self.pipeline.step(
            Vector::new(0.0, 0.0, -GRAVITY),
            &self.params,
            &mut self.islands,
            &mut self.broad_phase,
            &mut self.narrow_phase,
            &mut self.bodies,
            &mut self.colliders,
            &mut self.impulse_joints,
            &mut self.multibody_joints,
            &mut self.soft_bodies,
            &mut self.ccd,
            &self.hooks,
            &(),
        );
        self.velocities = self.link_velocities();
        if !self.furnishings.is_empty() {
            self.finish_soft();
        }
        self.state = self.state_with_contacts(self.state.attitude[2]);
    }
}
