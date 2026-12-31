// SPDX-License-Identifier: Apache-2.0
//! The wheel motors: from duty and supply to torque, one step at a time.

use super::*;

impl Dynamics {
    /// Advances one 1/400 s step with the signed bridge duties of the left
    /// and right drive held, each within ±1.
    pub fn step(&mut self, duty: [f64; 2]) {
        let motors = std::array::from_fn(|i| {
            let wheel = &self.wheels[i];
            (
                duty[i].clamp(-1.0, 1.0) * wheel.stall / wheel.damping,
                wheel.damping,
            )
        });
        self.integrate(motors, Real::MAX);
    }

    /// Drive the real wheel joints for one span. Return signed winding
    /// amperes **at the start**, so the electronics never see a future speed.
    /// The implicit motor constraint solves the same law at every substep:
    /// τ = Kt (duty Vpack − Ke ω) / R = damping (target − ω).
    /// At zero duty the powered bridge brakes. A disconnected bridge (0 V)
    /// coasts with only gear friction, even if the rotor is still turning.
    pub(crate) fn step_powered(&mut self, duty: [f64; 2], supply_v: f64) -> [f64; 2] {
        let Some(m) = self.wheel_motor else {
            self.step(duty);
            return [0.; 2];
        };
        let damping = m.torque_nm_per_a * m.back_emf_v_per_rad_s / m.resistance_ohm;
        if supply_v == 0. {
            // Keep a finite constraint slope and allow zero motor impulse.
            self.integrate([(0., damping); 2], 0.);
            return [0.; 2];
        }
        let current = std::array::from_fn(|i| {
            if self.open[i] {
                0.
            } else {
                m.current(duty[i], supply_v, self.state.wheels[i].speed)
            }
        });
        let motors = duty.map(|d| {
            (
                d.clamp(-1., 1.) * supply_v / m.back_emf_v_per_rad_s,
                damping,
            )
        });
        self.integrate(motors, Real::MAX);
        current
    }
}
