// SPDX-License-Identifier: Apache-2.0
//! The motors as the board senses them: current sense of the wheels, fan and
//! brushes, the fan's tachometer and the mean drive duty. A current comes out
//! as its share of the sense's full scale.

use sweepersim_parts::Pulses;

/// One equivalent DC motor at its output shaft. R comes from stall current.
/// Equal back-EMF and torque constants conserve power. Scale the drag to
/// match the SDF full-duty shunt at rated speed and reference voltage.
/// The returned amperes are winding current and input rail draw respectively.
fn rotor_step(
    speed: &mut f64,
    spec: &crate::description::CleaningDrives,
    index: usize,
    [idle, full]: [f64; 2],
    duty: f64,
    supply: f64,
    contact: f64,
) -> (f64, f64) {
    let rated = spec.speed[index];
    let r = spec.reference_v / spec.stall_a[index];
    let k = (spec.reference_v - full * r) / rated;
    let driven = supply > 0. && duty != 0.;
    let voltage = duty * supply;
    let (dry, viscous, air) = if index == 0 {
        (
            k * idle,
            0.,
            k * (full - idle) * (1. - spec.restriction) / rated.powi(2),
        )
    } else {
        (
            k * idle + spec.drag[index - 1],
            k * (full - idle) * contact / rated,
            0.,
        )
    };
    // Implicit Euler with Coulomb friction. Solve for the magnitude first
    // so a stationary or obstructed rotor can stick without changing sign.
    let inertia = spec.inertia[index] / crate::physics::dynamics::DT;
    let mut linear = inertia + viscous;
    let mut torque = inertia * *speed;
    if driven {
        linear += k * k / r;
        torque += k * voltage / r;
    }
    let net = (torque.abs() - dry).max(0.);
    *speed = torque.signum() * 2. * net / (linear + (linear * linear + 4. * air * net).sqrt());
    // No bridge current during coast. Dissipate braking power locally,
    // consistent with the wheel path. ADC saturation affects sensing only.
    let amps = if driven {
        (voltage - k * *speed) / r
    } else {
        0.
    };
    (amps, (duty * amps).max(0.))
}

/// What the board drives the motors with.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Drive {
    /// Signed duty of the left and right wheel bridges.
    pub wheels: [f64; 2],
    /// Signed duty of the fan, main brush and side brush.
    pub cleaning: [f64; 3],
    /// The fan's supply switch, which also powers its tachometer.
    pub fan_powered: bool,
}

/// What the physics says about the load on them.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Load {
    /// Wheel winding currents, A, from a robot with a wheel motor model.
    pub winding_a: Option<[f64; 2]>,
    /// Pack voltage; a robot without a pack runs at its reference supply.
    pub pack_v: Option<f64>,
    /// How much of the main and side brush touches the floor, 0 to 1.
    pub brush_contact: [f64; 2],
}

impl Default for Load {
    fn default() -> Self {
        Self {
            winding_a: None,
            pack_v: None,
            brush_contact: [1.; 2],
        }
    }
}

/// What a sample leaves at the board's inputs.
#[derive(Debug)]
pub(crate) struct MotorSense {
    /// Left wheel, right wheel, fan, main brush, side brush.
    pub sense: [f64; 5],
    /// The tachometer's new level, when it changed.
    pub tach: Option<bool>,
}

/// Current sources sampled on the physics grid. The tachometer is a faster
/// signal, sampled at every batch of the caller, with its phase in ticks.
pub(crate) struct Feedback {
    pub(crate) robot: std::sync::Arc<crate::description::Robot>,
    pub(crate) fan_hz: u32,
    pub(crate) load_ma: f64,
    // Keep the commands and source values used at this boundary. Reading
    // telemetry must not sample another PWM period or consume ADC data.
    pub(crate) auxiliary: [f64; 3],
    pub(crate) winding_a: Option<[f64; 2]>,
    pub(crate) sense: [f64; 5],
    /// Signed shaft speeds in rad/s for fan, main and side, in ADC order.
    pub(crate) rotor_speed: [f64; 3],
    tach: Pulses,
}

#[cfg(test)]
impl Default for Feedback {
    fn default() -> Self {
        Self::new(crate::description::s50().clone(), 0)
    }
}

impl Feedback {
    pub(crate) fn new(robot: std::sync::Arc<crate::description::Robot>, now: u64) -> Self {
        Self {
            fan_hz: Default::default(),
            load_ma: Default::default(),
            auxiliary: Default::default(),
            winding_a: Default::default(),
            sense: Default::default(),
            rotor_speed: Default::default(),
            tach: Pulses::new(crate::tick::PER_SECOND, now),
            robot,
        }
    }

    /// None for a robot that senses nothing of its motors.
    pub(crate) fn sample(&mut self, drive: &Drive, load: &Load) -> Option<MotorSense> {
        let model = self.robot.motor_feedback.as_ref()?;
        let Drive {
            wheels: duty,
            cleaning,
            fan_powered,
        } = *drive;
        let Load {
            winding_a,
            pack_v,
            brush_contact,
        } = *load;
        let curve = |d: f64, [idle, full]: [f64; 2]| {
            if d == 0. {
                0
            } else {
                (idle + d.abs() * (full - idle)).round() as u32
            }
        };
        self.load_ma = 0.;
        self.winding_a = winding_a;
        // The shunts see winding magnitude. An ideal averaged PWM bridge
        // draws duty * I from the rail. Braking energy is dissipated locally.
        for i in 0..2 {
            self.sense[i] = if let Some(amps) = winding_a {
                let scale = model.current_ma.expect("motor shunt scales")[i];
                self.load_ma += (duty[i] * amps[i]).max(0.) * 1000.;
                amps[i].abs() * 1000. / scale
            } else {
                let code = model.wheel_counts.map_or(0, |c| curve(duty[i], c));
                if let Some(scale) = model.current_ma {
                    self.load_ma += f64::from(code) * scale[i] / 4096.;
                }
                f64::from(code) / 4096.
            };
        }
        let drives = [
            if fan_powered { cleaning[0] } else { 0. },
            cleaning[1],
            cleaning[2],
        ];
        self.auxiliary = drives.map(f64::abs);
        let dynamic = model.cleaning.as_ref().zip(model.current_ma);
        for i in 0..3 {
            self.sense[i + 2] = if let Some((spec, scales)) = dynamic {
                let per_code = scales[i + 2] / 4096. / 1000.;
                let contact = if i == 0 { 0. } else { brush_contact[i - 1] };
                let (amps, draw) = rotor_step(
                    &mut self.rotor_speed[i],
                    spec,
                    i,
                    model.counts[i].map(|n| n * per_code),
                    drives[i],
                    pack_v.unwrap_or(spec.reference_v),
                    contact,
                );
                self.load_ma += draw * 1000.;
                amps.abs() / per_code / 4096.
            } else {
                let code = curve(drives[i], model.counts[i]);
                if let Some(scale) = model.current_ma {
                    self.load_ma += f64::from(code) * scale[i + 2] / 4096.;
                }
                f64::from(code) / 4096.
            };
        }
        self.fan_hz = match dynamic {
            Some((spec, _)) if fan_powered && pack_v.unwrap_or(spec.reference_v) > 0. => {
                (self.rotor_speed[0].abs() * spec.pulses_per_turn / std::f64::consts::TAU).round()
                    as u32
            }
            Some(_) => 0,
            None => (self.auxiliary[0] * model.fan_tach_hz).round() as u32,
        };
        let tach = if self.fan_hz == 0 {
            self.tach.stop()
        } else {
            self.tach.set_rate(f64::from(self.fan_hz));
            None
        };
        Some(MotorSense {
            sense: self.sense,
            tach,
        })
    }

    /// When the tachometer's level next changes; none while the fan stands.
    pub(crate) fn tach_due(&self) -> Option<u64> {
        self.tach.due()
    }

    /// Run the tachometer to `now`: its new level, when it changed.
    pub(crate) fn tach(&mut self, now: u64) -> Option<bool> {
        self.tach.advance(now)
    }
}

#[cfg(test)]
mod tests;
