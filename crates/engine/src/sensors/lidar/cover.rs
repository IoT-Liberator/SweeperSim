// SPDX-License-Identifier: Apache-2.0
//! What of the robot's own body hides the beam: fixed slots, or posts that
//! carry the cap over the turntable.

use super::*;

/// Chassis cover data. Measured inclusive acquisition slots stay fixed as
/// speed varies. Mechanical sectors use the beam direction before world yaw,
/// positive towards +Y from +X, in radians. A sector may cross zero.
#[derive(Clone, Debug, Default)]
pub(crate) struct Cover {
    pub fixed: Vec<(u64, u64)>,
    pub posts: Vec<(f64, f64)>, // centre and half width, radians
    pub radius: f64,
    pub receiver: Option<[f64; 2]>, // metres in the head frame
}

impl Cover {
    fn shadow(&self, bearing: f64) -> bool {
        self.posts.iter().any(|&(centre, half_width)| {
            let d = (bearing - centre).rem_euclid(TAU);
            // Both edges belong to the post. Converting degrees and wrapping
            // a turn can put an exact edge a few floating-point units outside.
            let rounding = f64::EPSILON * (bearing.abs() + centre.abs() + TAU);
            d.min(TAU - d) <= half_width + rounding
        })
    }

    pub(super) fn outgoing(&self, bin: u64, sensor: &Sensor, spin: f64) -> bool {
        // A combined measurement already includes both optical paths.
        if !self.fixed.is_empty() {
            return self.fixed.iter().any(|&(first, last)| {
                if first <= last {
                    (first..=last).contains(&bin)
                } else {
                    bin >= first || bin <= last
                }
            });
        }
        if self.posts.is_empty() {
            return false;
        }
        // In the rotating head frame TX points along +X. Its intersection
        // with the support circle is at y = TX.y on the positive half.
        let tx = sensor.lens_offset(0.);
        self.shadow(sensor.beam_angle(bin, spin) + (tx[1] / self.radius).asin())
    }

    pub(super) fn returning(&self, bin: u64, sensor: &Sensor, spin: f64, distance: f64) -> bool {
        if !self.fixed.is_empty() || self.posts.is_empty() {
            return false;
        }
        let Some([x, y]) = self.receiver else {
            return false;
        };
        // Reverse the return path. P is the actual hit on the outgoing ray,
        // not an assumed far-field direction or a second range measurement.
        // Work in the head plane, before body tilt and the world's yaw.
        let [tx, ty] = sensor.lens_offset(0.);
        let (dx, dy) = (tx + distance - x, ty - y);
        let a = dx * dx + dy * dy;
        if a == 0. {
            return false;
        }
        let b = x * dx + y * dy;
        let c = x * x + y * y - self.radius * self.radius;
        let t = ((b * b - a * c).sqrt() - b) / a;
        t <= 1. && self.shadow(sensor.beam_angle(bin, spin) + (y + t * dy).atan2(x + t * dx))
    }
}
