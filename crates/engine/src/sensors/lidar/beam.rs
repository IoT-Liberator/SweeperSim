// SPDX-License-Identifier: Apache-2.0
//! The width of the laser's beam, and what the receiver makes of the light it
//! gets back. A beam of no width is one ray. A wider one is a fixed set of
//! rays across its Gaussian profile, `exp(-2 r²/w²)`, each with the same
//! share of the light, in the scan plane only. The lens is taken as a point
//! and the beam as focused there: far from it the width is the divergence
//! times the way.
//!
//! The receiver sees each ray's return where its distance puts it on the
//! detector. Returns close to each other in distance overlap there, and it
//! takes their centroid; returns farther apart stand apart, and it takes the
//! strongest. A return's strength falls with the square of its way.

use super::*;

/// What the scanner's description says of its beam.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Beam {
    /// Wavelength of the laser, nm. Glass bends it (see `glass`).
    pub wavelength: f64,
    /// Angle in the scan plane between the two directions where the light has
    /// 1/e² of its strength on the axis, radians.
    pub divergence: f64,
    /// Returns nearer to each other than this share of their distance make
    /// one spot on the detector.
    pub merge: f64,
}

/// Where the rays of a wide beam point, in standard deviations of its profile
/// from the axis: the middles of seven equal shares of the light.
const SPOT: [f64; 7] = [-1.4652, -0.7916, -0.3661, 0.0, 0.3661, 0.7916, 1.4652];

/// A return: its strength, in units of a wall head on at 1 m, the length of
/// its way, m, and the path panes gave it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Echo {
    pub(super) strength: f64,
    pub(super) distance: f64,
    pub(super) bend: Bend,
}

/// What the receiver reads from `echoes`, in order of distance after this:
/// the strongest echo of the spot it takes, at the distance read; none
/// without an echo.
pub(super) fn received(echoes: &mut [Echo], merge: f64) -> Option<Echo> {
    echoes.sort_by(|a, b| a.distance.total_cmp(&b.distance));
    echoes
        .chunk_by(|a, b| b.distance - a.distance <= merge * b.distance)
        .map(|spot| {
            let light: f64 = spot.iter().map(|e| e.strength).sum();
            // The place on the detector goes with one over the distance.
            let place: f64 = spot.iter().map(|e| e.strength / e.distance).sum();
            (light, light / place, spot)
        })
        .max_by(|a, b| a.0.total_cmp(&b.0))
        .and_then(|(_, distance, spot)| {
            let strongest = spot
                .iter()
                .max_by(|a, b| a.strength.total_cmp(&b.strength))?;
            Some(Echo {
                distance,
                ..*strongest
            })
        })
}

impl Lidar {
    /// Give `ray`, cast as a line that no glass is in the way of, what a wide
    /// beam and the panes make of it. A line that meets no pane stays.
    pub(super) fn receive(&self, ray: &mut Ray, scanner: [f64; 3], at: &Placement) {
        let (origin, dir) = self.aim(ray.bin, scanner, at);
        let range = self.sensor.range;
        let beam = self.sensor.beam;
        if beam.is_none() && self.meet(origin, dir, range, None).is_none() {
            return;
        }
        let spread = beam.map_or(0.0, |b| b.divergence / 4.0);
        let offsets: &[f64] = if beam.is_some() { &SPOT } else { &[0.0] };
        let mut echoes = [Echo::default(); SPOT.len()];
        let (mut count, mut glass) = (0, false);
        for offset in offsets {
            let (s, c) = (offset * spread).sin_cos();
            let [x, y, z] = dir;
            let (echo, met) = self.look(ray.tick, origin, [c * x - s * y, s * x + c * y, z]);
            glass |= met;
            if let Some(echo) = echo {
                echoes[count] = echo;
                count += 1;
            }
        }
        if beam.is_none() && !glass {
            return;
        }
        let read = received(&mut echoes[..count], beam.map_or(0.0, |b| b.merge));
        // The scanner takes every echo to come from straight ahead. A sample
        // without one ends where something stopped the light.
        let extent = read.map_or_else(
            || self.first_surface(ray.tick, origin, dir, range).0,
            |echo| echo.distance,
        );
        ray.origin = origin;
        ray.end = std::array::from_fn(|i| origin[i] + dir[i] * extent);
        ray.distance = if read.is_some() && extent >= self.sensor.range_min {
            extent
        } else {
            0.0
        };
        if read.is_some()
            && self
                .cap
                .returning(ray.bin, &self.sensor, self.spin(), extent)
        {
            (ray.blocked, ray.end, ray.distance) = (true, ray.origin, 0.0);
        }
        if let Some(echo) = read.filter(|echo| echo.bend.turns > 0 && ray.distance > 0.0) {
            ray.bend = echo.bend;
        }
    }
}

#[cfg(test)]
mod tests;
