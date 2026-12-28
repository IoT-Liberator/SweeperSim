// SPDX-License-Identifier: Apache-2.0
//! Panes of glass in the scanner's beam. A ray that meets a pane can come
//! back three ways: from the pane itself, a mirror-like echo seen only close
//! to head on; from what lies behind, through the pane and back; and from
//! what the pane mirrors, by way of it, which the scanner places behind the
//! pane. Each return is given a strength that falls with the square of its
//! way; the strongest one the scanner can tell from nothing wins: what a
//! plain wall returns head on from the end of its range. No random numbers;
//! paths that meet no pane are not touched. The incidence on the surface at
//! the end of a way is left out: the recordings the model is fitted on are
//! told no better with a cosine of it.
//!
//! Three constants are fitted on scans of a K10+ in a bathroom with a shower
//! pane (incidence 0 to 80 degrees, up to 3.5 m): the echo's strength head on
//! equals that of a wall at the same distance, its fall with the angle is
//! [`LOBE`], and the pane lets far less light through than clean glass
//! ([`CLARITY`]).

use super::*;
use rapier3d_f64::prelude::{Cuboid, Pose, Ray as Line, RayCast, Vector};

/// Angle of incidence, radians, at which the pane's own echo is 1/e of what
/// it is head on: 3 degrees (fitted).
const LOBE: f64 = 3.0 * TAU / 360.0;
/// Share of the light left after passing a pane there and back, beside what
/// it reflects (fitted).
const CLARITY: f64 = 0.14;
/// Wavelength of the scanner's laser, nm: the near infrared such scanners
/// work in.
const WAVELENGTH: f64 = 800.0;
/// Panes one path may meet.
const BOUNCES: u32 = 3;

/// Refractive index of clear soda-lime glass at `wavelength` nm (M. Rubin,
/// Solar Energy Materials 12, 1985).
fn index(wavelength: f64) -> f64 {
    let um = wavelength / 1000.0;
    1.5130 - 0.003169 * um * um + 0.003962 / (um * um)
}

/// Share of unpolarised light that a pane's two faces reflect at an angle of
/// incidence of cosine `cos` (Fresnel; the reflections inside add without
/// interference).
fn reflectance(cos: f64, wavelength: f64) -> f64 {
    let n = index(wavelength);
    let inside = (1.0 - (1.0 - cos * cos) / (n * n)).sqrt();
    let across = (cos - n * inside) / (cos + n * inside);
    let along = (n * cos - inside) / (n * cos + inside);
    let face = (across * across + along * along) / 2.0;
    2.0 * face / (1.0 + face)
}

/// A return: its strength, in units of a wall head on at 1 m, and the length
/// of its way, m.
#[derive(Clone, Copy)]
struct Echo {
    strength: f64,
    distance: f64,
}

/// A piece of a beam's path, in the map.
#[derive(Clone, Copy)]
struct Leg {
    tick: u64,
    origin: [f64; 3],
    dir: [f64; 3],
    /// The way from the lens to `origin`, m.
    gone: f64,
    /// Share of the light the panes met so far leave.
    share: f64,
    /// The pane the piece starts on.
    from: Option<usize>,
    bounces: u32,
}

/// Where a piece of a path meets a pane.
struct Meeting {
    distance: f64,
    pane: usize,
    /// Cosine of the angle of incidence.
    cos: f64,
    /// The direction mirrored in the face met, in the map.
    mirrored: [f64; 3],
}

impl Lidar {
    pub(crate) fn panes(&self) -> &[crate::physics::dynamics::Block] {
        self.ground.as_ref().map_or(&[], |g| &g.glass)
    }

    /// The nearest pane along a ray nearer than `max`, `skip` aside.
    fn meet(&self, origin: [f64; 3], dir: [f64; 3], max: f64, skip: Option<usize>) -> Option<Meeting> {
        let map = self.world_in_map();
        let to_world = map.inverse();
        let dir = to_world.rotation * Vector::from(dir);
        let ray = Line::new(to_world * Vector::from(origin), dir);
        self.panes()
            .iter()
            .enumerate()
            .filter(|&(i, _)| Some(i) != skip)
            .filter_map(|(pane, b)| {
                let pose = Pose::new(b.center.into(), Vector::Z * b.yaw);
                let hit = Cuboid::new(b.half.into()).cast_ray_and_get_normal(&pose, &ray, max, true)?;
                let along = dir.dot(hit.normal);
                Some(Meeting {
                    distance: hit.time_of_impact,
                    pane,
                    cos: along.abs().min(1.0),
                    mirrored: (map.rotation * (dir - hit.normal * (2.0 * along))).into(),
                })
            })
            .min_by(|a, b| a.distance.total_cmp(&b.distance))
    }

    /// The strongest return along `leg` and what it leads to.
    fn echo(&self, leg: Leg) -> Option<Echo> {
        let floor = self.sensor.range.powi(-2);
        // Nothing farther on can be stronger than this.
        if leg.gone > 0.0 && leg.share / (leg.gone * leg.gone) <= floor {
            return None;
        }
        let of = |share: f64, distance: f64| {
            let strength = share / (distance * distance);
            (strength > floor).then_some(Echo { strength, distance })
        };
        let (surface, hit) = self.first_surface(leg.tick, leg.origin, leg.dir, self.sensor.range);
        let Some(pane) = self.meet(leg.origin, leg.dir, surface, leg.from) else {
            return hit.then(|| of(leg.share, leg.gone + surface)).flatten();
        };
        let gone = leg.gone + pane.distance;
        let own = of(leg.share * (-(pane.cos.acos() / LOBE).powi(2)).exp(), gone);
        if leg.bounces == 0 {
            return own;
        }
        let point = std::array::from_fn(|i| leg.origin[i] + leg.dir[i] * pane.distance);
        let next = |dir: [f64; 3], share: f64| {
            let (from, bounces) = (Some(pane.pane), leg.bounces - 1);
            self.echo(Leg { tick: leg.tick, origin: point, dir, gone, share: leg.share * share, from, bounces })
        };
        let reflected = reflectance(pane.cos, WAVELENGTH);
        let through = next(leg.dir, CLARITY * (1.0 - reflected).powi(2));
        let image = next(pane.mirrored, reflected * reflected);
        [own, through, image].into_iter().flatten().max_by(|a, b| a.strength.total_cmp(&b.strength))
    }

    /// Give `ray`, cast as if there were no glass, what the panes make of it,
    /// if its beam meets one before anything else.
    pub(super) fn glaze(&self, ray: &mut Ray, scanner: [f64; 3], at: &Placement) {
        let (origin, dir) = self.aim(ray.bin, scanner, at);
        let range = self.sensor.range;
        if self.meet(origin, dir, range, None).is_none() {
            return;
        }
        let (surface, _) = self.first_surface(ray.tick, origin, dir, range);
        if self.meet(origin, dir, surface, None).is_none() {
            return;
        }
        let leg = Leg { tick: ray.tick, origin, dir, gone: 0.0, share: 1.0, from: None, bounces: BOUNCES };
        let echo = self.echo(leg);
        // The scanner takes every echo to come from straight ahead.
        let extent = echo.map_or(range, |e| e.distance);
        ray.origin = [origin[0], origin[1]];
        ray.end = [origin[0] + dir[0] * extent, origin[1] + dir[1] * extent];
        ray.distance = if echo.is_some() && extent >= self.sensor.range_min { extent } else { 0.0 };
        if echo.is_some() && self.cap.returning(ray.bin, &self.sensor, self.spin(), extent) {
            (ray.blocked, ray.end, ray.distance) = (true, ray.origin, 0.0);
        }
    }
}

#[cfg(test)]
mod tests;
