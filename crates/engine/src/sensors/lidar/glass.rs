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
//! The scanner takes every return to come from straight ahead. Where panes
//! turned the light, the ray also tells its true path (`Bend`).
//!
//! Going through, light loses what the faces reflect (Fresnel) and what the
//! glass takes up or scatters on the slanting way through its thickness
//! (Beer-Lambert, the pane's `extinction`), both ways. What a real scanner
//! loses of these returns beyond that is its description's to say (see
//! `finish`).
//!
//! Fitted on scans of a K10+ in a bathroom with a shower (incidence 0 to 80
//! degrees, up to 3.5 m): the echo's strength head on equals that of a wall at
//! the same distance, its fall with the angle is [`LOBE`], and the shower's
//! glass takes up [`Pane::EXTINCTION`].

use super::beam::Echo;
use super::*;
use crate::scene::floor_relief::Pane;
use rapier3d_f64::prelude::{Cuboid, Pose, Ray as Line, RayCast, Vector};

/// Angle of incidence, radians, at which the pane's own echo is 1/e of what
/// it is head on: 3 degrees (fitted).
const LOBE: f64 = 3.0 * TAU / 360.0;
/// Wavelength taken for a scanner that does not say its own, nm: the near
/// infrared such scanners work in.
const WAVELENGTH: f64 = 800.0;
/// Panes one path may meet.
const BOUNCES: usize = 3;
/// A reading this near to the first pane's face along its way, m, is the
/// pane's own echo.
const OWN_ECHO: f64 = 0.01;

/// Where panes turned a return's light on its way, and where it ended.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bend {
    /// Times a pane turned it.
    pub turns: u32,
    /// The `turns` turning places and then the true end, in the map; zero
    /// beyond. All zero for a ray that was not turned.
    pub places: [[f64; 3]; BOUNCES + 1],
}

impl Bend {
    /// Straight to `end`.
    fn to(end: [f64; 3]) -> Self {
        let mut bend = Self::default();
        bend.places[0] = end;
        bend
    }

    /// This path, turned into its direction at `place`.
    fn after(mut self, place: [f64; 3]) -> Self {
        self.places.rotate_right(1);
        self.places[0] = place;
        self.turns += 1;
        self
    }
}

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

/// A piece of a ray's path, in the map.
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
    bounces: usize,
}

/// Where a piece of a path meets a pane.
pub(super) struct Meeting {
    distance: f64,
    pane: usize,
    /// Cosine of the angle of incidence.
    cos: f64,
    /// Share of the light the glass itself leaves after the way through it
    /// and back.
    clear: f64,
    /// The direction mirrored in the face met, in the map.
    mirrored: [f64; 3],
}

impl Lidar {
    pub(crate) fn panes(&self) -> &[Pane] {
        self.ground.as_ref().map_or(&[], |g| &g.glass)
    }

    /// The nearest pane along a ray nearer than `max`, `skip` aside.
    pub(super) fn meet(
        &self,
        origin: [f64; 3],
        dir: [f64; 3],
        max: f64,
        skip: Option<usize>,
    ) -> Option<Meeting> {
        let map = self.world_in_map();
        let to_world = map.inverse();
        let dir = to_world.rotation * Vector::from(dir);
        let ray = Line::new(to_world * Vector::from(origin), dir);
        self.panes()
            .iter()
            .enumerate()
            .filter(|&(i, _)| Some(i) != skip)
            .filter_map(|(pane, p)| {
                let b = &p.block;
                let pose = Pose::new(b.center.into(), Vector::Z * b.yaw);
                let hit =
                    Cuboid::new(b.half.into()).cast_ray_and_get_normal(&pose, &ray, max, true)?;
                let along = dir.dot(hit.normal);
                let cos = along.abs().min(1.0);
                // The way through the glass is slanted less than the way to it.
                let n = index(self.wavelength());
                let inside = (1.0 - (1.0 - cos * cos) / (n * n)).sqrt();
                Some(Meeting {
                    distance: hit.time_of_impact,
                    pane,
                    cos,
                    clear: (-2.0 * p.extinction * (2.0 * b.half[1]) / inside).exp(),
                    mirrored: (map.rotation * (dir - hit.normal * (2.0 * along))).into(),
                })
            })
            .min_by(|a, b| a.distance.total_cmp(&b.distance))
    }

    /// The angle of incidence, radians, on the first pane of a sample that
    /// came back through it or by way of it. None for a pane's own echo and
    /// for a sample that met no pane.
    pub(super) fn passed_glass(&self, ray: &Ray) -> Option<f64> {
        let turned = ray.bend.turns > 0;
        // Where the first straight piece of the way ends.
        let first = if turned {
            ray.bend.places[0]
        } else {
            ray.end
        };
        let way: [f64; 3] = std::array::from_fn(|i| first[i] - ray.origin[i]);
        let length = way.iter().map(|v| v * v).sum::<f64>().sqrt();
        let dir = way.map(|v| v / length);
        let pane = self.meet(ray.origin, dir, length + OWN_ECHO, None)?;
        (turned || length - pane.distance > OWN_ECHO).then(|| pane.cos.acos())
    }

    /// The scanner's wavelength, nm.
    fn wavelength(&self) -> f64 {
        self.sensor.beam.map_or(WAVELENGTH, |b| b.wavelength)
    }

    /// The strongest return along `leg` and what it leads to.
    fn echo(&self, leg: Leg) -> Option<Echo> {
        let floor = self.sensor.range.powi(-2);
        // Nothing farther on can be stronger than this.
        if leg.gone > 0.0 && leg.share / (leg.gone * leg.gone) <= floor {
            return None;
        }
        // A return from `ahead` of this leg's start.
        let of = |share: f64, ahead: f64| {
            let distance = leg.gone + ahead;
            let strength = share / (distance * distance);
            let end = std::array::from_fn(|i| leg.origin[i] + leg.dir[i] * ahead);
            (strength > floor).then(|| Echo {
                strength,
                distance,
                bend: Bend::to(end),
            })
        };
        let (surface, hit) = self.first_surface(leg.tick, leg.origin, leg.dir, self.sensor.range);
        let Some(pane) = self.meet(leg.origin, leg.dir, surface, leg.from) else {
            return hit.then(|| of(leg.share, surface)).flatten();
        };
        let gone = leg.gone + pane.distance;
        let own = of(
            leg.share * (-(pane.cos.acos() / LOBE).powi(2)).exp(),
            pane.distance,
        );
        if leg.bounces == 0 {
            return own;
        }
        let point = std::array::from_fn(|i| leg.origin[i] + leg.dir[i] * pane.distance);
        let next = |dir: [f64; 3], share: f64| {
            let (from, bounces) = (Some(pane.pane), leg.bounces - 1);
            self.echo(Leg {
                tick: leg.tick,
                origin: point,
                dir,
                gone,
                share: leg.share * share,
                from,
                bounces,
            })
        };
        let reflected = reflectance(pane.cos, self.wavelength());
        let through = next(leg.dir, pane.clear * (1.0 - reflected).powi(2));
        let image = next(pane.mirrored, reflected * reflected).map(|e| Echo {
            bend: e.bend.after(point),
            ..e
        });
        [own, through, image]
            .into_iter()
            .flatten()
            .max_by(|a, b| a.strength.total_cmp(&b.strength))
    }

    /// What comes back along one ray from the lens, and whether a pane is the
    /// first thing it meets. Without one, the surface it meets, if that is
    /// within range.
    pub(super) fn look(&self, tick: u64, origin: [f64; 3], dir: [f64; 3]) -> (Option<Echo>, bool) {
        let (surface, hit) = self.first_surface(tick, origin, dir, self.sensor.range);
        if self.meet(origin, dir, surface, None).is_none() {
            let echo = || Echo {
                strength: surface.powi(-2),
                distance: surface,
                bend: Bend::default(),
            };
            return (hit.then(echo), false);
        }
        let leg = Leg {
            tick,
            origin,
            dir,
            gone: 0.0,
            share: 1.0,
            from: None,
            bounces: BOUNCES,
        };
        (self.echo(leg), true)
    }
}

#[cfg(test)]
mod tests;
