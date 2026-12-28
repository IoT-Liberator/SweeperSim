// SPDX-License-Identifier: Apache-2.0
//! What lies and moves over a scene's mesh, as triangles that share its depth
//! buffer, so that walls and furniture hide it: the soft bodies, the brush
//! marks, the trail, the dock, the rays, the robot's own map and its contacts.
//! Each vertex is a point in scene metres, a zero normal (drawn unlit) and a colour.
//! The main brush's band is kept apart: it is see-through.
use crate::{
    drawing::Ink,
    geometry::Drawn,
    readouts::mirrored,
    scene_view::{Projection, SceneView},
    Session,
};
use std::collections::VecDeque;
use std::f64::consts::{FRAC_PI_2, TAU};
use sweepersim_engine::host::RayRow;
use sweepersim_engine::view::{Sweep3, JOIN_MAIN, JOIN_SIDE};

/// How much of the floor the main brush's band hides.
const BAND: f32 = 0.4;
/// An end of the brush moves this far, m, before the band gets its next quad:
/// marks follow each other much closer, and each would cost 18 vertices.
const BAND_STEP: f64 = 0.01;

/// The triangles over a scene's mesh, in the order they are drawn.
pub struct Overlay {
    /// The main brush's band, each vertex with an opacity after its colour.
    /// A pixel is painted by the first of these triangles that covers it and by
    /// no other, so that passes do not pile up: the body of the band comes
    /// first, then the soft edges round it.
    pub band: Vec<[f32; 10]>,
    /// Everything else, opaque.
    pub solid: Vec<[f32; 9]>,
}

struct Marks {
    vertices: Vec<[f32; 9]>,
    band: Vec<[f32; 10]>,
    dark: bool,
}
impl Marks {
    fn triangle(&mut self, points: [[f64; 3]; 3], ink: Ink) {
        // What these lie over is pale in both appearances: a mirrored ray
        // stands out on it in its deep colour only.
        let dark = self.dark && !matches!(ink, Ink::Mirror);
        self.coloured(points, ink.rgb(dark));
    }
    fn coloured(&mut self, points: [[f64; 3]; 3], rgb: [u8; 3]) {
        let [r, g, b] = rgb.map(|v| f32::from(v) / 255.);
        for [x, y, z] in points {
            self.vertices
                .push([x as f32, y as f32, z as f32, 0., 0., 0., r, g, b]);
        }
    }
    fn quad(&mut self, [a, b, c, d]: [[f64; 3]; 4], ink: Ink) {
        self.triangle([a, b, c], ink);
        self.triangle([a, c, d], ink);
    }
    fn line(&mut self, a: [f64; 3], b: [f64; 3], width: f64, ink: Ink) {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let length = dx.hypot(dy);
        if length < 1e-6 {
            return;
        }
        let (u, v) = (-dy / length * width / 2., dx / length * width / 2.);
        self.quad(
            [
                [a[0] + u, a[1] + v, a[2]],
                [b[0] + u, b[1] + v, b[2]],
                [b[0] - u, b[1] - v, b[2]],
                [a[0] - u, a[1] - v, a[2]],
            ],
            ink,
        );
    }
    /// The floor the brushes of each side have swept: the main brush's band,
    /// its long edges fading over `px`, and an arc for each side brush blade.
    fn brushed(&mut self, marks: &[VecDeque<Sweep3>; 2], px: f64) {
        let at = |q: [f32; 3], lift: f64| [q[0] as f64, q[1] as f64, q[2] as f64 + lift];
        let mut edges = Vec::new();
        for (i, marks) in marks.iter().enumerate() {
            // Where the band has got to.
            let mut reached = None;
            let mut pairs = marks.iter().zip(marks.iter().skip(1)).peekable();
            while let Some((a, b)) = pairs.next() {
                if i == 0 && b.join & JOIN_MAIN != 0 {
                    let from: &Sweep3 = reached.unwrap_or(a);
                    let moved =
                        |p: [f32; 3], q: [f32; 3]| f64::from((p[0] - q[0]).hypot(p[1] - q[1]));
                    let last = pairs
                        .peek()
                        .is_none_or(|(_, next)| next.join & JOIN_MAIN == 0);
                    if last || moved(from.a, b.a).max(moved(from.b, b.b)) >= BAND_STEP {
                        let [a0, a1, b0, b1] = [from.a, from.b, b.a, b.b].map(|q| at(q, 0.002));
                        for p in [a0, a1, b1, a0, b1, b0] {
                            self.shade(p, BAND);
                        }
                        // Each long edge fades away from the other.
                        for (from, to, other) in [(a0, b0, a1), (a1, b1, a0)] {
                            let (dx, dy) = (from[0] - other[0], from[1] - other[1]);
                            let k = px / dx.hypot(dy).max(f64::MIN_POSITIVE);
                            let out = |[x, y, z]: [f64; 3]| [x + dx * k, y + dy * k, z];
                            let (far, near) = ((out(from), 0.), (out(to), 0.));
                            edges.extend([(from, BAND), (to, BAND), near, (from, BAND), near, far]);
                        }
                        reached = (!last).then_some(b);
                    } else {
                        reached = Some(from);
                    }
                }
                if b.join & JOIN_SIDE != 0 {
                    let blades = b.blades as usize;
                    for (&from, &to) in a.tips[..blades].iter().zip(&b.tips) {
                        self.line(at(from, 0.003), at(to, 0.003), px, Ink::Gold);
                    }
                }
            }
        }
        for (p, opacity) in edges {
            self.shade(p, opacity);
        }
    }
    fn shade(&mut self, [x, y, z]: [f64; 3], opacity: f32) {
        let [r, g, b] = Ink::Sea.rgb(self.dark).map(|v| f32::from(v) / 255.);
        self.band
            .push([x as f32, y as f32, z as f32, 0., 0., 0., r, g, b, opacity]);
    }
    /// A ray as its light went, from `clear` m beyond the lens, and its echo;
    /// `px` is one pixel in metres.
    fn ray(&mut self, ray: &RayRow, clear: f64, px: f64) {
        // Just off what it ends on, so that the floor does not cut through it.
        let at = |[x, y, z]: [f64; 3]| [x, y, z + 0.002];
        let turned = mirrored(ray);
        let ([x, y, z], [a, b, c]) = (ray.from, *turned.first().unwrap_or(&ray.to));
        // Start outside the body: hundreds of rays meeting at the turret
        // would otherwise cover the robot.
        let length = (a - x).hypot(b - y);
        if length > clear {
            let k = clear / length;
            let width = if ray.metres > 0. { 0.8 } else { 0.3 };
            self.line(
                at([x + (a - x) * k, y + (b - y) * k, z + (c - z) * k]),
                at([a, b, c]),
                width * px,
                Ink::Ray,
            );
        }
        for pair in turned.windows(2) {
            self.line(at(pair[0]), at(pair[1]), 1.2 * px, Ink::Mirror);
        }
        if ray.metres > 0. {
            let (end, ink) = turned
                .last()
                .map_or((ray.to, Ink::Gold), |&end| (end, Ink::Mirror));
            self.disc(at(end), 1.4 * px, ink)
        }
    }
    fn disc(&mut self, [x, y, z]: [f64; 3], r: f64, ink: Ink) {
        let p = |i: f64| {
            let (s, c) = (TAU * i / 16.).sin_cos();
            [x + r * c, y + r * s, z]
        };
        for i in 0..16 {
            self.triangle([[x, y, z], p(i as f64), p((i + 1) as f64)], ink);
        }
    }
}

pub fn triangles(s: &Session, f: SceneView, pr: &Projection, dark: bool) -> Overlay {
    /// Above the rugs of a scene, below anything that stands on the floor.
    const TRAIL: f64 = 0.018;
    const CLEAR: f64 = 0.2;
    let mut m = Marks {
        vertices: Vec::new(),
        band: Vec::new(),
        dark,
    };
    // The scanner's plane; without a scanner the map lies with the trail.
    let plane = s.geometry.lidar.as_ref().map_or(TRAIL, |l| l.position[2]);
    let px = 1. / pr.z;
    for v in &s.soft {
        let tri = [1, 4, 7].map(|i| [v[i] as f64, v[i + 1] as f64, v[i + 2] as f64]);
        // The macOS skin: dark blue sack or teal upholstery, shaded flat per facet.
        let cloth: [u8; 3] = match (v[0] == 1., dark) {
            (true, false) => [58, 80, 116],
            (true, true) => [72, 96, 134],
            (false, false) => [72, 106, 120],
            (false, true) => [86, 122, 138],
        };
        let [a, b, c] = tri;
        let (u, w): ([f64; 3], [f64; 3]) = (
            std::array::from_fn(|i| b[i] - a[i]),
            std::array::from_fn(|i| c[i] - a[i]),
        );
        let n = [
            u[1] * w[2] - u[2] * w[1],
            u[2] * w[0] - u[0] * w[2],
            u[0] * w[1] - u[1] * w[0],
        ];
        // The light (-0.4, -0.65, 1), normalised.
        let slope = (-0.318 * n[0] - 0.517 * n[1] + 0.795 * n[2]).abs()
            / (n[0] * n[0] + n[1] * n[1] + n[2] * n[2])
                .sqrt()
                .max(f64::MIN_POSITIVE);
        let shade = 0.62 + 0.38 * slope;
        m.coloured(tri, cloth.map(|v| (f64::from(v) * shade) as u8));
    }
    if f.coverage {
        m.brushed(&s.motion.marks, px);
    }
    if f.trail {
        for (&[x, y], &[u, v]) in s.trail.iter().zip(s.trail.iter().skip(1)) {
            // Blue is the robot's own map and path while they are shown.
            let ink = if f.robot { Ink::Green } else { Ink::Blue };
            m.line([x, y, TRAIL], [u, v, TRAIL], 2.4 * px, ink)
        }
    }
    if let Some(q) = s.scene.dock.as_ref().filter(|v| v.len() >= 2) {
        m.disc([q[0], q[1], TRAIL], (4. * px).max(0.09), Ink::Green);
    }
    if f.rays {
        for ray in s.active_rays() {
            m.ray(ray, CLEAR, px);
        }
    }
    // In the isometric view the robot's map lies at the height its scanner
    // sees, so that the scene hides it as it hides everything else.
    let map = &s.map;
    if f.robot && f.iso && map.fitted() && map.head.width != 0 {
        let place = |x: f64, y: f64, z: f64| {
            let (x, y) = map.place(x, y);
            [x, y, z]
        };
        let width = map.head.width as usize;
        for (i, _) in map.grid.iter().enumerate().filter(|(_, v)| **v == 1) {
            let (x, y) = map.corner((i % width) as f64, (i / width) as f64);
            let (u, v) = (x + map.head.cell, y + map.head.cell);
            m.quad(
                [(x, y), (u, y), (u, v), (x, v)].map(|(x, y)| place(x, y, plane)),
                Ink::Blue,
            );
        }
        let metres = |p: [f64; 2]| place(p[0], p[1], TRAIL);
        for pair in map.path.windows(2) {
            m.line(metres(pair[0]), metres(pair[1]), 1.7 * px, Ink::Blue);
        }
        if map.head.pose_valid == 1 {
            let [x, y, _] = place(map.head.x, map.head.y, 0.);
            m.disc([x, y, plane], 4. * px, Ink::Gold);
        }
    }
    let r = s.live;
    if f.contacts && r.bumper != 0 {
        let [px0, py0, yaw] = r.pose;
        let (x, y) = s.geometry.shell_centre(px0, py0, yaw);
        // Just outside the shell, so that it does not hide the arc.
        let radius = s.geometry.radius + 0.0055;
        let at = |i: f64| {
            let (sn, cs) = (yaw - FRAC_PI_2 + std::f64::consts::PI * i / 24.).sin_cos();
            [x + radius * cs, y + radius * sn, 0.07]
        };
        for i in 0..24 {
            m.line(at(i as f64), at((i + 1) as f64), 4. * px, Ink::Red)
        }
    }
    Overlay {
        band: m.band,
        solid: m.vertices,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Three marks of a robot going ahead with three blades.
    fn marks() -> [VecDeque<Sweep3>; 2] {
        let mark = |x: f32, join| {
            let mut mark = Sweep3::default();
            (mark.a, mark.b, mark.join, mark.blades) = ([x, 0.1, 0.], [x, -0.1, 0.], join, 3);
            mark.tips[..3].copy_from_slice(&[[x, 1., 0.], [x, 2., 0.], [x, 3., 0.]]);
            mark
        };
        let both = JOIN_MAIN | JOIN_SIDE;
        [
            [mark(0., 0), mark(1., both), mark(2., both)].into(),
            VecDeque::new(),
        ]
    }

    #[test]
    fn a_line_for_every_blade_and_a_see_through_band_with_soft_edges() {
        let mut m = Marks {
            vertices: Vec::new(),
            band: Vec::new(),
            dark: false,
        };
        m.brushed(&marks(), 0.01);
        // Two steps of three blades, a quad each.
        assert_eq!(m.vertices.len(), 2 * 3 * 6);
        let at = |v: &[f32; 9]| (v[1] * 10.).round() / 10.;
        assert!([1., 2., 3.]
            .iter()
            .all(|&y| m.vertices.iter().any(|v| at(v) == y)));
        // The body of both steps comes before any edge.
        let (body, edges) = m.band.split_at(2 * 6);
        assert!(body.iter().all(|v| v[9] == BAND && v[1].abs() == 0.1));
        assert_eq!(edges.len(), 2 * 2 * 6);
        assert!(edges.iter().all(|v| match v[9] {
            0. => (v[1].abs() - 0.11).abs() < 1e-6,
            o => o == BAND && v[1].abs() == 0.1,
        }));
    }

    #[test]
    fn a_ray_is_drawn_from_the_lens_down_to_where_it_ends() {
        let mut m = Marks {
            vertices: Vec::new(),
            band: Vec::new(),
            dark: false,
        };
        let ray = RayRow {
            from: [0., 0., 0.09],
            to: [1., 0., 0.],
            metres: 1.0,
            ..RayRow::default()
        };
        m.ray(&ray, 0.2, 0.001);
        let height = |v: &[f32; 9]| ((v[2] - 0.002) * 1000.).round() as i32;
        // The line, from 0.2 m out, then the echo's disc.
        assert!(m.vertices[..6].iter().all(|v| match v[0] < 0.5 {
            true => height(v) == 72,
            false => height(v) == 0,
        }));
        assert!(m.vertices[6..].iter().all(|v| height(v) == 0));
        assert_eq!(m.vertices.len(), 6 + 16 * 3);
    }

    #[test]
    fn marks_close_together_share_a_quad_of_the_band() {
        let mut m = Marks {
            vertices: Vec::new(),
            band: Vec::new(),
            dark: false,
        };
        // Ten marks 3 mm apart: a quad where 12, 24 and 27 mm are reached.
        let close = (0..10).map(|i| {
            let mut mark = Sweep3::default();
            let x = 0.003 * i as f32;
            (mark.a, mark.b, mark.join) = ([x, 0.1, 0.], [x, -0.1, 0.], JOIN_MAIN);
            mark
        });
        m.brushed(&[close.collect(), VecDeque::new()], 0.01);
        let quads = &m.band[..3 * 6];
        assert_eq!(m.band.len(), 3 * 18);
        let mut far: Vec<i32> = quads
            .iter()
            .map(|v| (v[0] * 1000.).round() as i32)
            .collect();
        far.sort_unstable();
        far.dedup();
        assert_eq!(far, [0, 12, 24, 27]);
    }
}
