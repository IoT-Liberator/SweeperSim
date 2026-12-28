// SPDX-License-Identifier: Apache-2.0
//! What lies and moves over a scene's mesh, as triangles that share its depth
//! buffer, so that walls and furniture hide it: the soft bodies, the brush
//! marks, the trail, the dock, the rays, the robot's own map and its contacts.
//! Each vertex is a point in scene metres, a zero normal (drawn unlit) and a colour.
use crate::{
    drawing::Ink,
    geometry::Drawn,
    readouts::mirrored,
    scene_view::{Projection, SceneView},
    Session,
};
use std::f64::consts::{FRAC_PI_2, TAU};
use sweepersim_engine::host::RayRow;
use sweepersim_engine::view::{JOIN_MAIN, JOIN_SIDE};

struct Marks {
    vertices: Vec<[f32; 9]>,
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
    /// A ray as its light went, from `clear` m beyond the lens, and its echo,
    /// at the height `z`; `px` is one pixel in metres.
    fn ray(&mut self, ray: &RayRow, clear: f64, z: f64, px: f64) {
        let at = |[x, y]: [f64; 2]| [x, y, z];
        let turned = mirrored(ray);
        let ([x, y], [a, b]) = (ray.from, *turned.first().unwrap_or(&ray.to));
        // Start outside the body: hundreds of rays meeting at the turret
        // would otherwise cover the robot.
        let length = (a - x).hypot(b - y);
        if length > clear {
            let k = clear / length;
            let width = if ray.metres > 0. { 0.8 } else { 0.3 };
            self.line(
                at([x + (a - x) * k, y + (b - y) * k]),
                at([a, b]),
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

pub fn triangles(s: &Session, f: SceneView, pr: &Projection, dark: bool) -> Vec<[f32; 9]> {
    /// Above the rugs of a scene, below anything that stands on the floor.
    const TRAIL: f64 = 0.018;
    const CLEAR: f64 = 0.2;
    let mut m = Marks {
        vertices: Vec::new(),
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
        let at = |q: [f32; 3]| [q[0] as f64, q[1] as f64, q[2] as f64 + 0.002];
        for (i, marks) in s.motion.marks.iter().enumerate() {
            for (a, b) in marks
                .iter()
                .zip(marks.iter().skip(1))
                .filter(|(_, b)| b.join != 0)
            {
                if i == 0 && b.join & JOIN_MAIN != 0 {
                    m.quad([at(a.a), at(a.b), at(b.b), at(b.a)], Ink::Sea)
                }
                if b.join & JOIN_SIDE != 0 {
                    let lift = |q: [f32; 3]| {
                        let [x, y, z] = at(q);
                        [x, y, z + 0.001]
                    };
                    for (&from, &to) in a.tips[..b.blades as usize].iter().zip(&b.tips) {
                        m.line(lift(from), lift(to), px, Ink::Gold);
                    }
                }
            }
        }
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
            m.ray(ray, CLEAR, plane, px);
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
    m.vertices
}
