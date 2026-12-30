// SPDX-License-Identifier: Apache-2.0
//! What lies and moves over a scene's mesh, as triangles that share its depth
//! buffer, so that walls and furniture hide it: the soft bodies, the trail, the
//! dock, the rays, the robot's own map and its contacts. They are made anew for
//! each picture and drawn unlit. The floor the brushes have swept is kept
//! instead: [`brush_floor`](crate::brush_floor).
use crate::{
    drawing::Ink,
    geometry::Drawn,
    map::RobotMap,
    readouts::mirrored,
    scene_view::{Projection, SceneView},
    Session,
};
use std::f64::consts::{FRAC_PI_2, TAU};
use sweepersim_engine::host::RayRow;

/// A corner of a triangle, in scene metres, as the renderers' buffers take it.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Vertex {
    pub at: [f32; 3],
    pub colour: [u8; 4],
}

/// The bytes of `vertices`.
pub fn bytes(vertices: &[Vertex]) -> &[u8] {
    // SAFETY: repr(C) without padding.
    unsafe { std::slice::from_raw_parts(vertices.as_ptr().cast(), size_of_val(vertices)) }
}

/// Tells one picture's triangles from another's.
pub fn digest(vertices: &[Vertex]) -> u32 {
    crc32fast::hash(bytes(vertices))
}

struct Marks<'a> {
    vertices: &'a mut Vec<Vertex>,
    dark: bool,
}
impl Marks<'_> {
    fn triangle(&mut self, points: [[f64; 3]; 3], ink: Ink) {
        // What these lie over is pale in both appearances: a mirrored ray
        // stands out on it in its deep colour only.
        let dark = self.dark && !matches!(ink, Ink::Mirror);
        self.coloured(points, ink.rgb(dark));
    }
    fn coloured(&mut self, points: [[f64; 3]; 3], rgb: [u8; 3]) {
        self.tinted(points, rgb, 255);
    }
    fn tinted(&mut self, points: [[f64; 3]; 3], [r, g, b]: [u8; 3], alpha: u8) {
        self.vertices.extend(points.map(|[x, y, z]| Vertex {
            at: [x as f32, y as f32, z as f32],
            colour: [r, g, b, alpha],
        }));
    }
    /// The floor of the robot's rooms, one quad per run of a row, at `z`.
    fn rooms(&mut self, map: &RobotMap, z: f64) {
        let width = map.head.width as usize;
        for row in 0..map.head.height as usize {
            let mut start = 0;
            while start < width {
                let room = map.room(row * width + start);
                let mut end = start + 1;
                while end < width && map.room(row * width + end) == room {
                    end += 1;
                }
                if room != 0 {
                    let (x, y) = map.corner(start as f64, row as f64);
                    let (u, v) = map.corner(end as f64, row as f64 + 1.);
                    let [a, b, c, d] = [(x, y), (u, y), (u, v), (x, v)].map(|(x, y)| {
                        let (x, y) = map.place(x, y);
                        [x, y, z]
                    });
                    let ink = Ink::RoomWash(room);
                    // What lies under them is pale in both appearances.
                    let (rgb, alpha) = (ink.rgb(false), (ink.alpha() * 255.) as u8);
                    self.tinted([a, b, c], rgb, alpha);
                    self.tinted([a, c, d], rgb, alpha);
                }
                start = end;
            }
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

/// Puts in `out` what lies over the mesh, in place of what it holds.
pub fn triangles(s: &Session, f: SceneView, pr: &Projection, dark: bool, out: &mut Vec<Vertex>) {
    /// Above the rugs of a scene, below anything that stands on the floor.
    const TRAIL: f64 = 0.018;
    const CLEAR: f64 = 0.2;
    out.clear();
    let mut m = Marks {
        vertices: out,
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
    // Before what lies on them: they are blended over the floor alone.
    if f.robot && s.map.fitted() && f.map == crate::scene_view::MAP_BESIDE_SCENE {
        m.rooms(&s.map, TRAIL - 0.004);
    }
    if f.trail {
        for (&[x, y], &[u, v]) in s.trail.iter().zip(s.trail.iter().skip(1)) {
            // Blue is the robot's own map and path while they are shown.
            let ink = if f.robot { Ink::Green } else { Ink::Blue };
            m.line([x, y, TRAIL], [u, v, TRAIL], 2.4 * px, ink)
        }
    }
    let marked = !crate::robot_model::station_drawn(s, f.iso);
    if let Some(q) = s.scene.dock.as_ref().filter(|v| marked && v.len() >= 2) {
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
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_ray_is_drawn_from_the_lens_down_to_where_it_ends() {
        let mut vertices = Vec::new();
        let mut m = Marks {
            vertices: &mut vertices,
            dark: false,
        };
        let ray = RayRow {
            from: [0., 0., 0.09],
            to: [1., 0., 0.],
            metres: 1.0,
            ..RayRow::default()
        };
        m.ray(&ray, 0.2, 0.001);
        let height = |v: &Vertex| ((v.at[2] - 0.002) * 1000.).round() as i32;
        // The line, from 0.2 m out, then the echo's disc.
        assert!(vertices[..6].iter().all(|v| match v.at[0] < 0.5 {
            true => height(v) == 72,
            false => height(v) == 0,
        }));
        assert!(vertices[6..].iter().all(|v| height(v) == 0));
        assert_eq!(vertices.len(), 6 + 16 * 3);
        assert_eq!(bytes(&vertices).len(), 16 * vertices.len());
    }
}
