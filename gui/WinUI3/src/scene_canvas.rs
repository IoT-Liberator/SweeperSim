// SPDX-License-Identifier: Apache-2.0
use super::*;
use naui_core::Bitmap;
use std::f64::consts::{FRAC_PI_2, TAU};
use sweepersim_gui_shared::{
    diagrams::{self, Ink, Surface, P},
    scene,
    scene_view::{Projection, SceneView},
};

pub struct Fluent<'a>(pub &'a mut Painter, pub bool);
fn at(p: P) -> Point {
    Point::new(p.0, p.1)
}
impl Fluent<'_> {
    /// The colour of an ink, with the painter's opacity set to match.
    fn color(&mut self, c: Ink) -> Color {
        self.0.set_opacity(c.alpha());
        let [r, g, b] = c.rgb(self.1);
        Color::rgb(r, g, b)
    }
}
impl Surface for Fluent<'_> {
    fn line(&mut self, a: P, b: P, c: Ink, t: f64) {
        let color = self.color(c);
        self.0.line(at(a), at(b), color, t)
    }
    fn rect(&mut self, (x, y): P, w: f64, h: f64, c: Ink) {
        let color = self.color(c);
        self.0.fill_rect(Rect::new(x, y, w, h), color)
    }
    fn disc(&mut self, a: P, r: f64, c: Ink) {
        let color = self.color(c);
        self.0.fill_circle(at(a), r, color)
    }
    fn polygon(&mut self, v: &[P], c: Ink) {
        let color = self.color(c);
        self.0
            .fill_polygon(&v.iter().copied().map(at).collect::<Vec<_>>(), color)
    }
    fn width(&mut self, s: &str, size: f64) -> f64 {
        self.0.text_width(s, size)
    }
    fn text(&mut self, (x, y): P, s: &str, size: f64, c: Ink, align: f64) {
        let width = if align == 0. {
            0.
        } else {
            self.0.text_width(s, size) * align
        };
        let color = self.color(c);
        self.0.text(s, Point::new(x - width, y), size, color)
    }
}

/// Loose triangles on and above the floor, in the renderer's vertex layout.
struct Marks {
    bytes: Vec<u8>,
    dark: bool,
}
impl Marks {
    fn triangle(&mut self, points: [[f64; 3]; 3], ink: Ink) {
        self.coloured(points, ink.rgb(self.dark));
    }
    fn coloured(&mut self, points: [[f64; 3]; 3], rgb: [u8; 3]) {
        let [r, g, b] = rgb.map(|v| f32::from(v) / 255.);
        for [x, y, z] in points {
            let v = [
                x as f32, y as f32, z as f32, 0., 0., 1., r, g, b, -1., 0., 0., 0.,
            ];
            for f in v {
                self.bytes.extend_from_slice(&f.to_le_bytes());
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

/// What moves over the floor, as solid geometry so that walls and furniture hide it.
fn moving(s: &Session, f: SceneView, pr: &Projection, dark: bool) -> Vec<u8> {
    /// Above the rugs of a scene, below anything that stands on the floor.
    const TRAIL: f64 = 0.018;
    const CLEAR: f64 = 0.2;
    let mut m = Marks {
        bytes: Vec::new(),
        dark,
    };
    // The scanner's plane; without a scanner the map lies with the trail.
    let plane = s.geometry.lidar.as_ref().map_or(TRAIL, |l| l.position[2]);
    let px = 1. / pr.z;
    for v in &s.view.soft[..s.view.triangles] {
        let tri = [1, 4, 7].map(|i| [v[i] as f64, v[i + 1] as f64, v[i + 2] as f64]);
        // The macOS skin: brown sack or grey upholstery, shaded flat per facet.
        let cloth: [u8; 3] = match (v[0] == 1., dark) {
            (true, false) => [162, 132, 94],
            (true, true) => [172, 142, 104],
            (false, false) => [142, 142, 147],
            (false, true) => [152, 152, 157],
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
        for (i, marks) in s.view.marks.iter().enumerate() {
            for (a, b) in marks
                .iter()
                .zip(marks.iter().skip(1))
                .filter(|(_, b)| b.join != 0)
            {
                if i == 0 {
                    m.quad([at(a.a), at(a.b), at(b.b), at(b.a)], Ink::Sea)
                }
                let lift = |q: [f32; 3]| {
                    let [x, y, z] = at(q);
                    [x, y, z + 0.001]
                };
                m.line(lift(a.tip), lift(b.tip), px, Ink::Gold);
            }
        }
    }
    if f.trail {
        for (&(x, y), &(u, v)) in s.trail.iter().zip(s.trail.iter().skip(1)) {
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
            let [x, y, a, b, d] = ray.points;
            // Start outside the body: hundreds of rays meeting at the turret
            // would otherwise cover the robot.
            let length = (a - x).hypot(b - y);
            if length > CLEAR {
                let k = CLEAR / length;
                let from = [x + (a - x) * k, y + (b - y) * k, plane];
                m.line(from, [a, b, plane], 0.8 * px, Ink::Ray);
            }
            if d > 0. {
                m.disc([a, b, plane], 1.4 * px, Ink::Gold)
            }
        }
    }
    // In the isometric view the robot's map lies at the height its scanner
    // sees, so that the scene hides it as it hides everything else.
    let map = s.view.map;
    if f.robot && f.iso && map.flags & 4 != 0 && map.width != 0 {
        let (sn, cs) = map.angle.sin_cos();
        let place =
            |x: f64, y: f64, z: f64| [cs * x - sn * y + map.tx, sn * x + cs * y + map.ty, z];
        let cell = |v: u32| (f64::from(v) - 512.) / 20.;
        for (i, _) in s.view.grid.iter().enumerate().filter(|(_, v)| **v == 1) {
            let (x, y) = (
                cell(map.x + i as u32 % map.width),
                cell(map.y + i as u32 / map.width),
            );
            let (u, v) = (x + 0.05, y + 0.05);
            m.quad(
                [(x, y), (u, y), (u, v), (x, v)].map(|(x, y)| place(x, y, plane)),
                Ink::Blue,
            );
        }
        let metres = |p: [f32; 2]| place(f64::from(p[0]) / 1000., f64::from(p[1]) / 1000., TRAIL);
        for pair in s.view.route.windows(2) {
            m.line(metres(pair[0]), metres(pair[1]), 1.7 * px, Ink::Blue);
        }
        if map.flags & 1 != 0 {
            let [x, y, _] = place(f64::from(map.x_mm) / 1000., f64::from(map.y_mm) / 1000., 0.);
            m.disc([x, y, plane], 4. * px, Ink::Gold);
        }
    }
    let r = s.live;
    if f.contacts && r.bumper != 0 {
        let (x, y) = s.geometry.shell_centre(r.x, r.y, r.yaw);
        // Just outside the shell, so that it does not hide the arc.
        let radius = s.geometry.radius + 0.0055;
        let at = |i: f64| {
            let (sn, cs) = (r.yaw - FRAC_PI_2 + std::f64::consts::PI * i / 24.).sin_cos();
            [x + radius * cs, y + radius * sn, 0.07]
        };
        for i in 0..24 {
            m.line(at(i as f64), at((i + 1) as f64), 4. * px, Ink::Red)
        }
    }
    m.bytes
}

#[derive(Default)]
pub struct SceneCanvas {
    stage: stage::Stage,
    mesh: Vec<[f32; 9]>,
    cache: Option<(Vec<u8>, Bitmap)>,
    error: String,
}
impl SceneCanvas {
    pub fn loaded(&self) -> bool {
        !self.mesh.is_empty() && self.cache.is_some() && self.error.is_empty()
    }
    pub fn load(&mut self, s: &Session) {
        *self = Self::default();
        match scene::mesh(&s.config.scene, &s.scene) {
            Ok(m) => self.mesh = m,
            Err(e) => self.error = e,
        }
    }
    /// `density` is the display's device pixels per unit of layout.
    pub fn paint(
        &mut self,
        p: &mut Painter,
        s: &Session,
        mut f: SceneView,
        ink: Color,
        density: f64,
    ) {
        let (w, h) = (p.width(), p.height());
        if w < 30. || h < 30. {
            return;
        }
        let pr = Projection::new(s, f, w, h);
        let dark = ink == Color::rgb(227, 230, 235);
        let mesh = !self.mesh.is_empty() && matches!(f.map, 0 | 2);
        if mesh {
            let mat = pr.direct3d();
            let scale = density.min(3200. / w).min(2000. / h);
            let (x, y) = (((scale * w) as u32).max(1), ((scale * h) as u32).max(1));
            let overlay = moving(s, f, &pr, dark);
            let physics = s.view.motion;
            let r = s.live;
            let placed = stage::Placed {
                physics: &physics,
                live: s.running(),
                seconds: [s.view.stats.brush_seconds; 2],
                at: (r.x, r.y, r.yaw),
            };
            let (sn, cs) = pr.angle.sin_cos();
            let len = pr.rise.hypot(pr.tilt).max(1e-6);
            let eye = [
                (-sn * pr.rise / len) as f32,
                (-cs * pr.rise / len) as f32,
                (pr.tilt / len) as f32,
                0.,
            ];
            let mut key = Vec::new();
            for v in mat.to_cols_array() {
                key.extend_from_slice(&v.to_le_bytes());
            }
            for v in [r.x, r.y, r.yaw, s.view.stats.brush_seconds] {
                key.extend_from_slice(&v.to_le_bytes());
            }
            key.extend_from_slice(&x.to_le_bytes());
            key.extend_from_slice(&y.to_le_bytes());
            key.extend_from_slice(&physics.sequence.to_le_bytes());
            key.push(u8::from(dark));
            key.extend_from_slice(&overlay);
            if self.cache.as_ref().is_none_or(|(k, _)| *k != key) {
                match self
                    .stage
                    .scene(&self.mesh, mat, eye, x, y, dark, Some(&placed), &overlay)
                {
                    Ok(bitmap) => self.cache = Some((key, bitmap)),
                    Err(e) => self.error = e,
                }
            }
            if let Some((_, bitmap)) = &self.cache {
                p.set_opacity(1.);
                p.draw_image(bitmap, Rect::new(0., 0., w, h));
            }
        }
        let solid = mesh && self.cache.is_some();
        f.solid = solid;
        diagrams::scene(&mut Fluent(p, dark), s, f, w, h, solid);
        if !self.error.is_empty() {
            p.set_opacity(1.);
            p.text(&self.error, Point::new(14., h - 40.), 12., ink);
        }
    }
}
