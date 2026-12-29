// SPDX-License-Identifier: Apache-2.0
use super::*;
use naui_core::Bitmap;
use sweepersim_gui_shared::{
    robot_model,
    drawing::{self, Ink, Surface, P},
    point_cloud,
    scene::Display,
    scene_overlay::{self, Vertex},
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

#[derive(Default)]
pub struct SceneCanvas {
    stage: stage::Stage,
    mesh: Display,
    cache: Option<(Vec<u8>, Bitmap)>,
    /// What lies over the mesh, made anew for each picture.
    over: Vec<Vertex>,
    error: String,
}
impl SceneCanvas {
    pub fn loaded(&self) -> bool {
        !self.mesh.is_empty() && self.cache.is_some() && self.error.is_empty()
    }
    pub fn load(&mut self, mesh: std::result::Result<Display, String>) {
        *self = Self::default();
        match mesh {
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
            let marked = !robot_model::station_drawn(s, f.iso);
            scene_overlay::triangles(s, f, &pr, dark, &mut self.over);
            let brushes = [f.main_brush, f.side_brush];
            let floor = brushes.contains(&true).then_some(1. / pr.z);
            let r = s.live;
            let eye = pr.eye().extend(0.).to_array();
            let mut key = Vec::new();
            for v in mat.to_cols_array() {
                key.extend_from_slice(&v.to_le_bytes());
            }
            let [main, side] = s.motion.stats().brush_seconds;
            for v in [r.pose[0], r.pose[1], r.pose[2], main, side] {
                key.extend_from_slice(&v.to_le_bytes());
            }
            key.extend_from_slice(&x.to_le_bytes());
            key.extend_from_slice(&y.to_le_bytes());
            key.extend_from_slice(&s.motion.latest.sequence.to_le_bytes());
            let dots = f.cloud.then(|| (point_cloud::DOT * scale) as f32);
            key.extend_from_slice(&dots.unwrap_or_default().to_le_bytes());
            if dots.is_some() {
                key.extend_from_slice(&s.cloud.points.began.to_le_bytes());
                key.extend_from_slice(&s.cloud.points.len().to_le_bytes());
            }
            key.push(u8::from(dark));
            key.extend(s.fitted().map(u8::from));
            key.extend(brushes.map(u8::from));
            if floor.is_some() {
                for layer in s.motion.floor.layers(1. / pr.z, dark, brushes) {
                    key.extend_from_slice(&layer.corners.began.to_le_bytes());
                    key.extend_from_slice(&layer.shown.to_le_bytes());
                }
            }
            key.extend_from_slice(&self.over.len().to_le_bytes());
            key.extend_from_slice(&scene_overlay::digest(&self.over).to_le_bytes());
            if self.cache.as_ref().is_none_or(|(k, _)| *k != key) {
                match self.stage.scene(
                    &self.mesh,
                    mat,
                    eye,
                    x,
                    y,
                    dark,
                    Some(s),
                    f.iso,
                    dots,
                    floor,
                    brushes,
                    &self.over,
                ) {
                    Ok(bitmap) => {
                        // Drawn without the robot: not to be kept.
                        // Nor with the marker of a station that now stands.
                        if self.stage.waiting || marked == robot_model::station_drawn(s, f.iso) {
                            key.clear();
                        }
                        self.cache = Some((key, bitmap));
                        if let Some(why) = self.stage.problem.take() {
                            self.error = why;
                        }
                    }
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
        drawing::scene(&mut Fluent(p, dark), s, f, w, h, solid);
        if !self.error.is_empty() {
            drawing::scene_notice(&mut Fluent(p, dark), s, f, &self.error, w, h);
            p.set_opacity(1.);
        }
    }
}
