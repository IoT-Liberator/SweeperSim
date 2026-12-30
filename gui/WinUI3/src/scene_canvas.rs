// SPDX-License-Identifier: Apache-2.0
//! The scene's picture: the shared drawing on the window's painter, over the
//! mesh that `stage` renders.
use super::*;
use naui_core::Bitmap;
use sweepersim_gui_shared::{
    drawing::{self, Ink, Surface, P},
    point_cloud, robot_model,
    scene::Display,
    scene_overlay::{self, Vertex},
    scene_view::{Projection, SceneView},
};

/// The painter, whether its window is dark and whether it asks for contrast.
pub struct Fluent<'a>(pub &'a mut Painter, pub bool, pub bool);
fn at(p: P) -> Point {
    Point::new(p.0, p.1)
}
impl Fluent<'_> {
    /// The colour of an ink, with the painter's opacity set to match.
    fn color(&mut self, c: Ink) -> Color {
        self.0.set_opacity(c.alpha());
        let [r, g, b] = c.shown(self.1, self.2);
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
        mut view: SceneView,
        (dark, contrast): (bool, bool),
        density: f64,
    ) {
        let (w, h) = (p.width(), p.height());
        if w < 30. || h < 30. {
            return;
        }
        let projection = Projection::new(s, view, w, h);
        let mesh = !self.mesh.is_empty() && matches!(view.map, 0 | 2);
        if mesh {
            let camera = projection.direct3d();
            let scale = density.min(3200. / w).min(2000. / h);
            let (x, y) = (((scale * w) as u32).max(1), ((scale * h) as u32).max(1));
            let marked = !robot_model::station_drawn(s, view.iso);
            scene_overlay::triangles(s, view, &projection, dark, &mut self.over);
            let brushes = [view.main_brush, view.side_brush];
            let floor = brushes.contains(&true).then_some(1. / projection.z);
            let r = s.live;
            let eye = projection.eye().extend(0.).to_array();
            let mut key = Vec::new();
            for v in camera.to_cols_array() {
                key.extend_from_slice(&v.to_le_bytes());
            }
            let [main, side] = s.motion.stats().brush_seconds;
            for v in [r.pose[0], r.pose[1], r.pose[2], main, side] {
                key.extend_from_slice(&v.to_le_bytes());
            }
            key.extend_from_slice(&x.to_le_bytes());
            key.extend_from_slice(&y.to_le_bytes());
            key.extend_from_slice(&s.motion.latest.sequence.to_le_bytes());
            let dots = view.cloud.then(|| (point_cloud::DOT * scale) as f32);
            key.extend_from_slice(&dots.unwrap_or_default().to_le_bytes());
            if dots.is_some() {
                key.extend_from_slice(&s.cloud.points.began.to_le_bytes());
                key.extend_from_slice(&s.cloud.points.len().to_le_bytes());
            }
            key.push(u8::from(dark));
            key.extend(s.fitted().map(u8::from));
            key.extend(brushes.map(u8::from));
            if floor.is_some() {
                for layer in s.motion.floor.layers(1. / projection.z, dark, brushes) {
                    key.extend_from_slice(&layer.corners.began.to_le_bytes());
                    key.extend_from_slice(&layer.shown.to_le_bytes());
                }
            }
            key.extend_from_slice(&self.over.len().to_le_bytes());
            key.extend_from_slice(&scene_overlay::digest(&self.over).to_le_bytes());
            if self.cache.as_ref().is_none_or(|(k, _)| *k != key) {
                match self.stage.scene(
                    &self.mesh,
                    camera,
                    eye,
                    x,
                    y,
                    dark,
                    Some(s),
                    view.iso,
                    dots,
                    floor,
                    brushes,
                    &self.over,
                ) {
                    Ok(bitmap) => {
                        // Drawn without the robot: not to be kept.
                        // Nor with the marker of a station that now stands.
                        if self.stage.waiting || marked == robot_model::station_drawn(s, view.iso) {
                            key.clear();
                        }
                        self.cache = Some((key, bitmap));
                        self.error.clear();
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
        view.solid = solid;
        drawing::scene(&mut Fluent(p, dark, contrast), s, view, w, h, solid);
        if !self.error.is_empty() {
            let painter = &mut Fluent(p, dark, contrast);
            drawing::scene_notice(painter, s, view, &self.error, w, h);
            p.set_opacity(1.);
        }
    }
}
