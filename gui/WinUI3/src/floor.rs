// SPDX-License-Identifier: Apache-2.0
use super::*;
use naui_core::Bitmap;
use sweepersim_desktop::{
    desktop::{Floor, Projection},
    diagrams::{self, Ink, Surface, P},
    model,
};

pub struct Fluent<'a>(pub &'a mut Painter, pub bool);
fn at(p: P) -> Point {
    Point::new(p.0, p.1)
}
impl Fluent<'_> {
    fn color(&self, c: Ink) -> Color {
        let [r, g, b] = c.rgb(self.1);
        Color::rgb(r, g, b)
    }
}
impl Surface for Fluent<'_> {
    fn line(&mut self, a: P, b: P, c: Ink, t: f64) {
        self.0.line(at(a), at(b), self.color(c), t)
    }
    fn rect(&mut self, (x, y): P, w: f64, h: f64, c: Ink) {
        self.0.fill_rect(Rect::new(x, y, w, h), self.color(c))
    }
    fn disc(&mut self, a: P, r: f64, c: Ink) {
        self.0.fill_circle(at(a), r, self.color(c))
    }
    fn polygon(&mut self, v: &[P], c: Ink) {
        self.0.fill_polygon(
            &v.iter().copied().map(at).collect::<Vec<_>>(),
            self.color(c),
        )
    }
    fn text(&mut self, (x, y): P, s: &str, size: f64, c: Ink, align: f64) {
        let width = if align == 0. {
            0.
        } else {
            self.0.text_width(s, size) * align
        };
        self.0
            .text(s, Point::new(x - width, y), size, self.color(c))
    }
}
#[derive(Default)]
pub struct House {
    stage: stage::Stage,
    mesh: Vec<[f32; 9]>,
    cache: Option<([f32; 16], u32, u32, bool, Bitmap)>,
    error: String,
}
impl House {
    pub fn loaded(&self) -> bool {
        !self.mesh.is_empty() && self.cache.is_some() && self.error.is_empty()
    }
    pub fn load(&mut self, s: &Session) {
        *self = Self::default();
        match model::house(&s.config.scene, &s.plan) {
            Ok(m) => self.mesh = m,
            Err(e) => self.error = e,
        }
    }
    pub fn paint(&mut self, p: &mut Painter, s: &Session, f: Floor, ink: Color) {
        let (w, h) = (p.width(), p.height());
        if w < 30. || h < 30. {
            return;
        }
        let pr = Projection::new(s, f, w, h);
        let point = |x, y, z| {
            let (a, b) = pr.at(x, y, z);
            Point::new(a, b)
        };
        let dark = ink == Color::rgb(227, 230, 235);
        let mesh = !self.mesh.is_empty() && matches!(f.map, 0 | 2);
        if mesh {
            let mat = pr.direct3d();
            let scale = (1800. / w).min(1200. / h).min(1.);
            let (x, y) = ((scale * w) as u32, (scale * h) as u32);
            if self
                .cache
                .as_ref()
                .is_none_or(|(a, b, c, d, _)| (*a, *b, *c, *d) != (mat.to_cols_array(), x, y, dark))
            {
                match self.stage.room(&self.mesh, mat, x, y, dark) {
                    Ok(bitmap) => self.cache = Some((mat.to_cols_array(), x, y, dark, bitmap)),
                    Err(e) => self.error = e,
                }
            }
            if let Some((_, _, _, _, bitmap)) = &self.cache {
                p.draw_image(bitmap, Rect::new(0., 0., w, h));
            }
            for v in &s.view.soft[..s.view.triangles] {
                let tri = [1, 4, 7].map(|i| point(v[i] as f64, v[i + 1] as f64, v[i + 2] as f64));
                p.fill_polygon(
                    &tri,
                    if v[0] == 1. {
                        Color::rgb(196, 128, 63)
                    } else {
                        Color::rgb(60, 120, 178)
                    },
                );
            }
        }
        diagrams::scene(
            &mut Fluent(p, dark),
            s,
            f,
            w,
            h,
            mesh && self.cache.is_some(),
        );
        if !self.error.is_empty() {
            p.text(&self.error, Point::new(14., 100.), 12., ink);
        }
    }
}
