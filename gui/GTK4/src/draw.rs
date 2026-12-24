// SPDX-License-Identifier: Apache-2.0
use gtk::cairo::Context;
use std::f64::consts::TAU;
pub use sweepersim_gui_shared::scene_view::{Projection, SceneView};
use sweepersim_gui_shared::{
    diagrams::{self, Ink, Surface, P},
    Session,
};
type Color = (f64, f64, f64);
const BLUE: Color = (0.17, 0.52, 0.96);
const AMBER: Color = (0.95, 0.55, 0.16);
fn fg() -> Color {
    if adw::StyleManager::default().is_dark() {
        (0.9, 0.92, 0.96)
    } else {
        (0.12, 0.14, 0.18)
    }
}
fn ink(c: &Context, p: Color, a: f64) {
    c.set_source_rgba(p.0, p.1, p.2, a);
}
fn text(c: &Context, x: f64, y: f64, s: &str, p: Color) {
    ink(c, p, 1.);
    c.move_to(x, y);
    let _ = c.show_text(s);
}
fn stroke(c: &Context, color: Color, width: f64, a: f64) {
    ink(c, color, a);
    c.set_line_width(width);
    let _ = c.stroke();
}
fn line(c: &Context, a: (f64, f64), b: (f64, f64)) {
    c.move_to(a.0, a.1);
    c.line_to(b.0, b.1);
}
fn point(c: &Context, (x, y): (f64, f64), r: f64, col: Color) {
    ink(c, col, 1.);
    c.arc(x, y, r, 0., TAU);
    let _ = c.fill();
}

struct Cairo<'a>(&'a Context, bool);
impl Cairo<'_> {
    fn color(&self, c: Ink) {
        let [r, g, b] = c.rgb(self.1).map(|n| n as f64 / 255.);
        self.0.set_source_rgba(r, g, b, c.alpha())
    }
}
impl Surface for Cairo<'_> {
    fn line(&mut self, a: P, b: P, c: Ink, t: f64) {
        self.color(c);
        self.0.set_line_width(t);
        line(self.0, a, b);
        let _ = self.0.stroke();
    }
    fn rect(&mut self, (x, y): P, w: f64, h: f64, c: Ink) {
        self.color(c);
        self.0.rectangle(x, y, w, h);
        let _ = self.0.fill();
    }
    fn disc(&mut self, (x, y): P, r: f64, c: Ink) {
        self.color(c);
        self.0.arc(x, y, r, 0., TAU);
        let _ = self.0.fill();
    }
    fn polygon(&mut self, v: &[P], c: Ink) {
        self.color(c);
        for &(x, y) in v {
            self.0.line_to(x, y)
        }
        self.0.close_path();
        let _ = self.0.fill();
    }
    fn width(&mut self, s: &str, size: f64) -> f64 {
        self.0.set_font_size(size);
        self.0.text_extents(s).map_or(0., |m| m.x_advance())
    }
    fn text(&mut self, (x, y): P, s: &str, size: f64, c: Ink, align: f64) {
        self.color(c);
        self.0.set_font_size(size);
        let dx = if align == 0. {
            0.
        } else {
            self.0.text_extents(s).map_or(0., |m| m.x_advance()) * align
        };
        self.0.move_to(x - dx, y + size);
        let _ = self.0.show_text(s);
    }
}
fn painter(c: &Context) -> Cairo<'_> {
    c.select_font_face(
        "Adwaita Sans",
        gtk::cairo::FontSlant::Normal,
        gtk::cairo::FontWeight::Normal,
    );
    Cairo(c, adw::StyleManager::default().is_dark())
}
pub fn scene(c: &Context, s: &Session, f: SceneView, w: f64, h: f64, mesh: bool) {
    diagrams::scene(&mut painter(c), s, f, w, h, mesh)
}
pub fn twin(c: &Context, s: &Session, w: f64, h: f64) {
    diagrams::twin(&mut painter(c), s, w, h)
}
pub fn wiring(c: &Context, s: &Session, w: f64, h: f64, bus: usize) {
    diagrams::wiring(&mut painter(c), s, w, h, bus)
}
pub fn logic(
    c: &Context,
    s: &Session,
    w: f64,
    h: f64,
    review: u64,
    span: f64,
    mcu: bool,
    linux: bool,
) {
    diagrams::logic(
        &mut painter(c),
        &s.lanes(review, span, mcu, linux),
        w,
        h,
        s.timeline_end(review),
        span,
    )
}
pub fn plots(c: &Context, s: &Session, w: f64, h: f64, tick: u64, span: u64) {
    c.set_font_size(13.);
    for (i, plot) in s
        .plots(tick, span, w.max(2.) as usize)
        .into_iter()
        .enumerate()
    {
        let (pairs, max, name) = (plot.samples, plot.scale, plot.title);
        let count = pairs.len();
        let y = (i as f64 + 0.5) * h / 4.;
        line(c, (8., y), (w - 8., y));
        stroke(c, fg(), 1., 0.18);
        text(c, 12., y - h / 8. + 18., &name, fg());
        text(c, w - 80., y - h / 8. + 18., &format!("±{max:.2}"), fg());
        for (j, color) in [BLUE, AMBER].iter().enumerate() {
            for (k, v) in pairs.iter().enumerate() {
                c.line_to(
                    12. + k as f64 * (w - 24.) / (count - 1) as f64,
                    y - v[j] / max * h / 13.,
                );
            }
            stroke(c, *color, 1.8, 0.95);
        }
    }
}
pub fn laser(c: &Context, e: &Session, w: f64, h: f64, range: f64) {
    let size = (w.min(h) * 0.46).max(1.);
    let scale = size / range;
    let (x, y) = (w * 0.5, h * 0.5);
    c.set_font_size(12.);
    for n in 1..=4 {
        let r = size * n as f64 / 4.;
        c.arc(x, y, r, 0., TAU);
        stroke(c, fg(), 1., 0.21);
        text(c, x + 3., y - r - 2., &format!("{:.2} m", r / scale), fg());
    }
    let _ = c.save();
    c.arc(x, y, size, 0., TAU);
    c.clip();
    for i in 0..12 {
        let (sn, cs) = (i as f64 * TAU / 12.).sin_cos();
        line(c, (x, y), (x + cs * size, y + sn * size));
    }
    stroke(c, fg(), 1., 0.14);
    let (sn, cs) = e.live.yaw.sin_cos();
    for ray in e.active_rays() {
        let [a, b, u, v, d] = ray.points;
        if d <= 0. {
            continue;
        }
        let q = (
            x + scale * (sn * (u - a) - cs * (v - b)),
            y - scale * (cs * (u - a) + sn * (v - b)),
        );
        line(c, (x, y), q);
        stroke(c, BLUE, 0.9, 0.16);
        point(c, q, 1.8, AMBER);
    }
    let _ = c.restore();
    point(c, (x, y), 5., BLUE);
}
