// SPDX-License-Identifier: Apache-2.0
use gtk::cairo::Context;
use std::f64::consts::TAU;
use sweepersim_gui_shared::channels::Row;
pub use sweepersim_gui_shared::scene_view::SceneView;
use sweepersim_gui_shared::{
    drawing::{self, Ink, Surface, P},
    Session,
};
fn line(c: &Context, a: P, b: P) {
    c.move_to(a.0, a.1);
    c.line_to(b.0, b.1);
}

struct Cairo<'a>(&'a Context, bool, bool);
const FONT: &str = "Adwaita Sans";

impl Cairo<'_> {
    fn face(&self, family: &str) {
        self.0.select_font_face(
            family,
            gtk::cairo::FontSlant::Normal,
            gtk::cairo::FontWeight::Normal,
        );
    }
    /// Starts a shape: nothing of the path before it, not even the point the
    /// last text ended at, joins this one.
    fn begin(&self, c: Ink) {
        self.0.new_path();
        let [r, g, b] = c.shown(self.1, self.2).map(|n| n as f64 / 255.);
        self.0.set_source_rgba(r, g, b, c.alpha())
    }
}
impl Surface for Cairo<'_> {
    fn line(&mut self, a: P, b: P, c: Ink, t: f64) {
        self.begin(c);
        self.0.set_line_width(t);
        line(self.0, a, b);
        let _ = self.0.stroke();
    }
    fn polyline(&mut self, points: &[P], c: Ink, t: f64) {
        self.begin(c);
        self.0.set_line_width(t);
        for &(x, y) in points {
            self.0.line_to(x, y)
        }
        let _ = self.0.stroke();
    }
    fn rect(&mut self, (x, y): P, w: f64, h: f64, c: Ink) {
        self.begin(c);
        self.0.rectangle(x, y, w, h);
        let _ = self.0.fill();
    }
    fn disc(&mut self, (x, y): P, r: f64, c: Ink) {
        self.begin(c);
        self.0.arc(x, y, r, 0., TAU);
        let _ = self.0.fill();
    }
    fn polygon(&mut self, v: &[P], c: Ink) {
        self.begin(c);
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
    fn figures(&mut self, at: P, s: &str, size: f64, c: Ink, align: f64) {
        self.face("monospace");
        self.text(at, s, size, c, align);
        self.face(FONT);
    }
    fn figures_width(&mut self, s: &str, size: f64) -> f64 {
        self.face("monospace");
        let width = self.width(s, size);
        self.face(FONT);
        width
    }
    fn text(&mut self, (x, y): P, s: &str, size: f64, c: Ink, align: f64) {
        self.begin(c);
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
    let style = adw::StyleManager::default();
    let painter = Cairo(c, style.is_dark(), style.is_high_contrast());
    painter.face(FONT);
    painter
}
pub fn scene(c: &Context, s: &Session, f: SceneView, w: f64, h: f64, mesh: bool) {
    drawing::scene(&mut painter(c), s, f, w, h, mesh)
}
pub fn compare(c: &Context, s: &Session, pane: usize, w: f64, h: f64) {
    drawing::compare(&mut painter(c), s, pane, w, h)
}
pub fn compare_legend(c: &Context, s: &Session, w: f64, h: f64) {
    drawing::compare_legend(&mut painter(c), s, w, h)
}
pub fn twin(c: &Context, s: &Session, w: f64, h: f64) {
    drawing::twin(&mut painter(c), s, w, h)
}
pub fn wiring(c: &Context, s: &Session, w: f64, h: f64, row: usize) {
    drawing::wiring(&mut painter(c), s, w, h, Row::at(row))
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
    chosen: Option<usize>,
) {
    drawing::logic(
        &mut painter(c),
        &s.lanes(review, span, mcu, linux),
        w,
        h,
        s.timeline_end(review),
        span,
        chosen,
    )
}
pub fn physics(c: &Context, s: &Session, w: f64, h: f64, tick: u64, span: u64) {
    let columns = drawing::physics_columns(w);
    drawing::physics(&mut painter(c), &s.physics(tick, span, columns), w, h)
}
pub fn lidar_scope(c: &Context, s: &Session, w: f64, h: f64, range: f64) {
    drawing::lidar_scope(&mut painter(c), s, w, h, range)
}
