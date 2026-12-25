// SPDX-License-Identifier: Apache-2.0
//! What a drawing is made on: the few shapes an app paints, and those built
//! from them.
use super::Ink::{self, *};
use std::f64::consts::TAU;

pub type P = (f64, f64);

pub trait Surface {
    fn line(&mut self, a: P, b: P, c: Ink, t: f64);
    fn rect(&mut self, a: P, w: f64, h: f64, c: Ink);
    fn disc(&mut self, a: P, r: f64, c: Ink);
    fn polygon(&mut self, v: &[P], c: Ink);
    fn text(&mut self, a: P, s: &str, size: f64, c: Ink, align: f64);
    /// Advance width of a line of text, to size the plate behind it.
    fn width(&mut self, s: &str, size: f64) -> f64;
    /// Joined segments, one for each pair of neighbouring points.
    fn polyline(&mut self, points: &[P], c: Ink, t: f64) {
        for pair in points.windows(2) {
            self.line(pair[0], pair[1], c, t)
        }
    }
    /// One rounded polygon, so that a translucent fill is painted only once.
    fn plate(&mut self, (x, y): P, w: f64, h: f64, c: Ink) {
        let r = (w.min(h) * 0.45).clamp(0., 8.);
        let corners = [
            (x + w - r, y + r, -0.25),
            (x + w - r, y + h - r, 0.),
            (x + r, y + h - r, 0.25),
            (x + r, y + r, 0.5),
        ];
        let outline: Vec<P> = corners
            .iter()
            .flat_map(|&(cx, cy, from)| {
                (0..=5).map(move |i| {
                    let a = TAU * (from + 0.05 * i as f64);
                    (cx + r * a.cos(), cy + r * a.sin())
                })
            })
            .collect();
        self.polygon(&outline, c)
    }
    /// A translucent card with a hairline edge, for panels over the scene.
    fn panel(&mut self, x: f64, y: f64, w: f64, h: f64, outline: Ink) {
        self.plate((x, y), w, h, Overlay);
        let r = 8_f64.min(w.min(h) * 0.45);
        self.line((x + r, y), (x + w - r, y), outline, 1.);
        self.line((x + r, y + h), (x + w - r, y + h), outline, 1.);
        self.line((x, y + r), (x, y + h - r), outline, 1.);
        self.line((x + w, y + r), (x + w, y + h - r), outline, 1.);
    }
    fn label(&mut self, x: f64, y: f64, s: &str, c: Ink) {
        self.text((x, y), s, 12., c, 0.)
    }
    fn center(&mut self, x: f64, y: f64, s: &str, c: Ink) {
        self.text((x, y), s, 12., c, 0.5)
    }
    /// `text` from `x`, smaller where it would not fit in `room`.
    fn fitted(&mut self, x: f64, y: f64, text: &str, room: f64, c: Ink) {
        let width = self.width(text, 12.);
        let size = 12. * (room / width).clamp(0.7, 1.);
        self.text((x, y), text, size, c, 0.);
    }
    /// `text` centred on `x`, in as many lines as `room` asks for.
    fn paragraph(&mut self, x: f64, y: f64, room: f64, text: &str, c: Ink) {
        let mut line = String::new();
        let mut y = y;
        for word in text.split_whitespace() {
            let longer = if line.is_empty() {
                word.to_owned()
            } else {
                format!("{line} {word}")
            };
            if !line.is_empty() && self.width(&longer, 12.) > room {
                self.center(x, y, &line, c);
                y += 16.;
                line = word.to_owned();
            } else {
                line = longer;
            }
        }
        self.center(x, y, &line, c);
    }
    fn rounded(&mut self, at: P, w: f64, h: f64, c: Ink) {
        self.rounded_by(at, w, h, (w.min(h) * 0.45).clamp(0., 8.), c)
    }
    fn rounded_by(&mut self, (x, y): P, w: f64, h: f64, r: f64, c: Ink) {
        self.rect((x + r, y), w - 2. * r, h, c);
        self.rect((x, y + r), w, h - 2. * r, c);
        for x in [x + r, x + w - r] {
            for y in [y + r, y + h - r] {
                self.disc((x, y), r, c)
            }
        }
    }
    fn card(&mut self, x: f64, y: f64, w: f64, h: f64, outline: Ink, body: Ink) {
        // The inner corners share the outer ones' centres, or the body would
        // cut through the outline there.
        let r = (w.min(h) * 0.45).clamp(1., 8.);
        self.rounded_by((x, y), w, h, r, outline);
        self.rounded_by((x + 1., y + 1.), w - 2., h - 2., r - 1., body)
    }
    fn arc(&mut self, (x, y): P, r: f64, start: f64, end: f64, c: Ink, t: f64, dashed: bool) {
        let p = |i: f64| {
            let a = start + (end - start) * i / 72.;
            (x + r * a.cos(), y + r * a.sin())
        };
        for i in 0..72 {
            if !dashed || i % 2 == 0 {
                self.line(p(i as f64), p(i as f64 + 1.), c, t)
            }
        }
    }
}

/// Fill the runs of equal cells of a grid, in the ink `col` gives each value.
pub(super) fn cells(
    p: &mut impl Surface,
    grid: &[u8],
    width: usize,
    at: impl Fn(f64, f64) -> P,
    col: impl Fn(u8) -> Option<Ink>,
) {
    if width == 0 {
        return;
    }
    for (j, row) in grid.chunks(width).enumerate() {
        let mut i = 0;
        while i < row.len() {
            let v = row[i];
            let a = i;
            while i < row.len() && row[i] == v {
                i += 1
            }
            if let Some(ink) = col(v) {
                p.polygon(
                    &[(a, j), (i, j), (i, j + 1), (a, j + 1)].map(|(x, y)| at(x as f64, y as f64)),
                    ink,
                )
            }
        }
    }
}
