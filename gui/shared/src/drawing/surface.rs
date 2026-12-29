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
    /// A value that changes under the eye: in digits of one width, for a
    /// surface whose text digits are not.
    fn figures(&mut self, a: P, s: &str, size: f64, c: Ink, align: f64) {
        self.text(a, s, size, c, align)
    }
    fn figures_width(&mut self, s: &str, size: f64) -> f64 {
        self.width(s, size)
    }
    /// Joined segments, one for each pair of neighbouring points.
    fn polyline(&mut self, points: &[P], c: Ink, t: f64) {
        for pair in points.windows(2) {
            self.line(pair[0], pair[1], c, t)
        }
    }
    /// One rounded polygon, so that a translucent fill is painted only once.
    fn plate(&mut self, at: P, w: f64, h: f64, c: Ink) {
        self.polygon(&rounded_outline(at, w, h), c)
    }
    /// A translucent card with a hairline edge, for panels over the scene.
    fn panel(&mut self, x: f64, y: f64, w: f64, h: f64, outline: Ink) {
        self.plate((x, y), w, h, Overlay);
        let mut edge = rounded_outline((x, y), w, h);
        edge.push(edge[0]);
        self.polyline(&edge, outline, 1.);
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

/// The corners of a rectangle, rounded, clockwise from the top right.
fn rounded_outline((x, y): P, w: f64, h: f64) -> Vec<P> {
    let r = (w.min(h) * 0.45).clamp(0., 8.);
    let corners = [
        (x + w - r, y + r, -0.25),
        (x + w - r, y + h - r, 0.),
        (x + r, y + h - r, 0.25),
        (x + r, y + r, 0.5),
    ];
    corners
        .iter()
        .flat_map(|&(cx, cy, from)| {
            (0..=5).map(move |i| {
                let a = TAU * (from + 0.05 * i as f64);
                (cx + r * a.cos(), cy + r * a.sin())
            })
        })
        .collect()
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

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct Lines(Vec<(P, P)>);
    impl Surface for Lines {
        fn line(&mut self, a: P, b: P, _: Ink, _: f64) {
            self.0.push((a, b));
        }
        fn rect(&mut self, _: P, _: f64, _: f64, _: Ink) {}
        fn disc(&mut self, _: P, _: f64, _: Ink) {}
        fn polygon(&mut self, _: &[P], _: Ink) {}
        fn text(&mut self, _: P, _: &str, _: f64, _: Ink, _: f64) {}
        fn width(&mut self, _: &str, _: f64) -> f64 {
            0.
        }
    }

    #[test]
    fn a_panels_edge_goes_round_its_corners() {
        let mut drawn = Lines::default();
        drawn.panel(10., 20., 200., 100., Edge);
        let edge = drawn.0;
        for (i, &(_, end)) in edge.iter().enumerate() {
            let (next, _) = edge[(i + 1) % edge.len()];
            assert!(
                (end.0 - next.0).hypot(end.1 - next.1) < 1e-9,
                "a gap at {end:?}"
            );
        }
    }
}
