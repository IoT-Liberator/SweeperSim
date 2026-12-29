// SPDX-License-Identifier: Apache-2.0
//! The robot from above with its sensors and what each reads.
use super::{Ink::*, Surface, P};
use crate::{
    column::{reading, State},
    geometry::{Callout, Drawn, Geometry, Part},
    strings as s, Session,
};
use std::f64::consts::{PI, TAU};
use sweepersim_engine::host::LiveRow;

/// A label is a name over at most two lines of its value.
const ROW: f64 = 42.;
const SIZE: f64 = 11.;
/// The room under the last row's top: its lines and the legend.
const FOOT: f64 = 62.;
/// The widest value that is usual: columns are sized for it, not for the
/// values of the moment, which would move the robot as they change.
const WIDEST: &str = "+888 mm/s -88.8 %";

/// The height the drawing needs for its labels.
pub fn twin_height(geometry: &Geometry) -> f64 {
    let callouts = geometry.callouts();
    (FOOT + ROW * rows(&callouts).saturating_sub(1) as f64).max(217.)
}
/// The rows of the fuller column.
fn rows(callouts: &[Callout]) -> usize {
    let left = callouts.iter().filter(|c| c.left).count();
    left.max(callouts.len() - left)
}
/// The top of each label, in the order of the callouts.
fn tops(callouts: &[Callout], h: f64) -> Vec<f64> {
    let lefts = callouts.iter().filter(|c| c.left).count();
    (0..callouts.len())
        .map(|i| {
            let (row, rows) = if i < lefts {
                (i, lefts)
            } else {
                (i - lefts, callouts.len() - lefts)
            };
            (h - FOOT) * row as f64 / rows.saturating_sub(1).max(1) as f64 + 1.
        })
        .collect()
}
pub fn twin(p: &mut impl Surface, s: &Session, w: f64, h: f64) {
    sensors(p, &s.geometry, s.live, w, h)
}
/// What hovering the label at `(x, y)` of a drawing of this size tells.
pub fn twin_hover(s: &Session, w: f64, h: f64, x: f64, y: f64) -> Option<String> {
    hover(&s.geometry, s.live, w, h, x, y)
}
fn hover(g: &Geometry, live: LiveRow, w: f64, h: f64, x: f64, y: f64) -> Option<String> {
    let callouts = g.callouts();
    let left = x < w / 2.;
    let (callout, _) = callouts
        .iter()
        .zip(tops(&callouts, h))
        .find(|(c, top)| c.left == left && (*top..*top + ROW).contains(&y))?;
    let value = reading(live, callout.part);
    Some(format!("{}\n{}", callout.name, value.detail))
}
/// Whether a line enters the box `(left, top, right, bottom)`.
fn crosses((a, b): (P, P), (x0, y0, x1, y1): (f64, f64, f64, f64)) -> bool {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let (mut from, mut to) = (0_f64, 1_f64);
    for (p, q) in [
        (-dx, a.0 - x0),
        (dx, x1 - a.0),
        (-dy, a.1 - y0),
        (dy, y1 - a.1),
    ] {
        if p == 0. {
            if q < 0. {
                return false;
            }
        } else if p < 0. {
            from = from.max(q / p);
        } else {
            to = to.min(q / p);
        }
    }
    from <= to
}
/// Between a value and the edge of the drawing.
const MARGIN: f64 = 6.;
/// The robot from above with its sensors, their values and FRONT.
fn sensors(p: &mut impl Surface, g: &Geometry, live: LiveRow, w: f64, h: f64) {
    if w < 250. || h < 150. {
        return;
    }
    let callouts = g.callouts();
    // Each column of labels is as wide as its longest name or usual value; the
    // robot sits between them.
    let widest = p.figures_width(WIDEST, SIZE);
    let mut column = |left: bool| {
        let names = callouts.iter().filter(|c| c.left == left);
        names.fold(widest + MARGIN, |width, c| {
            width.max(p.width(&c.name, 12.) + 4.)
        })
    };
    let (west, east) = (column(true), column(false));
    let (x, y) = ((west + w - east) * 0.5, h * 0.5);
    let r = ((w - west - east - 14.) * 0.45).min(h * 0.37).max(10.);
    let scale = r / g.radius;
    let at = |u: f64, v: f64| (x - v * scale, y - u * scale);
    let center = (x, y);
    p.disc((x, y + 2.), r + 1., Edge);
    p.disc(center, r, Card);
    p.disc(center, r - 3., Body);
    let front = (
        -PI / 2. - g.bumper_coverage / 2.,
        -PI / 2. + g.bumper_coverage / 2.,
    );
    p.arc(center, r - 2., front.0, front.1, Muted, 4., false);
    p.arc(center, r - 8., 0., TAU, Edge, 1., true);
    // The side that is hit: bit 0 the left switch, bit 1 the right one.
    if live.bumper != 0 {
        let middle = -PI / 2.;
        let from = if live.bumper & 1 != 0 {
            front.0
        } else {
            middle
        };
        let to = if live.bumper & 2 != 0 {
            front.1
        } else {
            middle
        };
        p.arc(center, r - 2., from, to, Red, 7., false)
    }
    for wheel in &g.wheels {
        let (a, b) = at(wheel.position[0], wheel.position[1]);
        let (half_w, half_l) = (wheel.width / 2. * scale, wheel.radius * scale);
        p.rounded((a - half_w, b - half_l), 2. * half_w, 2. * half_l, Dark);
        for i in -2..=2 {
            let y = b + i as f64 * half_l * 0.31;
            p.line((a - half_w * 0.53, y), (a + half_w * 0.53, y), Edge, 1.);
        }
    }
    if let Some((lidar, turret)) = g.lidar.as_ref().and_then(|l| Some((l, l.turret_radius?))) {
        let center = at(lidar.position[0], lidar.position[1]);
        for (ring, c) in [
            (1.345, Green),
            (1.29, Body),
            (1.06, Edge),
            (1., Card),
            (0.635, Dark),
        ] {
            p.disc(center, turret * scale * ring, c);
        }
    }
    for receiver in &g.dock_receivers {
        p.disc(at(receiver[0], receiver[1]), 2.6, Dark)
    }
    let mut lines = Vec::new();
    for (callout, yy) in callouts.iter().zip(tops(&callouts, h)) {
        let left = callout.left;
        let (tx, edge, align, room) = if left {
            (west, west + 4., 1., west - MARGIN)
        } else {
            (w - east, w - east - 4., 0., east - MARGIN)
        };
        let value = reading(live, callout.part);
        let q = at(callout.at.0, callout.at.1);
        let joint = (if left { x - r * 0.88 } else { x + r * 0.88 }, yy + 9.);
        for (a, b) in [((edge, yy + 9.), joint), (joint, q)] {
            p.line(a, b, Edge, 1.);
            lines.push((a, b));
        }
        let warn = value.state == State::Alert;
        if matches!(callout.part, Part::Cliff(_) | Part::Wall | Part::Proximity) {
            p.disc(q, 4., Muted);
            p.disc(q, 2.4, Body);
        }
        p.disc(q, 1.7, if warn { Red } else { Blue });
        let name = match &value.rate {
            Some(rate) => format!("{} {rate}", callout.name),
            None => callout.name.clone(),
        };
        p.text((tx, yy), &name, 12., Text, align);
        let ink = match value.state {
            State::Alert => Red,
            State::Normal => Blue,
            State::NoSignal | State::NotModelled => Muted,
        };
        for (i, line) in value.text.lines().enumerate() {
            let width = p.figures_width(line, SIZE);
            let size = SIZE * (room / width).clamp(0.7, 1.);
            p.figures((tx, yy + 15. + 13. * i as f64), line, size, ink, align);
        }
    }
    if live.bumper != 0 {
        p.center(x, y - r + 8., &s::robot_contact(), Red);
    }
    // FRONT stands above the body, higher if a line would run through it.
    let half = p.width(&s::robot_front(), 12.) / 2. + 4.;
    let mut top = y - r - 23.;
    let taken = |top: f64| {
        let word = (x - half, top - 1., x + half, top + 13.);
        lines.iter().any(|&line| crosses(line, word))
    };
    while top > 0. && taken(top) {
        top -= 2.;
    }
    p.center(x, top.max(0.), &s::robot_front(), Muted);
    p.center(
        x,
        h - 19.,
        &format!("— {}     ··· {}", s::robot_top(), s::robot_underneath()),
        Muted,
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drawing::Ink;
    #[derive(Default)]
    struct Recorded {
        lines: Vec<(P, P)>,
        front: P,
    }
    impl Surface for Recorded {
        fn line(&mut self, a: P, b: P, _: Ink, _: f64) {
            self.lines.push((a, b));
        }
        fn rect(&mut self, _: P, _: f64, _: f64, _: Ink) {}
        fn disc(&mut self, _: P, _: f64, _: Ink) {}
        fn polygon(&mut self, _: &[P], _: Ink) {}
        fn text(&mut self, at: P, text: &str, _: f64, _: Ink, _: f64) {
            if text == s::robot_front() {
                self.front = at;
            }
        }
        fn width(&mut self, text: &str, size: f64) -> f64 {
            text.chars().count() as f64 * size * 0.55
        }
    }

    #[test]
    fn no_line_runs_through_the_word_front() {
        for robot in crate::robot_model::ROBOTS {
            let geometry = crate::geometry::read(robot.name).unwrap();
            let mut drawn = Recorded::default();
            let height = twin_height(&geometry);
            sensors(&mut drawn, &geometry, LiveRow::default(), 420., height);
            let (x, y) = drawn.front;
            for &(a, b) in &drawn.lines {
                for i in 0..=400 {
                    let t = f64::from(i) / 400.;
                    let (u, v) = (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
                    let inside = (u - x).abs() < 20. && (y..y + 12.).contains(&v);
                    assert!(
                        !inside,
                        "{}: a line crosses FRONT at {u:.0},{v:.0}",
                        robot.name
                    );
                }
            }
        }
    }
    #[test]
    fn the_drawing_is_tall_enough_for_its_labels() {
        for robot in crate::robot_model::ROBOTS {
            let geometry = crate::geometry::read(robot.name).unwrap();
            let callouts = geometry.callouts();
            let height = twin_height(&geometry);
            for left in [true, false] {
                let tops: Vec<_> = tops(&callouts, height)
                    .into_iter()
                    .zip(&callouts)
                    .filter(|(_, c)| c.left == left)
                    .map(|(top, _)| top)
                    .collect();
                for pair in tops.windows(2) {
                    assert!(pair[1] - pair[0] >= ROW - 1e-9, "{}", robot.name);
                }
            }
        }
    }

    #[test]
    fn only_the_side_that_is_hit_is_red() {
        #[derive(Default)]
        struct Reds(Vec<P>);
        impl Surface for Reds {
            fn line(&mut self, a: P, b: P, c: Ink, _: f64) {
                if matches!(c, Ink::Red) {
                    self.0.extend([a, b]);
                }
            }
            fn rect(&mut self, _: P, _: f64, _: f64, _: Ink) {}
            fn disc(&mut self, _: P, _: f64, _: Ink) {}
            fn polygon(&mut self, _: &[P], _: Ink) {}
            fn text(&mut self, _: P, _: &str, _: f64, _: Ink, _: f64) {}
            fn width(&mut self, _: &str, _: f64) -> f64 {
                100.
            }
        }
        let geometry = crate::geometry::read(crate::robot_model::ROBOTS[0].name).unwrap();
        let height = twin_height(&geometry);
        // Bit 0 is the left switch, bit 1 the right one.
        for (bumper, left, right) in [(1, true, false), (2, false, true), (3, true, true)] {
            let live = LiveRow {
                sequence: 1,
                bumper,
                ..LiveRow::default()
            };
            let mut drawn = Reds::default();
            sensors(&mut drawn, &geometry, live, 400., height);
            let xs = drawn.0.iter().map(|p| p.0);
            let (low, high) = (
                xs.clone().fold(f64::MAX, f64::min),
                xs.fold(f64::MIN, f64::max),
            );
            // The columns are alike, so the robot is in the middle.
            assert_eq!((low < 199., high > 201.), (left, right), "{bumper}");
        }
    }

    #[test]
    fn hovering_a_label_tells_its_long_form() {
        let geometry = crate::geometry::read(crate::robot_model::ROBOTS[0].name).unwrap();
        let live = LiveRow {
            sequence: 1,
            ..LiveRow::default()
        };
        let height = twin_height(&geometry);
        let told = hover(&geometry, live, 430., height, 10., 5.).unwrap();
        assert!(told.starts_with("Cliff front-left\n"), "{told}");
        assert_eq!(hover(&geometry, live, 430., height, 10., height - 1.), None);
    }
}
