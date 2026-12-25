// SPDX-License-Identifier: Apache-2.0
//! The robot from above with its sensors and what each reads.
use super::{Ink::*, Surface, P};
use crate::{
    geometry::{Drawn, Geometry, Part},
    readouts::reading,
    strings as s, Session,
};
use std::f64::consts::{PI, TAU};
use sweepersim_engine::host::LiveRow;

/// The height the drawing needs for its labels.
pub fn twin_height(geometry: &Geometry) -> f64 {
    let callouts = geometry.callouts();
    let left = callouts.iter().filter(|c| c.left).count();
    let rows = left.max(callouts.len() - left);
    (34. + 36. * rows.saturating_sub(1) as f64).max(217.)
}
pub fn twin(p: &mut impl Surface, s: &Session, w: f64, h: f64) {
    sensors(p, &s.geometry, s.live, w, h)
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
/// The robot from above with its sensors, their values and FRONT.
fn sensors(p: &mut impl Surface, g: &Geometry, live: LiveRow, w: f64, h: f64) {
    if w < 250. || h < 150. {
        return;
    }
    let callouts = g.callouts();
    // Each column of labels is as wide as its longest name; the robot sits between them.
    let mut column = |left: bool| {
        let names = callouts.iter().filter(|c| c.left == left);
        names.fold(105_f64, |width, c| width.max(p.width(&c.name, 12.) + 4.))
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
    if live.bumper != 0 {
        p.arc(center, r - 2., front.0, front.1, Red, 7., false)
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
    let lefts = callouts.iter().filter(|c| c.left).count();
    let mut lines = Vec::new();
    for (i, callout) in callouts.iter().enumerate() {
        let left = callout.left;
        let (row, rows) = if left {
            (i, lefts)
        } else {
            (i - lefts, callouts.len() - lefts)
        };
        let yy = (h - 34.) * row as f64 / rows.saturating_sub(1).max(1) as f64 + 1.;
        let (tx, edge, align) = if left {
            (west, west + 4., 1.)
        } else {
            (w - east, w - east - 4., 0.)
        };
        let value = reading(live, callout.part);
        let q = at(callout.at.0, callout.at.1);
        let joint = (if left { x - r * 0.88 } else { x + r * 0.88 }, yy + 9.);
        for (a, b) in [((edge, yy + 9.), joint), (joint, q)] {
            p.line(a, b, Edge, 1.);
            lines.push((a, b));
        }
        let warn = value == s::sensor_value_drop() || value == s::sensor_value_contact();
        if matches!(callout.part, Part::Cliff(_) | Part::Wall | Part::Proximity) {
            p.disc(q, 4., Muted);
            p.disc(q, 2.4, Body);
        }
        p.disc(q, 1.7, if warn { Red } else { Blue });
        p.text((tx, yy), &callout.name, 12., Text, align);
        p.text(
            (tx, yy + 15.),
            &value,
            12.,
            if warn {
                Red
            } else if value == s::sensor_value_no_signal()
                || value == s::sensor_value_not_modelled()
            {
                Muted
            } else {
                Blue
            },
            align,
        );
    }
    // FRONT stands above the body, higher if a line would run through it.
    let half = p.width(&s::robot_front(), 12.) / 2. + 3.;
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
            let left = callouts.iter().filter(|c| c.left).count();
            let rows = left.max(callouts.len() - left) as f64;
            let step = (twin_height(&geometry) - 34.) / (rows - 1.);
            assert!(
                step >= 36.,
                "{}: {rows} rows {step:.1} px apart",
                robot.name
            );
        }
    }
}
