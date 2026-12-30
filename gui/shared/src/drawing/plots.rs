// SPDX-License-Identifier: Apache-2.0
//! Values over time and the scanner's rays: the logic analyzer and the LiDAR
//! scope.
use super::{Ink::*, Surface};
use crate::{strings as s, timeline::Lane, Session};
use std::f64::consts::TAU;

pub fn logic(
    p: &mut impl Surface,
    lanes: &[Lane],
    w: f64,
    h: f64,
    end: f64,
    span: f64,
    chosen: Option<usize>,
) {
    if w < 170. || h < 50. {
        return;
    }
    let x = 132.;
    let len = w - x - 8.;
    let step = lane_step(lanes, h);
    let time = |frac: f64| format!("{:.1} ms", 1000. * ((end - span).max(0.) + frac * span));
    // A time at every quarter, every half or only the ends, else the last one
    // alone: the end ones lie inside the axis, so their neighbour needs room
    // for one and a half.
    let widest = p.width(&time(1.), 12.);
    let apart = |every: u32| {
        let needed = if every == 4 { 2. } else { 1.5 };
        len * f64::from(every) / 4. >= needed * widest + 8.
    };
    let usual = if len > 340. { 1 } else { 2 };
    let every = [usual, 2 * usual, 4]
        .into_iter()
        .find(|&every| every <= 4 && apart(every));
    for i in 0..=4_u32 {
        let frac = f64::from(i) / 4.;
        let a = x + len * frac;
        p.line((a, 17.), (a, h), Grid, 1.);
        if every.map_or(i == 4, |every| i % every == 0) {
            p.text(
                (a, 0.),
                &time(frac),
                12.,
                Muted,
                if i == 0 {
                    0.
                } else if i == 4 {
                    1.
                } else {
                    0.5
                },
            )
        }
    }
    let mut y = 18.;
    // Spans that were not recorded, the same in every lane: shade them under
    // the names and say so, so that they do not read as silence.
    for &(a, b) in lanes.first().map_or(&[][..], |lane| &lane.gaps) {
        let (left, right) = (x + len * a, x + len * b);
        p.rect((left, 17.), (right - left).max(1.), h - 17., Body);
        p.line((left, 17.), (left, h), Muted, 1.);
        p.line((right, 17.), (right, h), Muted, 1.);
        if right - left > 80. {
            p.center(
                (left + right) / 2.,
                h - 16.,
                &s::analyzer_not_recorded(),
                Text,
            )
        }
    }
    for linux in [true, false] {
        let mut rows = lanes.iter().filter(|l| l.linux == linux).peekable();
        if rows.peek().is_none() {
            continue;
        }
        p.rect((0., y), w, step, Tile);
        let (processor, ink) = if linux {
            (s::term_linux_cpu(), Gold)
        } else {
            (s::term_mcu(), Blue)
        };
        p.label(8., y, &processor, ink);
        y += step;
        for (i, lane) in rows.enumerate() {
            let color = [Blue, Gold, Green, Red, Muted][i % 5];
            if chosen == Some(lane.channel) {
                p.rect((0., y), x - 2., step, Body);
            }
            p.rect((7., y + 2.), 3., step - 4., color);
            p.fitted(14., y, &lane.name, x - 48., Text);
            if let Some(value) = lane.value {
                // A line is high or low, a byte is two digits.
                let shown = if lane.level {
                    value.to_string()
                } else {
                    format!("{value:02X}")
                };
                p.text((x - 5., y), &shown, 12., Muted, 1.)
            }
            let b = y + step - 2.;
            p.line((x, b), (w - 8., b), Edge, 0.8);
            let mut prev = w;
            for &(m, value) in &lane.markers {
                let a = x + len * m;
                if prev - a < 1. {
                    continue;
                }
                if !lane.level {
                    let width = (prev - a).min(30.);
                    p.rect((a, y + 1.), width, step - 2., Body);
                    p.rect((a, y + 1.), 1.8, step - 2., color);
                    if width > 21. {
                        p.label(a + 3., y, &format!("{value:02X}"), Text)
                    }
                    prev = a;
                    continue;
                }
                if lane.input && value != 0 {
                    p.line((a, 18.), (a, h), color, 0.8);
                    if crate::channels::data().channels[lane.channel].source
                        == crate::channels::Source::Keys
                        && prev - a > 17.
                    {
                        p.label(
                            a + 4.,
                            y,
                            match value {
                                1 => "A",
                                2 => "B",
                                4 => "C",
                                _ => "•",
                            },
                            color,
                        );
                    }
                }
                let e = (a + 4.).min(prev);
                p.line((a, b), (a, y + 4.), color, 1.3);
                p.line((a, y + 4.), (e, y + 4.), color, 1.3);
                p.line((e, y + 4.), (e, b), color, 1.3);
                prev = a;
            }
            y += step;
        }
    }
    if lanes.is_empty() {
        p.center(w / 2., h * 0.5, &s::analyzer_no_channels(), Muted)
    }
}

/// The height of a row of the analyzer's drawing.
fn lane_step(lanes: &[Lane], h: f64) -> f64 {
    ((h - 18.) / (lanes.len() + 2) as f64).clamp(13., 20.)
}

/// The height the drawing needs to show every lane.
pub fn logic_height(lanes: usize) -> f64 {
    18. + 13. * (lanes + 2) as f64
}

/// The channel of the lane under `y`, for a drawing `h` high.
pub fn lane_at(lanes: &[Lane], h: f64, y: f64) -> Option<usize> {
    let step = lane_step(lanes, h);
    let mut top = 18.;
    for linux in [true, false] {
        let mut rows = lanes.iter().filter(|l| l.linux == linux).peekable();
        if rows.peek().is_none() {
            continue;
        }
        top += step;
        for lane in rows {
            if (top..top + step).contains(&y) {
                return Some(lane.channel);
            }
            top += step;
        }
    }
    None
}

/// The scanner's current rays around the robot, which faces up, to `range`
/// metres from the centre.
pub fn lidar_scope(p: &mut impl Surface, s: &Session, w: f64, h: f64, range: f64) {
    let size = (w.min(h) * 0.46).max(1.);
    let scale = size / range;
    let (x, y) = (w * 0.5, h * 0.5);
    for n in 1..=4 {
        let r = size * n as f64 / 4.;
        p.arc((x, y), r, 0., TAU, Grid, 1., false);
        p.label(x + 3., y - r - 14., &format!("{:.2} m", r / scale), Muted);
    }
    for i in 0..12 {
        let (sn, cs) = (i as f64 * TAU / 12.).sin_cos();
        p.line((x, y), (x + cs * size, y + sn * size), Grid, 1.);
    }
    let (sn, cs) = s.live.pose[2].sin_cos();
    for ray in s.active_rays() {
        let ([a, b, _], [u, v, _], d) = (ray.from, ray.to, ray.metres);
        if d <= 0. {
            continue;
        }
        let (dx, dy) = (
            scale * (sn * (u - a) - cs * (v - b)),
            -scale * (cs * (u - a) + sn * (v - b)),
        );
        // A ray beyond the range stops at the outer circle, without its echo.
        let k = (size / dx.hypot(dy)).min(1.);
        p.line((x, y), (x + dx * k, y + dy * k), Ray, 0.55);
        if k == 1. {
            p.disc((x + dx, y + dy), 1.8, Gold);
        }
    }
    p.disc((x, y), 5., Blue);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drawing::{Ink, P};
    #[test]
    fn the_analyzers_times_stay_apart_after_a_long_run() {
        /// The left and right end of every time above the lanes.
        struct Times(Vec<(f64, f64)>);
        impl Surface for Times {
            fn line(&mut self, _: P, _: P, _: Ink, _: f64) {}
            fn rect(&mut self, _: P, _: f64, _: f64, _: Ink) {}
            fn disc(&mut self, _: P, _: f64, _: Ink) {}
            fn polygon(&mut self, _: &[P], _: Ink) {}
            fn text(&mut self, (x, y): P, text: &str, size: f64, _: Ink, align: f64) {
                if y == 0. {
                    let width = self.width(text, size);
                    self.0.push((x - width * align, x + width * (1. - align)));
                }
            }
            fn width(&mut self, text: &str, size: f64) -> f64 {
                text.chars().count() as f64 * size * 0.6
            }
        }
        for seconds in [0.5, 1087.71, 86_400.] {
            for w in 170..1400 {
                let mut drawn = Times(Vec::new());
                logic(&mut drawn, &[], f64::from(w), 200., seconds, 0.02, None);
                assert!(!drawn.0.is_empty(), "no time at {w} px");
                for pair in drawn.0.windows(2) {
                    assert!(
                        pair[0].1 < pair[1].0,
                        "{seconds} s at {w} px: {:?}",
                        drawn.0
                    );
                }
            }
        }
    }
}
