// SPDX-License-Identifier: Apache-2.0
//! The Physics screen: a lane for each quantity, its name and scale on the
//! left, its lines in the middle and the values at the cursor on the right.
use super::{Ink, Ink::*, Surface, P};
use crate::{physics::Physics, strings as s, HZ};

const NAMES: f64 = 172.;
const READINGS: f64 = 140.;
const HEADER: f64 = 18.;
const AXIS: f64 = 16.;
/// A lane is no lower than this: an app scrolls below it.
const LANE: f64 = 22.;
/// The first line of a lane, then the second.
const LINES: [Ink; 2] = [Blue, Gold];

/// The height below which the lanes no longer fit.
pub fn physics_height() -> f64 {
    HEADER + AXIS + LANE * crate::physics::lane_count() as f64
}

/// The pixel columns of the plots in a drawing `w` wide.
pub fn physics_columns(w: f64) -> usize {
    (w - NAMES - READINGS).max(2.) as usize
}

/// A value at the cursor, or what stands for it where there is none.
fn reading(value: Option<f64>, digital: bool) -> String {
    let Some(value) = value else {
        return s::sensor_value_no_signal();
    };
    if digital {
        return if value == 0. {
            s::physics_no()
        } else {
            s::physics_yes()
        };
    }
    let text = format!("{value:.3}");
    let text = if text.len() > 8 {
        format!("{value:.0}")
    } else {
        text
    };
    match text.strip_prefix('-') {
        Some(rest) if rest.bytes().all(|c| c == b'0' || c == b'.') => rest.to_owned(),
        _ => text,
    }
}

/// A round scale in as few digits as it has.
fn short(scale: f64) -> String {
    let text = format!("{scale:.3}");
    text.trim_end_matches('0').trim_end_matches('.').to_owned()
}

/// The time axis under the lanes: how long before the cursor.
fn time_axis(p: &mut impl Surface, span: u64, x: f64, len: f64, y: f64) {
    let seconds = span as f64 / HZ;
    let (length, unit) = if seconds < 1. {
        (seconds * 1000., "ms")
    } else {
        (seconds, "s")
    };
    let places = if length < 10. { 2 } else { 1 };
    for i in 0..=4 {
        let at = f64::from(i) / 4.;
        let label = if i == 4 {
            format!("0 {unit}")
        } else {
            format!("−{:.places$} {unit}", length * (1. - at))
        };
        p.text((x + len * at, y + 2.), &label, 11., Muted, at);
    }
}

pub fn physics(p: &mut impl Surface, plot: &Physics, w: f64, h: f64) {
    let x = NAMES;
    let len = (w - NAMES - READINGS).max(1.);
    let count = plot.lanes.len().max(1) as f64;
    let row = ((h - HEADER - AXIS) / count).max(LANE);
    let bottom = HEADER + row * count;

    // The physics' rate, what was lost and what the signs mean; over the
    // readings, as one heading for both columns, that they are the cursor's.
    let mut left = 8.;
    let engine = s::physics_rapier();
    p.text((left, 2.), &engine, 11., Muted, 0.);
    left += p.width(&engine, 11.) + 12.;
    for loss in &plot.losses {
        p.text((left, 2.), loss, 11., Red, 0.);
        left += p.width(loss, 11.) + 12.;
    }
    let cursor = s::physics_at_cursor();
    p.text((w - READINGS / 2., 2.), &cursor, 11., Muted, 0.5);
    let legend = s::physics_legend();
    if left + p.width(&legend, 11.) + 12. < w - READINGS {
        p.text((left, 2.), &legend, 11., Muted, 0.);
    }

    if let Some(message) = &plot.message {
        p.center(w / 2., h / 2., message, Muted);
        return;
    }
    time_axis(p, plot.span, x, len, bottom);
    for i in 0..=4 {
        let at = x + len * f64::from(i) / 4.;
        p.line((at, HEADER), (at, bottom), Grid, 1.);
    }
    // The cursor is where the window ends.
    p.line((x + len, HEADER), (x + len, bottom), Edge, 1.5);
    for (i, lane) in plot.lanes.iter().enumerate() {
        let top = HEADER + row * i as f64;
        let middle = top + row / 2.;
        let text_top = middle - 8.;
        p.line((0., top + row), (w, top + row), Grid, 1.);

        // The title, with each line's name in its colour.
        let mut at = 8.;
        let title = lane.title.iter().map(|t| (t.as_str(), Text));
        let names = lane
            .names
            .iter()
            .zip(LINES)
            .filter_map(|(n, ink)| n.as_deref().map(|n| (n, ink)));
        let unit = (!lane.unit.is_empty()).then_some((lane.unit, Muted));
        for (word, ink) in title.chain(names).chain(unit) {
            p.label(at, text_top, word, ink);
            at += p.width(word, 12.) + 5.;
        }
        if !lane.digital {
            let scale = format!("±{}", short(lane.scale));
            p.text((x - 6., text_top + 1.), &scale, 11., Muted, 1.);
            p.line((x, middle), (x + len, middle), Grid, 1.);
        }

        for (k, (trace, ink)) in lane.traces.iter().zip(LINES).enumerate() {
            let y = |v: f64| {
                if lane.digital {
                    // Each side a little apart, so that both show when alike.
                    middle - (2. * v - 1.) * row * 0.3 + if k == 0 { -2. } else { 2. }
                } else {
                    middle - v / lane.scale * row * 0.4
                }
            };
            for segment in &trace.segments {
                let points: Vec<P> = segment.iter().map(|&[t, v]| (x + len * t, y(v))).collect();
                p.polyline(&points, ink, 1.4);
            }
            // Right-aligned at a place of its own, so that it does not move.
            let right = w - 8. - if k == 0 { READINGS / 2. } else { 0. };
            let text = reading(trace.reading, lane.digital);
            let ink = if trace.reading.is_some() { ink } else { Muted };
            p.text((right, text_top), &text, 12., ink, 1.);
        }
    }
}

#[cfg(test)]
mod tests;
