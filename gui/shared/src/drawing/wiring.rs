// SPDX-License-Identifier: Apache-2.0
//! The microcontroller and what hangs on it, with the values on each line.
use super::{Ink, Ink::*, Surface};
use crate::{
    channels::{Row, Source},
    mcu_diagram::{nodes, Part},
    mcu_fit::{self, Fitted, Role, DRAWN},
    strings as s, Session,
};

pub fn wiring(p: &mut impl Surface, s: &Session, w: f64, h: f64, chosen: Row) {
    if w < 300. || h < 160. {
        return;
    }
    let (x, y) = (w * 0.5, h * 0.5);
    let mcu_fit::Columns { side, chip, gap } = mcu_fit::columns(w, 10.);
    let outer = x - chip / 2.;
    mcu(p, s, x, y, h, chip);
    let sources = chosen.sources();
    let bus = |of: &[Source]| sources.iter().any(|source| of.contains(source));
    let view = s.mcu_view();
    let all = nodes(&view, &s.hardware());
    let lefts = all.iter().filter(|node| node.part.left()).count();
    let rights = all.len() - lefts;
    for (i, node) in all.into_iter().enumerate() {
        let left = node.part.left();
        let (row, rows) = if left {
            (i, lefts)
        } else {
            (i - lefts, rights)
        };
        let dy = (h - 24.) / rows as f64;
        let yy = 12. + row as f64 * dy + dy * 0.5;
        let hh = mcu_fit::box_height(h, rows);
        let (a, b, z) = if left {
            (10., 10. + side, outer)
        } else {
            (w - side - 10., w - side - 10., w - outer)
        };
        let part = node.part;
        // Whether the part hangs on the chosen row.
        let active = match part {
            Part::Linux => bus(&[
                Source::LinkTx,
                Source::LinkRx,
                Source::LinuxTx,
                Source::LinuxRx,
                Source::Scanner,
            ]),
            Part::Console => bus(&[Source::ConsoleTx]),
            Part::Buttons => bus(&[Source::Keys]),
            Part::Lamp | Part::LeftMotor | Part::RightMotor => chosen.peripheral() == "timers",
            Part::Imu => bus(&[Source::Imu, Source::ImuDataReady]),
            Part::Encoders => bus(&[Source::LeftEncoder, Source::RightEncoder]),
            Part::Bumper => bus(&[Source::Bumper]),
        };
        let color = if part == Part::Bumper && s.live.bumper != 0 {
            Red
        } else if active {
            Blue
        } else {
            Muted
        };
        // The lamp's wiring is not confirmed on the robot.
        if part == Part::Lamp {
            for j in 0..10 {
                let x = b + (z - b) * j as f64 / 10.;
                p.line((x, yy), (x + (z - b) / 20., yy), color, 1.);
            }
        } else {
            p.line((b, yy), (z, yy), color, if active { 3.8 } else { 1.6 });
        }
        let measure = &mut |text: &str, size: f64, _: Role| p.width(text, size);
        let (link, value) =
            mcu_fit::wire(&node, &s::sensor_value_no_signal(), gap, &DRAWN, measure);
        let (title, subtitle) = mcu_fit::card(&node, side, hh, &DRAWN, measure);
        // The value stands on the wire and the line's kind above it.
        let mid = (b + z) * 0.5;
        let top = yy - 2. - value.height();
        written(p, (mid, top), &value, color, 0.5);
        if let Some(link) = link {
            written(p, (mid, top - link.height()), &link, color, 0.5);
        }
        p.card(
            a,
            yy - hh * 0.5,
            side,
            hh,
            if active { color } else { Edge },
            if active { Body } else { Card },
        );
        let below = subtitle.as_ref().map_or(0., Fitted::height);
        let top = yy - (title.height() + below) * 0.5;
        let ink = if active { color } else { Text };
        written(p, (a + 8., top), &title, ink, 0.);
        if let Some(subtitle) = subtitle {
            written(p, (a + 8., top + title.height()), &subtitle, Muted, 0.);
        }
    }
}

/// The lines of a fitted text, downwards from `at`.
fn written(p: &mut impl Surface, at: (f64, f64), text: &Fitted, ink: Ink, align: f64) {
    for (i, line) in text.lines.iter().enumerate() {
        let y = at.1 + text.line_height() * i as f64;
        p.text((at.0, y), line, text.size, ink, align);
    }
}

/// The microcontroller in the middle: what runs on it and where it stands.
fn mcu(p: &mut impl Surface, s: &Session, x: f64, y: f64, h: f64, chip: f64) {
    let outer = x - chip / 2.;
    p.card(outer, 10., chip, h - 20., Edge, Tile);
    let view = s.mcu_view();
    let values = view.chip_values().into_iter();
    let values = values.filter_map(|(name, value)| Some(format!("{name} {}", value?)));
    let mut texts = vec![
        (s.chip_names().0, Role::Chip, y - 65., Text),
        (view.chip_line(), Role::ChipLine, y - 38., Muted),
    ];
    for (i, line) in values.enumerate() {
        texts.push((line, Role::ChipValue, y - 12. + 18. * i as f64, Text));
    }
    texts.push((s.phase(), Role::Phase, y + 65., Green));
    // A text of two lines moves those below it down.
    let mut free = 0.;
    for (text, role, at, ink) in texts {
        let measure = &mut |text: &str, size: f64, _: Role| p.width(text, size);
        let fitted = mcu_fit::on_chip(&text, chip, role, &DRAWN, measure);
        let at = f64::max(at, free);
        written(p, (x, at), &fitted, ink, 0.5);
        free = at + fitted.height() + 3.;
    }
}
