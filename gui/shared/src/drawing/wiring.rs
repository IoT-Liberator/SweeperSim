// SPDX-License-Identifier: Apache-2.0
//! The microcontroller and what hangs on it, with the values on each line.
use super::{Ink::*, Surface};
use crate::{
    channels::{Row, Source},
    mcu_diagram::{nodes, Node, Part},
    strings as s, Session,
};

pub fn wiring(p: &mut impl Surface, s: &Session, w: f64, h: f64, chosen: Row) {
    if w < 300. || h < 160. {
        return;
    }
    let (x, y) = (w * 0.5, h * 0.5);
    let chip = (w * 0.29).clamp(106., 204.);
    let side = (w * 0.22).clamp(86., 155.);
    let gap = (w - chip) * 0.5 - side - 10.;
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
        let hh = (dy * 0.77).min(76.);
        let (a, b, z) = if left {
            (10., 10. + side, outer)
        } else {
            (w - side - 10., w - side - 10., w - outer)
        };
        let Node {
            part,
            title: name,
            subtitle: desc,
            link: kind,
            value,
            ..
        } = node;
        let value = value.unwrap_or_else(s::sensor_value_no_signal);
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
        if gap >= 62. {
            p.center((b + z) * 0.5, yy - 32., &kind, color);
            if value.chars().count() as f64 * 7. < gap {
                p.center((b + z) * 0.5, yy - 17., &value, color)
            }
        }
        p.card(
            a,
            yy - hh * 0.5,
            side,
            hh,
            if active { color } else { Edge },
            if active { Body } else { Card },
        );
        let room = side - 16.;
        p.fitted(
            a + 9.,
            yy - 15.,
            &name,
            room,
            if active { color } else { Text },
        );
        if hh >= 32. {
            // A shorter description where the box is narrow.
            let short = match part {
                Part::Buttons if side < 119. => "A · B · C".to_owned(),
                _ => desc,
            };
            p.fitted(a + 9., yy + 2., &short, room, Muted)
        }
    }
}

/// The microcontroller in the middle: what runs on it and where it stands.
fn mcu(p: &mut impl Surface, s: &Session, x: f64, y: f64, h: f64, chip: f64) {
    let outer = x - chip / 2.;
    p.card(outer, 10., chip, h - 20., Edge, Tile);
    let view = s.mcu_view();
    p.text(
        (x, y - 65.),
        &s.chip_names().0,
        if chip > 130. { 16. } else { 14. },
        Text,
        0.5,
    );
    p.center(x, y - 38., &view.chip_line(), Muted);
    for (i, (name, value)) in view.chip_values().into_iter().enumerate() {
        if let Some(value) = value {
            let line = format!("{name} {value}");
            p.center(x, y - 12. + 18. * i as f64, &line, Text)
        }
    }
    p.center(x, y + 65., &s.phase(), Green);
}
