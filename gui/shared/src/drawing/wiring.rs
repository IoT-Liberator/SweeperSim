// SPDX-License-Identifier: Apache-2.0
//! The microcontroller and what hangs on it, with the values on each line.
use super::{Ink::*, Surface};
use crate::{
    channels::{Row, Source},
    strings as s, units, Session,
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
    let all = nodes(s, chosen);
    let lefts = all.iter().filter(|node| node.side == Side::Left).count();
    let rights = all.len() - lefts;
    for (i, node) in all.into_iter().enumerate() {
        let left = node.side == Side::Left;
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
            name,
            desc,
            kind,
            value,
            active,
            ..
        } = node;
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
                Part::Lamp if side < 127. => match s.board.get("lamp_timer") {
                    Some(timer) => format!("{timer} · ?"),
                    None => desc,
                },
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
    let (name, core) = (s.chip_names().0, s.core_name());
    p.text(
        (x, y - 65.),
        &name,
        if chip > 130. { 16. } else { 14. },
        Text,
        0.5,
    );
    p.center(
        x,
        y - 38.,
        if s.config.board() || s.config.bench() {
            core
        } else {
            s::settings_native_library()
        }
        .as_str(),
        Muted,
    );
    if let Some(clock) = s.board.get("clock") {
        p.center(x, y - 19., &format!("{clock} MHz"), Muted);
    }
    for (i, key) in ["PC", "SP"].iter().enumerate() {
        let v = s.register(["pc", "sp"][i]);
        if v != "—" {
            p.center(x, y + 7. + 17. * i as f64, &format!("{key} {v}"), Text)
        }
    }
    p.center(
        x,
        y + 43.,
        &format!("{} {}", s::mcu_tick(), s.ticks()),
        Text,
    );
    p.center(x, y + 65., &s.phase(), Green);
}

#[derive(Clone, Copy, PartialEq)]
enum Side {
    Left,
    Right,
}

#[derive(Clone, Copy, PartialEq)]
enum Part {
    Linux,
    Console,
    Buttons,
    Lamp,
    Imu,
    Motor,
    Encoders,
    Bumper,
}

/// A part on a line of the microcontroller: its name, what it is, the kind of
/// line, the value on it, and whether it hangs on the chosen bus. Ports, buses
/// and timers are written only where the board names them.
struct Node {
    part: Part,
    side: Side,
    name: String,
    desc: String,
    kind: String,
    value: String,
    active: bool,
}

fn nodes(s: &Session, chosen: Row) -> Vec<Node> {
    let sources = chosen.sources();
    let bus = |of: &[Source]| sources.iter().any(|source| of.contains(source));
    let timers = chosen.peripheral() == "timers";
    let duty = |v: f64| format!("{} %", units::percent(v));
    let named = |key: &str| s.board.get(key);
    let fill = |template: &str| s.board.fill(template).unwrap_or_default();
    let wheel = &s.geometry.wheels[0];
    let mut encoders = format!("{:.0} ppr", wheel.ticks_per_rev);
    if let Some(hz) = wheel.sample_hz {
        encoders += &format!(" · {hz:.0} Hz");
    }
    let travel = format!("{} mm", (s.geometry.bumper_trigger * 1e4).round() / 10.);
    let bumper = match named("gpio") {
        Some(gpio) => format!("{gpio} · {travel}"),
        None => travel,
    };
    let events = |source| s.transferred(source).to_string();
    let node = |part, side, name: String, desc: String, kind: String, value: String, active| Node {
        part,
        side,
        name,
        desc,
        kind,
        value,
        active,
    };
    let (left, right) = (Side::Left, Side::Right);
    let mut all = vec![
        node(
            Part::Linux,
            left,
            s.chip_names().1,
            named("linux_port").map_or_else(s::term_linux_cpu, s::mcu_node_linux_cpu),
            fill("{link}"),
            format!(
                "{} / {}",
                s.transferred(Source::LinkTx),
                s.transferred(Source::LinkRx)
            ),
            bus(&[
                Source::LinkTx,
                Source::LinkRx,
                Source::LinuxTx,
                Source::LinuxRx,
                Source::Scanner,
            ]),
        ),
        node(
            Part::Console,
            left,
            named("console").map_or_else(s::panel_mcu_console, s::mcu_node_console),
            s::mcu_node_readonly(),
            fill("{console}"),
            events(Source::ConsoleTx),
            bus(&[Source::ConsoleTx]),
        ),
        node(
            Part::Buttons,
            left,
            s::mcu_node_buttons(),
            format!(
                "{} · {} · {}",
                s::keys_start(),
                s::keys_dock(),
                s::keys_spot()
            ),
            fill("{gpio}"),
            events(Source::Keys),
            bus(&[Source::Keys]),
        ),
    ];
    // Only a board that is described says that there is a lamp.
    if let Some(lamp) = named("lamp_timer") {
        all.push(node(
            Part::Lamp,
            left,
            "LED".to_owned(),
            format!("{lamp} · {}", s::mcu_unconfirmed()),
            "PWM".to_owned(),
            s.lamp()
                .map_or_else(s::sensor_value_no_signal, |pct| format!("{pct:.1} %")),
            timers,
        ));
    }
    let motor = |name: String, key: &str, of: usize| {
        let timer = named(key).map(|timer| format!("{timer} · PWM"));
        node(
            Part::Motor,
            right,
            name,
            timer.clone().unwrap_or_default(),
            timer.map_or_else(String::new, |_| "PWM".to_owned()),
            duty(s.live.duty[of]),
            timers,
        )
    };
    all.extend([
        node(
            Part::Imu,
            right,
            s.board.imu_title(),
            fill("{imu} · DRDY"),
            fill("{imu}"),
            events(Source::Imu),
            bus(&[Source::Imu, Source::ImuDataReady]),
        ),
        motor(s::mcu_node_left_motor(), "left_motor", 0),
        motor(s::mcu_node_right_motor(), "right_motor", 1),
        node(
            Part::Encoders,
            right,
            s::mcu_node_encoders(),
            encoders,
            fill("{exti}"),
            format!("{} / {}", s.live.pulses[0], s.live.pulses[1]),
            bus(&[Source::LeftEncoder, Source::RightEncoder]),
        ),
        node(
            Part::Bumper,
            right,
            s::sensor_bumper(),
            bumper,
            fill("{gpio}"),
            bumper_state(s),
            bus(&[Source::Bumper]),
        ),
    ]);
    all
}

/// The bumper in one word, for a box of the diagram.
fn bumper_state(s: &Session) -> String {
    if s.live.sequence == 0 {
        s::sensor_value_no_signal()
    } else if s.live.bumper == 0 {
        s::sensor_value_clear()
    } else {
        s::sensor_value_contact()
    }
}
