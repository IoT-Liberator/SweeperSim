// SPDX-License-Identifier: Apache-2.0
//! The microcontroller and what hangs on it, with the values on each line.
use super::{Ink::*, Surface};
use crate::{channels::Row, strings as s, units, Session};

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
    for (i, (name, desc, kind, value, active)) in nodes(s, chosen).into_iter().enumerate() {
        let left = i < 4;
        let dy = (h - 24.) / if left { 4. } else { 5. };
        let yy = 12. + (if left { i } else { i - 4 } as usize) as f64 * dy + dy * 0.5;
        let hh = (dy * 0.77).min(76.);
        let (a, b, z) = if left {
            (10., 10. + side, outer)
        } else {
            (w - side - 10., w - side - 10., w - outer)
        };
        let color = if i == 8 && s.live.bumper != 0 {
            Red
        } else if active {
            Blue
        } else {
            Muted
        };
        if i == 3 {
            for j in 0..10 {
                let x = b + (z - b) * j as f64 / 10.;
                p.line((x, yy), (x + (z - b) / 20., yy), color, 1.);
            }
        } else {
            p.line((b, yy), (z, yy), color, if active { 3.8 } else { 1.6 });
        }
        if gap >= 62. {
            p.center((b + z) * 0.5, yy - 32., kind, color);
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
            p.fitted(
                a + 9.,
                yy + 2.,
                if side < 127. && i == 3 {
                    "TIM2 · ?"
                } else if side < 119. && i == 2 {
                    "A · B · C"
                } else {
                    &desc
                },
                room,
                Muted,
            )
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
    p.center(x, y - 19., "72 MHz", Muted);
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

/// A part on a line of the microcontroller: its name, what it is, the kind of
/// line, the value on it, and whether it hangs on the chosen bus.
type Node = (String, String, &'static str, String, bool);

fn nodes(s: &Session, chosen: Row) -> [Node; 9] {
    let sources = chosen.sources();
    let bus = |of: &[usize]| sources.iter().any(|source| of.contains(source));
    let timers = chosen.peripheral() == "timers";
    let duty = |v: f64| format!("{} %", units::percent(v));
    let wheel = &s.geometry.wheels[0];
    let mut encoders = format!("{:.0} ppr", wheel.ticks_per_rev);
    if let Some(hz) = wheel.sample_hz {
        encoders += &format!(" · {hz:.0} Hz");
    }
    let bumper = format!(
        "GPIO · {} mm",
        (s.geometry.bumper_trigger * 1e4).round() / 10.
    );
    let events = |i: usize| s.counts()[i].to_string();
    [
        (
            s.chip_names().1,
            s::mcu_node_linux_cpu("UART0"),
            "USART2",
            format!("{} / {}", s.counts()[2], s.counts()[3]),
            bus(&[2, 3, 10, 11, 12]),
        ),
        (
            s::mcu_node_console("USART1"),
            s::mcu_node_readonly(),
            "USART1",
            events(1),
            bus(&[1]),
        ),
        (
            s::mcu_node_buttons(),
            format!(
                "{} · {} · {}",
                s::keys_start(),
                s::keys_dock(),
                s::keys_spot()
            ),
            "GPIO",
            events(8),
            bus(&[8]),
        ),
        (
            "LED".to_owned(),
            format!("TIM2 · {}", s::mcu_unconfirmed()),
            "PWM",
            s.lamp()
                .map_or_else(s::sensor_value_no_signal, |pct| format!("{pct:.1} %")),
            timers,
        ),
        (
            s::mcu_node_imu(),
            "SPI2 · DRDY".to_owned(),
            "SPI2",
            events(4),
            bus(&[4, 5]),
        ),
        (
            s::mcu_node_left_motor(),
            "TIM3 · PWM".to_owned(),
            "PWM",
            duty(s.live.duty[0]),
            timers,
        ),
        (
            s::mcu_node_right_motor(),
            "TIM3 · PWM".to_owned(),
            "PWM",
            duty(s.live.duty[1]),
            timers,
        ),
        (
            s::mcu_node_encoders(),
            encoders,
            "EXTI",
            format!("{} / {}", s.live.pulses[0], s.live.pulses[1]),
            bus(&[6, 7]),
        ),
        (
            s::sensor_bumper(),
            bumper,
            "GPIO",
            bumper_state(s),
            bus(&[9]),
        ),
    ]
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
