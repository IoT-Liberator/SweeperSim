// SPDX-License-Identifier: Apache-2.0
//! Device-independent drawings. Coordinates are logical pixels, text uses its top edge.
use crate::strings as s;
use crate::units;
use crate::{
    choices,
    geometry::{Drawn, Geometry, Part},
    readouts::reading,
    reference::Reference,
    scene_view::{Projection, SceneView},
    timeline::{Lane, Plot},
    Session,
};
use std::f64::consts::{PI, TAU};
use sweepersim_engine::host::LiveRow;
pub type P = (f64, f64);
pub type Rgb = [u8; 3];
#[derive(Clone, Copy)]
pub enum Ink {
    Text,
    Muted,
    Card,
    /// Translucent panel over the scene.
    Overlay,
    /// Translucent plate behind a label.
    Veil,
    Tile,
    Edge,
    Blue,
    Green,
    Gold,
    Red,
    Ground,
    Wall,
    Backdrop,
    Grid,
    Dark,
    White,
    Sea,
    Ray,
    Body,
    /// The tint of the robot's room of this number (from 1).
    Room(u8),
}
use Ink::*;
impl Ink {
    /// Opacity of a fill: panels and label plates let the scene show through.
    pub fn alpha(self) -> f64 {
        match self {
            Overlay => 0.88,
            Veil => 0.72,
            _ => 1.,
        }
    }
    pub fn rgb(self, dark: bool) -> Rgb {
        let (l, d) = match self {
            Text => ([28, 33, 40], [244, 246, 250]),
            Muted => ([77, 86, 98], [189, 198, 210]),
            Card => ([255, 255, 255], [43, 43, 45]),
            Overlay => ([255, 255, 255], [43, 43, 45]),
            Veil => ([255, 255, 255], [0, 0, 0]),
            Tile => ([246, 247, 249], [54, 55, 58]),
            Edge => ([118, 130, 144], [151, 163, 177]),
            Blue => ([0, 94, 156], [122, 209, 255]),
            Green => ([8, 110, 91], [98, 221, 194]),
            Gold => ([146, 78, 9], [255, 197, 110]),
            Red => ([180, 22, 57], [255, 181, 193]),
            Ground => ([227, 235, 244], [62, 84, 108]),
            Wall => ([113, 134, 158], [192, 208, 225]),
            Backdrop => ([234, 234, 232], [25, 26, 28]),
            Grid => ([218, 218, 216], [39, 40, 43]),
            Dark => ([34, 47, 63], [22, 27, 35]),
            White => ([253, 254, 255], [235, 240, 246]),
            Sea => ([157, 225, 209], [39, 109, 106]),
            Ray => ([10, 122, 112], [68, 196, 182]),
            Body => ([230, 235, 242], [61, 70, 83]),
            Room(id) => {
                let tints = choices::palette();
                let i = usize::from(id.max(1) - 1) % tints.room_tints_light.len();
                (tints.room_tints_light[i], tints.room_tints_dark[i])
            }
        };
        if dark {
            d
        } else {
            l
        }
    }
}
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
pub fn wiring(p: &mut impl Surface, s: &Session, w: f64, h: f64, bus: usize) {
    if w < 300. || h < 160. {
        return;
    }
    let (x, y) = (w * 0.5, h * 0.5);
    let chip = (w * 0.29).clamp(106., 204.);
    let side = (w * 0.22).clamp(86., 155.);
    let gap = (w - chip) * 0.5 - side - 10.;
    let outer = x - chip / 2.;
    p.card(outer, 10., chip, h - 20., Edge, Tile);
    p.text(
        (x, y - 65.),
        "STM32F103",
        if chip > 130. { 16. } else { 14. },
        Text,
        0.5,
    );
    p.center(
        x,
        y - 38.,
        if s.config.board() || s.config.bench() {
            "Cortex-M3".to_owned()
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
    let rows = [
        (
            "Allwinner R16".to_owned(),
            s::mcu_node_linux_cpu("UART0"),
            "USART2",
            format!("{} / {}", s.counts()[2], s.counts()[3]),
            matches!(bus, 2 | 3 | 10 | 11 | 12),
        ),
        (
            s::mcu_node_console("USART1"),
            s::mcu_node_readonly(),
            "USART1",
            events(1),
            bus == 1,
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
            bus == 8,
        ),
        (
            "LED".to_owned(),
            format!("TIM2 · {}", s::mcu_unconfirmed()),
            "PWM",
            (s.has_registers() && s.mcu.lamp_pct >= 0.)
                .then(|| format!("{:.1} %", s.mcu.lamp_pct))
                .or_else(|| s.core.get("led_pwm").cloned())
                .unwrap_or_else(|| "—".into()),
            false,
        ),
        (
            s::mcu_node_imu(),
            "SPI2 · DRDY".to_owned(),
            "SPI2",
            events(4),
            matches!(bus, 4 | 5),
        ),
        (
            s::mcu_node_left_motor(),
            "TIM3 · PWM".to_owned(),
            "PWM",
            duty(s.live.duty[0]),
            bus == 6,
        ),
        (
            s::mcu_node_right_motor(),
            "TIM3 · PWM".to_owned(),
            "PWM",
            duty(s.live.duty[1]),
            bus == 7,
        ),
        (
            s::mcu_node_encoders(),
            encoders,
            "EXTI",
            format!("{} / {}", s.live.pulses[0], s.live.pulses[1]),
            matches!(bus, 6 | 7),
        ),
        (
            s::sensor_bumper(),
            bumper,
            "GPIO",
            reading(s.live, Part::Bumper),
            bus == 9,
        ),
    ];
    for (i, (name, desc, kind, value, active)) in rows.into_iter().enumerate() {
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
pub fn logic(p: &mut impl Surface, lanes: &[Lane], w: f64, h: f64, end: f64, span: f64) {
    if w < 170. || h < 50. {
        return;
    }
    let x = 132.;
    let len = w - x - 8.;
    let step = ((h - 18.) / (lanes.len() + 2) as f64).clamp(13., 20.);
    for i in 0..=4 {
        let frac = i as f64 / 4.;
        let a = x + len * frac;
        p.line((a, 17.), (a, h), Grid, 1.);
        if i % 2 == 0 || len > 340. {
            p.text(
                (a, 0.),
                &format!("{:.1} ms", 1000. * ((end - span).max(0.) + frac * span)),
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
            p.rect((7., y + 2.), 3., step - 4., color);
            p.label(
                14.,
                y,
                if lane.channel == 4 {
                    "SPI2 MOSI/IO"
                } else {
                    &lane.name
                },
                Text,
            );
            if let Some(value) = lane.value {
                p.text((x - 5., y), &format!("{value:02X}"), 12., Muted, 1.)
            }
            let b = y + step - 2.;
            p.line((x, b), (w - 8., b), Edge, 0.8);
            let mut prev = w;
            for &(m, value) in &lane.markers {
                let a = x + len * m;
                if prev - a < 1. {
                    continue;
                }
                if matches!(lane.channel,1..=4|10..=12) {
                    let width = (prev - a).min(30.);
                    p.rect((a, y + 1.), width, step - 2., Body);
                    p.rect((a, y + 1.), 1.8, step - 2., color);
                    if width > 21. {
                        p.label(a + 3., y, &format!("{value:02X}"), Text)
                    }
                    prev = a;
                    continue;
                }
                if matches!(lane.channel, 8 | 9) && value != 0 {
                    p.line((a, 18.), (a, h), color, 0.8);
                    if lane.channel == 8 && prev - a > 17. {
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

fn cells(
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
fn map(
    p: &mut impl Surface,
    s: &Session,
    projection: Option<&Projection>,
    (left, top): P,
    w: f64,
    h: f64,
    walls_only: bool,
    // A disc of the scene, centre and radius, that the map is not drawn on.
    under: Option<(P, f64)>,
) {
    let m = &s.map;
    if m.is_empty() {
        p.paragraph(
            left + w / 2.,
            top + h / 2. - 16.,
            w - 16.,
            if s.config.board() {
                s::map_waiting()
            } else {
                s::map_no_linux()
            }
            .as_str(),
            Muted,
        );
        return;
    }
    let (width, height) = (f64::from(m.head.width), f64::from(m.head.height));
    let z = ((w - 16.) / width).min((h - 16.) / height);
    let hidden = |x: f64, y: f64| {
        under.is_some_and(|((centre_x, centre_y), radius)| {
            let (x, y) = m.place(x, y);
            (x - centre_x).hypot(y - centre_y) < radius
        })
    };
    let at = |x: f64, y: f64| {
        if let Some(pr) = projection {
            let (x, y) = m.place(x, y);
            pr.at(x, y, 0.)
        } else {
            (
                left + w / 2. + ((x - m.head.left) / m.head.cell - width / 2.) * z,
                top + h / 2. - ((y - m.head.bottom) / m.head.cell - height / 2.) * z,
            )
        }
    };
    // Floor cells of a room are coded from 8 up.
    let mut grid = m.grid.clone();
    for (i, v) in grid.iter_mut().enumerate() {
        if *v >= 2 {
            let room = m.room(i);
            if room != 0 {
                *v = 7 + room;
            }
        }
    }
    for (i, v) in grid.iter_mut().enumerate() {
        let (column, row) = (i % m.head.width as usize, i / m.head.width as usize);
        let (x, y) = m.corner(column as f64 + 0.5, row as f64 + 0.5);
        if hidden(x, y) {
            *v = 0;
        }
    }
    cells(
        p,
        &grid,
        m.head.width as usize,
        |x, y| {
            let (x, y) = m.corner(x, y);
            at(x, y)
        },
        |v| match v {
            1 => Some(if walls_only { Blue } else { Text }),
            2 if !walls_only => Some(Sea),
            8.. if !walls_only => Some(Room(v - 7)),
            _ => None,
        },
    );
    for pair in m.path.windows(2) {
        let [a, b] = [pair[0], pair[1]];
        let ends = [a, b, [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2.]];
        if ends.iter().any(|&[x, y]| hidden(x, y)) {
            continue;
        }
        p.line(
            at(pair[0][0], pair[0][1]),
            at(pair[1][0], pair[1][1]),
            Blue,
            1.7,
        )
    }
    for label in &m.labels {
        let (x, y) = m.corner(f64::from(label.column) + 0.5, f64::from(label.row) + 0.5);
        if hidden(x, y) {
            continue;
        }
        let (x, y) = at(x, y);
        p.rounded((x - 8., y - 8.), 16., 16., Card);
        p.text((x, y - 7.), &label.id.to_string(), 11., Text, 0.5);
    }
    if m.head.pose_valid == 1 && !hidden(m.head.x, m.head.y) {
        p.disc(at(m.head.x, m.head.y), 4., Gold)
    }
    if w > 400. {
        p.label(16., h - 24., &s.scope_summary(false), Text)
    }
}
pub fn scene(p: &mut impl Surface, s: &Session, f: SceneView, w: f64, h: f64, mesh: bool) {
    if h < 40. || w < 40. {
        return;
    }
    let f = SceneView {
        map: s.parts.map_mode(f.map),
        ..f
    };
    let pr = Projection::new(s, f, w, h);
    let flat = |x, y| pr.at(x, y, 0.);
    if f.map == 1 {
        p.rect((0., 0.), w, h, Tile);
        return map(p, s, None, (0., 0.), w, h, false, None);
    }
    if !mesh || f.map == 3 {
        p.rect((0., 0.), w, h, Backdrop);
        for x in (0..w as usize).step_by(40) {
            p.line((x as f64, 0.), (x as f64, h), Grid, 0.8)
        }
        for y in (0..h as usize).step_by(40) {
            p.line((0., y as f64), (w, y as f64), Grid, 0.8)
        }
        let (a, b) = s.scene.extent();
        p.polygon(
            &[flat(0., 0.), flat(a, 0.), flat(a, b), flat(0., b)],
            Ground,
        );
        if f.map == 3 {
            match &s.reference {
                Reference::Ready(slice) => cells(
                    p,
                    &slice.cells,
                    slice.width,
                    |x, y| flat(x * slice.cell, y * slice.cell),
                    |v| match v {
                        1 => Some(Gold),
                        2 => Some(Body),
                        _ => None,
                    },
                ),
                Reference::Unavailable(e) => p.label(14., 100., e, Red),
                _ => p.label(14., 100., &s::map_computing(), Muted),
            }
        } else {
            cells(
                p,
                s.scene.grid.as_bytes(),
                s.scene.width,
                |x, y| flat(x * s.scene.cell, y * s.scene.cell),
                |v| (v == b'#').then_some(Wall),
            );
        }
    }
    // Over a picture drawn with depth, the map leaves the robot in it bare.
    let under = f.solid.then(|| {
        let [x, y, yaw] = s.live.pose;
        (s.geometry.shell_centre(x, y, yaw), s.geometry.radius)
    });
    if f.map >= 2 {
        if s.map.fitted() {
            map(p, s, Some(&pr), (0., 0.), w, h, false, under)
        } else {
            p.label(14., h - 26., &s::map_move_further(), Muted)
        }
    } else if f.robot && s.map.fitted() && !(f.solid && f.iso) {
        map(p, s, Some(&pr), (0., 0.), w, h, true, under)
    }
    if f.segments {
        for zone in s.scene.segments.iter().flatten() {
            let (x, y) = flat(zone.x, zone.y);
            let width = p.width(&zone.name, 12.) + 14.;
            p.plate((x - width / 2., y - 3.), width, 21., Veil);
            p.text((x, y), &zone.name, 12., Text, 0.5)
        }
    }
    // A solid renderer drew the trail, the rays and the robot with depth.
    if f.coverage && !f.solid {
        let at = |q: [f32; 3]| pr.at(q[0] as f64, q[1] as f64, q[2] as f64);
        for (i, marks) in s.motion.marks.iter().enumerate() {
            for (a, b) in marks
                .iter()
                .zip(marks.iter().skip(1))
                .filter(|(_, b)| b.join != 0)
            {
                if i == 0 {
                    p.polygon(&[at(a.a), at(a.b), at(b.b), at(b.a)], Sea)
                }
                p.line(at(a.tip), at(b.tip), Gold, 1.);
            }
        }
    }
    if f.rays && !f.solid {
        for ray in s.active_rays() {
            let ([x, y], [a, b], d) = (ray.from, ray.to, ray.metres);
            p.line(flat(x, y), flat(a, b), Ray, 0.55);
            if d > 0. {
                p.disc(flat(a, b), 1.2, Gold)
            }
        }
    }
    if f.trail && !f.solid {
        for (&[x, y], &[u, v]) in s.trail.iter().zip(s.trail.iter().skip(1)) {
            p.line(flat(x, y), flat(u, v), Blue, 2.4)
        }
    }
    if let Some(q) = s.scene.dock.as_ref().filter(|v| v.len() >= 2) {
        let c = flat(q[0], q[1]);
        if !f.solid {
            p.disc(c, (pr.z * 0.08).max(3.), Green);
        }
        let width = p.width(&s::mech_dock(), 12.) + 10.;
        p.plate((c.0 + 4., c.1 - 23.), width, 19., Veil);
        p.label(c.0 + 9., c.1 - 20., &s::mech_dock(), Green)
    }
    let r = s.live;
    let [px, py, yaw] = r.pose;
    let (x, y) = s.geometry.shell_centre(px, py, yaw);
    let (x, y) = flat(x, y);
    let radius = (s.geometry.radius * pr.z).max(6.);
    let a = -yaw - pr.angle;
    let at = |q: f64, t: f64| (x + radius * q * t.cos(), y + radius * pr.tilt * q * t.sin());
    let ring: [P; 48] = std::array::from_fn(|i| at(1., i as f64 * TAU / 48.));
    if !f.solid {
        p.polygon(&ring, White);
        for i in 0..48 {
            p.line(ring[i], ring[(i + 1) % 48], Blue, 1.7)
        }
        if let Some((lidar, turret)) = s
            .geometry
            .lidar
            .as_ref()
            .and_then(|l| Some((l, l.turret_radius?)))
        {
            let ahead = lidar.position[0] / s.geometry.radius;
            p.disc(at(ahead, a), radius * turret / s.geometry.radius, Dark);
        }
        for b in [-0.38, 0.38] {
            p.line(at(0.6, a + b), at(0.86, a), Blue, 2.)
        }
    }
    if f.contacts && r.bumper != 0 {
        for i in -12..12 {
            if !f.solid {
                p.line(
                    at(1., a + PI * i as f64 / 24.),
                    at(1., a + PI * (i + 1) as f64 / 24.),
                    Red,
                    4.,
                )
            }
        }
        let px = (x + radius + 7.).clamp(4., (w - 120.).max(4.));
        let py = (y + radius).clamp(4., (h - 34.).max(4.));
        p.panel(px, py, 112., 26., Red);
        p.label(
            px + 7.,
            py + 5.,
            &format!("BUMP · {:.2} s", r.ns as f64 / 1e9),
            Red,
        )
    }
    let scale = [2., 1., 0.5, 0.25, 0.1, 0.05]
        .into_iter()
        .find(|q| q * pr.z < w * 0.18)
        .unwrap_or(0.05);
    let origin = w - 57. - scale * pr.z;
    p.plate((origin - 7., h - 32.), w - origin - 1., 25., Overlay);
    p.line((origin, h - 19.), (w - 57., h - 19.), Text, 1.5);
    for x in [origin, w - 57.] {
        p.line((x, h - 23.), (x, h - 15.), Text, 1.)
    }
    p.label(w - 51., h - 27., &format!("{scale} m"), Text);
    if f.map == 0 {
        if let Some((left, top, width, height)) = inset(s, w, h) {
            p.panel(left, top, width, height, Edge);
            p.label(left + 12., top + 8., &s::map_title(), Text);
            p.label(left + width - 45., top + 8., "SLAM", Muted);
            p.line(
                (left + 1., top + 31.),
                (left + width - 2., top + 31.),
                Grid,
                1.,
            );
            map(
                p,
                s,
                None,
                (left + 1., top + 32.),
                width - 2.,
                height - 34.,
                false,
                None,
            );
        }
    }
}
/// Where the robot map inset lies in a scene of this size.
pub fn inset(s: &Session, w: f64, h: f64) -> Option<(f64, f64, f64, f64)> {
    (s.parts.robot_map && w > 535. && h > 310.).then(|| {
        let width = (w * 0.29).clamp(190., 268.);
        let height = if s.map.grid.is_empty() {
            79.
        } else {
            (h * 0.42).min(225.)
        };
        (14., h - height - 14., width, height)
    })
}
/// The three maps side by side, as on macOS: 0 the scene taken from the scene
/// geometry with the true path, 1 the robot's own map, 2 its walls and path
/// laid over the scene.
pub fn compare(p: &mut impl Surface, s: &Session, pane: usize, w: f64, h: f64) {
    if h < 40. || w < 40. {
        return;
    }
    p.rect((0., 0.), w, h, Backdrop);
    if pane == 1 {
        return map(p, s, None, (0., 0.), w, h, false, None);
    }
    let f = SceneView {
        map: 1,
        ..Default::default()
    };
    let pr = Projection::new(s, f, w, h);
    let flat = |x, y| pr.at(x, y, 0.);
    let (a, b) = s.scene.extent();
    p.polygon(
        &[flat(0., 0.), flat(a, 0.), flat(a, b), flat(0., b)],
        Ground,
    );
    let wall = if pane == 0 { Text } else { Edge };
    cells(
        p,
        s.scene.grid.as_bytes(),
        s.scene.width,
        |x, y| flat(x * s.scene.cell, y * s.scene.cell),
        |v| (v == b'#').then_some(wall),
    );
    for (&[x, y], &[u, v]) in s.trail.iter().zip(s.trail.iter().skip(1)) {
        p.line(flat(x, y), flat(u, v), Green, 2.)
    }
    if pane == 0 {
        p.disc(flat(s.live.pose[0], s.live.pose[1]), 4., Green)
    } else if s.map.fitted() {
        map(p, s, Some(&pr), (0., 0.), w, h, true, None)
    } else {
        p.center(w / 2., h / 2. - 8., &s::map_move_further(), Muted)
    }
}
/// The physics history: each quantity in a band of its own, left and right.
/// The time axis under the plots: how long before the last sample.
fn time_axis(p: &mut impl Surface, seconds: f64, w: f64, h: f64) {
    let places = if seconds < 1. { 2 } else { 1 };
    for i in 0..=4 {
        let at = f64::from(i) / 4.;
        let label = if i == 4 {
            "0 s".to_owned()
        } else {
            format!("−{:.places$} s", seconds * (1. - at))
        };
        p.text((12. + (w - 24.) * at, h - 15.), &label, 11., Muted, at);
    }
}
pub fn history(p: &mut impl Surface, plots: &[Plot], w: f64, h: f64) {
    if let Some(plot) = plots.first() {
        time_axis(p, plot.seconds, w, h);
    }
    let band = (h - 18.).max(0.) / plots.len().max(1) as f64;
    for (i, plot) in plots.iter().enumerate() {
        let middle = (i as f64 + 0.5) * band;
        let top = middle - band / 2.;
        p.line((8., middle), (w - 8., middle), Grid, 1.);
        p.label(12., top + 5., &plot.title, Text);
        let mut x = 12. + p.width(&plot.title, 12.) + 14.;
        for (key, ink) in plot.keys.iter().zip([Blue, Gold]) {
            p.rect((x, top + 11.), 10., 3., ink);
            p.label(x + 14., top + 5., key, Muted);
            x += 14. + p.width(key, 12.) + 12.;
        }
        p.text(
            (w - 12., top + 5.),
            &format!("±{:.2}", plot.scale),
            12.,
            Muted,
            1.,
        );
        let step = (w - 24.) / (plot.samples.len() - 1) as f64;
        for (side, ink) in [Blue, Gold].into_iter().enumerate() {
            let line: Vec<P> = plot
                .samples
                .iter()
                .enumerate()
                .map(|(k, v)| {
                    let y = middle - v[side] / plot.scale * band * 4. / 13.;
                    (12. + k as f64 * step, y)
                })
                .collect();
            p.polyline(&line, ink, 1.6);
        }
    }
}
/// The scanner's current rays around the robot, which faces up, to `range`
/// metres from the centre.
pub fn laser(p: &mut impl Surface, s: &Session, w: f64, h: f64, range: f64) {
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
        let ([a, b], [u, v], d) = (ray.from, ray.to, ray.metres);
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
    #[test]
    fn the_history_names_its_lines_and_its_time() {
        struct Texts(Vec<String>);
        impl Surface for Texts {
            fn line(&mut self, _: P, _: P, _: Ink, _: f64) {}
            fn rect(&mut self, _: P, _: f64, _: f64, _: Ink) {}
            fn disc(&mut self, _: P, _: f64, _: Ink) {}
            fn polygon(&mut self, _: &[P], _: Ink) {}
            fn text(&mut self, _: P, text: &str, _: f64, _: Ink, _: f64) {
                self.0.push(text.to_owned());
            }
            fn width(&mut self, text: &str, size: f64) -> f64 {
                text.chars().count() as f64 * size * 0.55
            }
        }
        let plot = Plot {
            title: "Wheel speed".into(),
            keys: ["L".into(), "R".into()],
            samples: vec![[0., 0.]; 2],
            seconds: 5.,
            scale: 1.,
        };
        let mut drawn = Texts(Vec::new());
        history(&mut drawn, &[plot], 400., 200.);
        for word in ["L", "R", "−5.0 s", "0 s"] {
            assert!(drawn.0.iter().any(|t| t == word), "{word}: {:?}", drawn.0);
        }
    }
    #[test]
    fn data_colors_have_contrast_in_both_themes() {
        fn luminance(c: Rgb) -> f64 {
            let [r, g, b] = c.map(|x| {
                let v = x as f64 / 255.;
                if v <= 0.04045 {
                    v / 12.92
                } else {
                    ((v + 0.055) / 1.055).powf(2.4)
                }
            });
            0.2126 * r + 0.7152 * g + 0.0722 * b + 0.05
        }
        for dark in [false, true] {
            let mut text: f64 = 100.;
            let mut graphics: f64 = 100.;
            for bg in [Card, Tile, Body, Ground] {
                let contrast = |c: Ink| {
                    let r = luminance(c.rgb(dark)) / luminance(bg.rgb(dark));
                    r.max(1. / r)
                };
                for fg in [Text, Muted, Blue, Green, Gold, Red] {
                    text = text.min(contrast(fg));
                }
                for fg in [Edge, Wall, Ray] {
                    graphics = graphics.min(contrast(fg));
                }
            }
            // What is drawn over the robot's rooms: walls and numbers (Text),
            // the path (Blue) and the pose (Gold).
            let mut rooms: f64 = 100.;
            for id in 1..=8 {
                for fg in [Text, Blue, Gold] {
                    let r = luminance(fg.rgb(dark)) / luminance(Room(id).rgb(dark));
                    rooms = rooms.min(r.max(1. / r));
                }
            }
            assert!(rooms >= 4.5, "dark={dark} rooms {rooms:.2}");
            println!("dark={dark} text={text:.2} graphic={graphics:.2} rooms={rooms:.2}");
            assert!(text >= 4.5 && graphics >= 3.);
        }
    }
}
