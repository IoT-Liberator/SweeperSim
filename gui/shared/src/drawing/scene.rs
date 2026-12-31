// SPDX-License-Identifier: Apache-2.0
//! The scene drawn flat: floor, walls, traces, the dock and the robot.
use super::{
    cells, inset,
    robot_map::{map, summary, Style},
    Ink::*,
    Surface, P,
};
use crate::scene_view::{MAP_ALONE, MAP_BESIDE_SCENE, MAP_OVER_REFERENCE, MAP_REGISTERED};
use crate::{
    geometry::Drawn,
    readouts::mirrored,
    reference::Reference,
    scene_view::{Projection, SceneView},
    strings as s, Session,
};
use std::f64::consts::{PI, TAU};
use sweepersim_engine::host::RayRow;
use sweepersim_engine::view::{JOIN_MAIN, JOIN_SIDE};

pub fn scene(p: &mut impl Surface, s: &Session, f: SceneView, w: f64, h: f64, mesh: bool) {
    if h < 40. || w < 40. {
        return;
    }
    let f = SceneView {
        map: s.parts.map_mode(f.map),
        ..f
    };
    let pr = Projection::new(s, f, w, h);
    if f.map == MAP_ALONE {
        p.rect((0., 0.), w, h, Tile);
        map(p, s, None, (0., 0.), w, h, Style::Own, None);
        if f.map_summary {
            summary(p, s, 16., w, w, h);
        }
        return;
    }
    if !mesh || f.map == MAP_OVER_REFERENCE {
        floor(p, s, f.map, &pr, w, h);
    }
    // Over a picture drawn with depth, the map leaves the robot in it bare.
    let under = f.solid.then(|| {
        let [x, y, yaw] = s.live.pose;
        (s.geometry.shell_centre(x, y, yaw), s.geometry.radius)
    });
    let walls = f.robot && !(f.solid && f.iso);
    if f.map >= MAP_REGISTERED {
        if s.map.fitted() {
            map(p, s, Some(&pr), (0., 0.), w, h, Style::Own, under)
        } else {
            p.label(14., h - 26., &s.map_alignment(), Muted)
        }
    } else if walls && s.map.fitted() {
        map(p, s, Some(&pr), (0., 0.), w, h, Style::Walls, under)
    }
    if f.segments {
        room_names(p, s, &pr);
    }
    // A solid renderer drew the trail, the rays and the robot with depth.
    if !f.solid {
        traces(p, s, f, &pr);
    }
    if !(f.solid && crate::robot_model::station_drawn(s, f.iso)) {
        dock(p, s, f.solid, &pr);
    }
    robot(p, s, f, &pr, w, h);
    let scale_left = scale_bar(p, &pr, w, h);
    if f.map == MAP_BESIDE_SCENE {
        map_inset(p, s, f, w, h);
    }
    if f.map_summary && s.map.fitted() && (f.map >= MAP_REGISTERED || walls) {
        let beside_inset = inset(s, f, w, h).filter(|_| f.map == MAP_BESIDE_SCENE);
        let left = beside_inset.map_or(16., |(left, _, width, _)| left + width + 12.);
        summary(p, s, left, scale_left, w, h);
    }
}

/// The grid of the backdrop and the floor, with the walls of the scene or, in
/// map mode 3, those of the reference.
fn floor(p: &mut impl Surface, s: &Session, mode: u32, pr: &Projection, w: f64, h: f64) {
    let flat = |x, y| pr.at(x, y, 0.);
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
    if mode == 3 {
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

/// The rooms' names, without those that would lie on the dock's or on one
/// already written: a small drawing has no place for them all.
fn room_names(p: &mut impl Surface, s: &Session, pr: &Projection) {
    // The middle of each, its top and its width.
    let mut written = Vec::from_iter(dock_place(s, pr).map(|(x, y)| {
        let width = p.width(&s::scene_dock(), 12.);
        (x + 9. + width / 2., y - 20., width + 10.)
    }));
    for zone in s.scene.segments.iter().flatten() {
        let (x, y) = pr.at(zone.x, zone.y, 0.);
        let width = p.width(&zone.name, 12.) + 14.;
        let covers =
            |&(u, v, w): &(f64, f64, f64)| (x - u).abs() < (width + w) / 2. && (y - v).abs() < 21.;
        if written.iter().any(covers) {
            continue;
        }
        written.push((x, y, width));
        p.plate((x - width / 2., y - 3.), width, 21., Veil);
        p.text((x, y), &zone.name, 12., Text, 0.5)
    }
}

/// The swept floor, the scanner's rays and the trail.
fn traces(p: &mut impl Surface, s: &Session, f: SceneView, pr: &Projection) {
    let flat = |x, y| pr.at(x, y, 0.);
    if f.main_brush || f.side_brush {
        let at = |q: [f32; 3]| pr.at(q[0] as f64, q[1] as f64, q[2] as f64);
        // No mark whose middle, or for an arc whose end, is on no floor.
        let floorless = |q: [f32; 3]| s.scene.floorless(q[0].into(), q[1].into());
        let middle = |a: [f32; 3], b: [f32; 3]| std::array::from_fn(|k| (a[k] + b[k]) / 2.);
        for (i, marks) in s.motion.marks.iter().enumerate() {
            for (a, b) in marks
                .iter()
                .zip(marks.iter().skip(1))
                .filter(|(_, b)| b.join != 0)
            {
                let band = f.main_brush && i == 0 && b.join & JOIN_MAIN != 0;
                if band && !floorless(middle(middle(a.a, a.b), middle(b.a, b.b))) {
                    p.polygon(&[at(a.a), at(a.b), at(b.b), at(b.a)], BrushBand)
                }
                if f.side_brush && b.join & JOIN_SIDE != 0 {
                    for (&from, &to) in a.tips[..b.blades as usize].iter().zip(&b.tips) {
                        if !floorless(middle(from, to)) && !floorless(to) {
                            p.line(at(from), at(to), BrushArc, 1.);
                        }
                    }
                }
            }
        }
    }
    if f.rays {
        rays(p, s.active_rays(), |[x, y, z]| pr.at(x, y, z));
    }
    if f.trail {
        for (&[x, y], &[u, v]) in s.trail.iter().zip(s.trail.iter().skip(1)) {
            p.line(flat(x, y), flat(u, v), Blue, 2.4)
        }
    }
}

/// The scanner's rays as their light went, each with its echo.
fn rays<'a>(
    p: &mut impl Surface,
    rays: impl Iterator<Item = &'a RayRow>,
    at: impl Fn([f64; 3]) -> P,
) {
    for ray in rays {
        let turned = mirrored(ray);
        let straight = *turned.first().unwrap_or(&ray.to);
        // Thinner where nothing came back.
        p.line(
            at(ray.from),
            at(straight),
            Ray,
            if ray.metres > 0. { 0.55 } else { 0.25 },
        );
        for pair in turned.windows(2) {
            p.line(at(pair[0]), at(pair[1]), Mirror, 0.9);
        }
        if ray.metres > 0. {
            let (end, ink) = turned.last().map_or((ray.to, Gold), |&end| (end, Mirror));
            p.disc(at(end), 1.2, ink)
        }
    }
}

/// Where the scene's dock is in the drawing.
fn dock_place(s: &Session, pr: &Projection) -> Option<P> {
    let at = s.scene.dock.as_ref().filter(|v| v.len() >= 2)?;
    Some(pr.at(at[0], at[1], 0.))
}

fn dock(p: &mut impl Surface, s: &Session, solid: bool, pr: &Projection) {
    if let Some(c) = dock_place(s, pr) {
        if !solid {
            p.disc(c, (pr.z * 0.08).max(3.), Green);
        }
        let width = p.width(&s::scene_dock(), 12.) + 10.;
        p.plate((c.0 + 4., c.1 - 23.), width, 19., Veil);
        p.label(c.0 + 9., c.1 - 20., &s::scene_dock(), Green)
    }
}

/// The robot where it stands, with the mark and the time of a bump.
fn robot(p: &mut impl Surface, s: &Session, f: SceneView, pr: &Projection, w: f64, h: f64) {
    let flat = |x, y| pr.at(x, y, 0.);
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
            &s::scene_bump(&format!("{:.2}", r.ns as f64 / 1e9)),
            Red,
        )
    }
}

/// Why something of the scene is not drawn, on a plate of its own low in the
/// picture: beside the robot's map, above the scale bar, in as many lines as
/// it takes.
pub fn scene_notice(p: &mut impl Surface, s: &Session, f: SceneView, text: &str, w: f64, h: f64) {
    let beside = inset(s, f, w, h).filter(|_| s.parts.map_mode(f.map) == MAP_BESIDE_SCENE);
    let left = beside.map_or(14., |(left, _, width, _)| left + width + 12.);
    let lines = wrapped(p, text, (w - left - 34.).max(60.));
    let width = lines
        .iter()
        .map(|line| p.width(line, 12.))
        .fold(0., f64::max);
    let top = (h - 46. - 17. * lines.len() as f64).max(4.);
    p.plate(
        (left, top),
        width + 20.,
        17. * lines.len() as f64 + 10.,
        Overlay,
    );
    for (i, line) in lines.iter().enumerate() {
        p.text((left + 10., top + 6. + 17. * i as f64), line, 12., Text, 0.)
    }
}

/// `text` in lines no wider than `room`, broken after a space or a step of a
/// path, and inside a word only where the word alone is too wide.
fn wrapped(p: &mut impl Surface, text: &str, room: f64) -> Vec<String> {
    let mut lines = vec![String::new()];
    for word in text.split_inclusive([' ', '/', '\\']) {
        let line = lines.last_mut().expect("one line at least");
        if p.width(&format!("{line}{word}"), 12.) <= room {
            line.push_str(word);
            continue;
        }
        if !line.is_empty() {
            lines.push(String::new());
        }
        for c in word.chars() {
            let line = lines.last_mut().expect("one line at least");
            if !line.is_empty() && p.width(&format!("{line}{c}"), 12.) > room {
                lines.push(String::new());
            }
            lines.last_mut().expect("one line at least").push(c);
        }
    }
    lines
}

/// Returns where its plate begins.
fn scale_bar(p: &mut impl Surface, pr: &Projection, w: f64, h: f64) -> f64 {
    let scale = crate::choices::scale_bar(pr.z, w);
    let origin = w - 57. - scale * pr.z;
    p.plate((origin - 7., h - 32.), w - origin - 1., 25., Overlay);
    p.line((origin, h - 19.), (w - 57., h - 19.), Text, 1.5);
    for x in [origin, w - 57.] {
        p.line((x, h - 23.), (x, h - 15.), Text, 1.)
    }
    p.label(w - 51., h - 27., &format!("{scale} m"), Text);
    origin - 7.
}

/// The card of the robot's own map in its corner of the scene: title, map and
/// figures. The apps put its buttons over the right end of the title.
fn map_inset(p: &mut impl Surface, s: &Session, f: SceneView, w: f64, h: f64) {
    if let Some((left, top, width, height)) = inset(s, f, w, h) {
        p.panel(left, top, width, height, Edge);
        let title = s::map_title();
        p.label(left + 12., top + 8., &title, Text);
        let after = p.width(&title, 12.) + 20.;
        p.label(left + after, top + 8., &s::map_slam(), Muted);
        if f.map_collapsed {
            return;
        }
        p.line(
            (left + 1., top + 31.),
            (left + width - 2., top + 31.),
            Grid,
            1.,
        );
        let figures = if s.map.is_empty() {
            Vec::new()
        } else {
            wrapped(p, &s.map_line(), width - 24.)
        };
        let under = 17. * figures.len() as f64;
        map(
            p,
            s,
            None,
            (left + 1., top + 32.),
            width - 2.,
            height - 36. - under,
            Style::Own,
            None,
        );
        for (i, line) in figures.iter().enumerate() {
            let y = top + height - under - 4. + 17. * i as f64;
            p.text((left + 12., y), line, 12., Muted, 0.)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drawing::Ink;

    /// The lines of a drawing and, as lines of no length, its discs.
    #[derive(Default)]
    struct Recorded(Vec<(Ink, P, P)>);
    impl Surface for Recorded {
        fn line(&mut self, a: P, b: P, ink: Ink, _: f64) {
            self.0.push((ink, a, b));
        }
        fn disc(&mut self, at: P, _: f64, ink: Ink) {
            self.0.push((ink, at, at));
        }
        fn rect(&mut self, _: P, _: f64, _: f64, _: Ink) {}
        fn polygon(&mut self, _: &[P], _: Ink) {}
        fn text(&mut self, _: P, _: &str, _: f64, _: Ink, _: f64) {}
        fn width(&mut self, text: &str, _: f64) -> f64 {
            text.chars().count() as f64 * 6.
        }
    }

    #[test]
    fn a_long_message_is_wrapped_at_spaces_and_path_steps() {
        let wrapped = |text| wrapped(&mut Recorded::default(), text, 90.);
        let lines = wrapped("cannot read /a/folder/drawing/mesh.bin: it is short");
        assert_eq!(
            lines,
            [
                "cannot read /a/",
                "folder/drawing/",
                "mesh.bin: it ",
                "is short"
            ]
        );
        assert_eq!(
            wrapped("abcdefghijklmnopqrst"),
            ["abcdefghijklmno", "pqrst"]
        );
    }

    #[test]
    fn a_mirrored_ray_turns_at_the_pane_and_changes_colour() {
        let drawn = |ray: &RayRow| {
            let mut seen = Recorded::default();
            // Seen from above, raised by a tenth of its height.
            rays(&mut seen, std::iter::once(ray), |[x, y, z]| {
                (x, y + z / 10.)
            });
            seen.0
        };
        let mut ray = RayRow {
            to: [3., 0., 0.],
            metres: 3.,
            ..RayRow::default()
        };
        assert_eq!(
            drawn(&ray),
            [(Ray, (0., 0.), (3., 0.)), (Gold, (3., 0.), (3., 0.))]
        );
        (ray.turns, ray.path) = (1, [[2., 0., 0.], [1.5, 0.5, 0.], [0.; 3], [0.; 3]]);
        assert_eq!(
            drawn(&ray),
            [
                (Ray, (0., 0.), (2., 0.)),
                (Mirror, (2., 0.), (1.5, 0.5)),
                (Mirror, (1.5, 0.5), (1.5, 0.5)),
            ]
        );
        // Without an echo there is no point.
        ray.metres = 0.;
        assert_eq!(drawn(&ray).len(), 2);
        // Each end at its own height.
        (ray.turns, ray.from, ray.to) = (0, [0., 0., 1.], [3., 0., 0.]);
        assert_eq!(drawn(&ray), [(Ray, (0., 0.1), (3., 0.))]);
    }
}
