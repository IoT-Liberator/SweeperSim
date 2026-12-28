// SPDX-License-Identifier: Apache-2.0
//! The scene drawn flat: floor, walls, traces, the dock and the robot.
use super::{
    cells, inset,
    robot_map::{map, summary},
    Ink::*,
    Surface, P,
};
use crate::{
    geometry::Drawn,
    reference::Reference,
    scene_view::{Projection, SceneView},
    strings as s, Session,
};
use std::f64::consts::{PI, TAU};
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
    if f.map == 1 {
        p.rect((0., 0.), w, h, Tile);
        map(p, s, None, (0., 0.), w, h, false, None);
        if f.map_summary {
            summary(p, s, 16., w, w, h);
        }
        return;
    }
    if !mesh || f.map == 3 {
        floor(p, s, f.map, &pr, w, h);
    }
    // Over a picture drawn with depth, the map leaves the robot in it bare.
    let under = f.solid.then(|| {
        let [x, y, yaw] = s.live.pose;
        (s.geometry.shell_centre(x, y, yaw), s.geometry.radius)
    });
    let walls = f.robot && !(f.solid && f.iso);
    if f.map >= 2 {
        if s.map.fitted() {
            map(p, s, Some(&pr), (0., 0.), w, h, false, under)
        } else {
            p.label(14., h - 26., &s.map.unfitted(), Muted)
        }
    } else if walls && s.map.fitted() {
        map(p, s, Some(&pr), (0., 0.), w, h, true, under)
    }
    if f.segments {
        room_names(p, s, &pr);
    }
    // A solid renderer drew the trail, the rays and the robot with depth.
    if !f.solid {
        traces(p, s, f, &pr);
    }
    dock(p, s, f.solid, &pr);
    robot(p, s, f, &pr, w, h);
    let scale_left = scale_bar(p, &pr, w, h);
    if f.map == 0 {
        map_inset(p, s, w, h);
    }
    if f.map_summary && s.map.fitted() && (f.map >= 2 || walls) {
        let beside_inset = inset(s, w, h).filter(|_| f.map == 0);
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

fn room_names(p: &mut impl Surface, s: &Session, pr: &Projection) {
    for zone in s.scene.segments.iter().flatten() {
        let (x, y) = pr.at(zone.x, zone.y, 0.);
        let width = p.width(&zone.name, 12.) + 14.;
        p.plate((x - width / 2., y - 3.), width, 21., Veil);
        p.text((x, y), &zone.name, 12., Text, 0.5)
    }
}

/// The swept floor, the scanner's rays and the trail.
fn traces(p: &mut impl Surface, s: &Session, f: SceneView, pr: &Projection) {
    let flat = |x, y| pr.at(x, y, 0.);
    if f.coverage {
        let at = |q: [f32; 3]| pr.at(q[0] as f64, q[1] as f64, q[2] as f64);
        for (i, marks) in s.motion.marks.iter().enumerate() {
            for (a, b) in marks
                .iter()
                .zip(marks.iter().skip(1))
                .filter(|(_, b)| b.join != 0)
            {
                if i == 0 && b.join & JOIN_MAIN != 0 {
                    p.polygon(&[at(a.a), at(a.b), at(b.b), at(b.a)], Sea)
                }
                if b.join & JOIN_SIDE != 0 {
                    p.line(at(a.tip), at(b.tip), Gold, 1.);
                }
            }
        }
    }
    if f.rays {
        for ray in s.active_rays() {
            let ([x, y], [a, b], d) = (ray.from, ray.to, ray.metres);
            p.line(flat(x, y), flat(a, b), Ray, 0.55);
            if d > 0. {
                p.disc(flat(a, b), 1.2, Gold)
            }
        }
    }
    if f.trail {
        for (&[x, y], &[u, v]) in s.trail.iter().zip(s.trail.iter().skip(1)) {
            p.line(flat(x, y), flat(u, v), Blue, 2.4)
        }
    }
}

fn dock(p: &mut impl Surface, s: &Session, solid: bool, pr: &Projection) {
    let flat = |x, y| pr.at(x, y, 0.);
    if let Some(q) = s.scene.dock.as_ref().filter(|v| v.len() >= 2) {
        let c = flat(q[0], q[1]);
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
            &format!("BUMP · {:.2} s", r.ns as f64 / 1e9),
            Red,
        )
    }
}

/// Returns where its plate begins.
fn scale_bar(p: &mut impl Surface, pr: &Projection, w: f64, h: f64) -> f64 {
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
    origin - 7.
}

/// The robot's own map in its corner of the scene.
fn map_inset(p: &mut impl Surface, s: &Session, w: f64, h: f64) {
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
