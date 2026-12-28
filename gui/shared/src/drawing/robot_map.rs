// SPDX-License-Identifier: Apache-2.0
//! The robot's own map: alone, laid over the scene, and beside it.
use super::{cells, Ink::*, Surface, P};
use crate::{
    scene_view::{Projection, SceneView},
    strings as s, Session,
};
use sweepersim_engine::host::{MAP_EMPTY, MAP_NONE, MAP_UNREADABLE};

pub(super) fn map(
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
            match m.head.status {
                _ if !s.parts.robot_map => s::map_no_linux(),
                _ if m.revision == 0 => s::map_waiting(),
                MAP_NONE => s::map_not_created(),
                MAP_EMPTY => s::map_empty(),
                MAP_UNREADABLE if m.head.why.starts_with(b"size\0") => {
                    s::map_cannot_read(&s::map_reason_size())
                }
                _ => s::map_waiting(),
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
}

/// The figures of the robot's map along the bottom of a wide enough drawing,
/// from `left`; a line higher where they would not end before `right`.
pub(super) fn summary(p: &mut impl Surface, s: &Session, left: f64, right: f64, w: f64, h: f64) {
    if w <= 400. || s.map.is_empty() {
        return;
    }
    let text = s.scope_summary(false);
    let width = p.width(&text, 12.) + 14.;
    let lift = if left + width < right { 32. } else { 58. };
    p.plate((left, h - lift), width, 25., Overlay);
    p.label(left + 7., h - lift + 5., &text, Text)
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
        map(p, s, None, (0., 0.), w, h, false, None);
        return summary(p, s, 16., w, w, h);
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
        map(p, s, Some(&pr), (0., 0.), w, h, true, None);
        summary(p, s, 16., w, w, h)
    } else {
        p.paragraph(w / 2., h / 2. - 8., w - 16., &s.map.unfitted(), Muted)
    }
}
