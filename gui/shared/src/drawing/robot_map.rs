// SPDX-License-Identifier: Apache-2.0
//! The robot's own map: alone, laid over the scene, and beside it.
use super::{
    cells,
    Ink::{self, *},
    Surface, P,
};
use crate::{
    reference::Reference,
    scene_view::{Projection, SceneView},
    strings as s, Session,
};

/// How the map's cells are painted.
#[derive(Clone, Copy, PartialEq)]
pub(super) enum Style {
    /// By itself: walls, floor and rooms.
    Own,
    /// Over the live scene: the walls only.
    Walls,
    /// Over the scene in the comparison: walls, and free floor as a wash.
    Laid,
}

pub(super) fn map(
    p: &mut impl Surface,
    s: &Session,
    projection: Option<&Projection>,
    (left, top): P,
    w: f64,
    h: f64,
    style: Style,
    // A disc of the scene, centre and radius, that the map is not drawn on.
    under: Option<(P, f64)>,
) {
    let m = &s.map;
    if let Some(state) = s.map_state() {
        let middle = (left + w / 2., top + h / 2. - 16.);
        p.paragraph(middle.0, middle.1, w - 16., &state, Muted);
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
        |v| match (style, v) {
            (Style::Own, 1) => Some(Text),
            (_, 1) => Some(Blue),
            (Style::Own, 2) => Some(Sea),
            (Style::Own, 8..) => Some(Room(v - 7)),
            (Style::Laid, 2) => Some(Wash),
            (Style::Laid, 8..) => Some(RoomWash(v - 7)),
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
    let text = s.map_window_summary(false);
    let width = p.width(&text, 12.) + 14.;
    let lift = if left + width < right { 32. } else { 58. };
    p.plate((left, h - lift), width, 25., Overlay);
    p.label(left + 7., h - lift + 5., &text, Text)
}

/// Where the card of the robot's map lies in a scene of this size.
pub fn inset(s: &Session, f: SceneView, w: f64, h: f64) -> Option<(f64, f64, f64, f64)> {
    (s.parts.robot_map && w > 535. && h > 310.).then(|| {
        let width = (w * 0.29).clamp(190., 268.);
        let height = if f.map_collapsed {
            32.
        } else if s.map.is_empty() {
            96.
        } else {
            (h * 0.46).min(250.)
        };
        (14., h - height - 14., width, height)
    })
}

/// The three maps side by side, as on macOS: 0 the scene with the true path,
/// 1 the robot's own map turned as it lies in the scene, 2 that map laid over
/// the scene. All three at one scale.
pub fn compare(p: &mut impl Surface, s: &Session, pane: usize, w: f64, h: f64) {
    if h < 40. || w < 40. {
        return;
    }
    p.rect((0., 0.), w, h, Backdrop);
    let flat_view = SceneView {
        map: 1,
        ..Default::default()
    };
    let pr = Projection::new(s, flat_view, w, h);
    let flat = |x, y| pr.at(x, y, 0.);
    if pane == 1 {
        if !s.map.fitted() || s.map.is_empty() {
            return map(p, s, None, (0., 0.), w, h, Style::Own, None);
        }
        let head = &s.map.head;
        let (x, y) = s
            .map
            .corner(f64::from(head.width) / 2., f64::from(head.height) / 2.);
        let (x, y) = s.map.place(x, y);
        let (x, y) = flat(x, y);
        let centred = SceneView {
            pan: (w / 2. - x, h / 2. - y),
            ..flat_view
        };
        let pr = Projection::new(s, centred, w, h);
        return map(p, s, Some(&pr), (0., 0.), w, h, Style::Own, None);
    }
    let (a, b) = s.scene.extent();
    p.polygon(
        &[flat(0., 0.), flat(a, 0.), flat(a, b), flat(0., b)],
        Ground,
    );
    let wall = if pane == 0 { Text } else { Edge };
    // A scene drawn from a mesh is compared with the ideal scan of it.
    match (&s.scene.mesh, &s.reference) {
        (Some(_), Reference::Ready(scan)) => cells(
            p,
            &scan.cells,
            scan.width,
            |x, y| flat(x * scan.cell, y * scan.cell),
            |v| (v == 1).then_some(wall),
        ),
        (Some(_), Reference::Unavailable(why)) => p.paragraph(w / 2., 12., w - 16., why, Red),
        (Some(_), _) => p.paragraph(w / 2., 12., w - 16., &s::map_computing(), Muted),
        (None, _) => cells(
            p,
            s.scene.grid.as_bytes(),
            s.scene.width,
            |x, y| flat(x * s.scene.cell, y * s.scene.cell),
            |v| (v == b'#').then_some(wall),
        ),
    }
    if pane == 2 && s.map.fitted() {
        map(p, s, Some(&pr), (0., 0.), w, h, Style::Laid, None)
    }
    for (&[x, y], &[u, v]) in s.trail.iter().zip(s.trail.iter().skip(1)) {
        p.line(flat(x, y), flat(u, v), Green, 2.)
    }
    if pane == 0 {
        p.disc(flat(s.live.pose[0], s.live.pose[1]), 4., Green)
    } else if !s.map.fitted() {
        p.paragraph(w / 2., h / 2. - 8., w - 16., &s.map_alignment(), Muted)
    }
}

/// The marks of the comparison, each with its words, on as many lines as the
/// drawing's width needs.
pub fn compare_legend(p: &mut impl Surface, s: &Session, w: f64, _h: f64) {
    let mut marks = vec![
        (s::map_true_path(), Mark::Line(Green, 3.)),
        (s::map_believed_path(), Mark::Line(Blue, 1.5)),
        (s::map_walls(), Mark::Square(Blue)),
        (s::map_free_space(), Mark::Square(Wash)),
    ];
    if !s.map.labels.is_empty() {
        marks.push((s::map_rooms(), Mark::Rooms));
    }
    let (mut x, mut y) = (0., 4.);
    for (words, mark) in marks {
        let wide = 30. + p.width(&words, 12.);
        if x > 0. && x + wide > w {
            (x, y) = (0., y + 20.);
        }
        match mark {
            Mark::Line(ink, width) => p.line((x, y + 8.), (x + 22., y + 8.), ink, width),
            Mark::Square(ink) => p.rect((x + 4., y + 2.), 13., 12., ink),
            Mark::Rooms => {
                for i in 0..3 {
                    p.rect((x + 1. + 7. * f64::from(i), y + 2.), 6., 12., Room(i + 1))
                }
            }
        }
        p.text((x + 28., y), &words, 12., Text, 0.);
        x += wide + 18.;
    }
}

enum Mark {
    Line(Ink, f64),
    Square(Ink),
    Rooms,
}
