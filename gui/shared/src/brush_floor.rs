// SPDX-License-Identifier: Apache-2.0
//! The floor the brushes have swept, as triangles that are kept: a new mark
//! adds to them and nothing is made again, so that a picture costs no more the
//! longer the run is. What lies where the floor is painted already is left out,
//! so that what is held is bounded by the floor. Nothing in them depends on the
//! view: the renderer's shader moves a corner by `out` times the layer's
//! `grow`, which gives an arc its width and the band its soft edges, and takes
//! `fade` times the square of `out` from the opacity.
use crate::{choices::brushes, chunks::Chunks, drawing::Ink, HZ};
use std::collections::{HashMap, HashSet};
use sweepersim_engine::view::{Sweep, View, BLADES, JOIN_MAIN, JOIN_SIDE};

/// The corners of a chunk: whole quads, so that no triangle lies across two.
pub const CHUNK: usize = 6 * 1024;
/// An end of the main brush or a blade's tip moves this far, m, before it gets
/// its next quad: marks follow each other much closer.
const BAND_STEP: f64 = 0.01;
const ARC_STEP: f64 = 0.01;
/// Over the height of passage, so that the relief of a rug does not break
/// through; as in the macOS app.
const BAND_LIFT: f32 = 0.005;
const ARC_LIFT: f32 = 0.006;
/// A quad of the band is left out where its every cell of this size is
/// painted.
const BAND_CELL: f64 = 0.005;
/// Ink this much older than an arc, in engine ticks, is another arc's.
const OLDER: u64 = HZ as u64 / 10;

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Corner {
    pub at: [f32; 3],
    pub out: [f32; 2],
}

/// Corners of triangles, and the tick of the mark that made each quad.
#[derive(Default)]
struct Quads {
    corners: Chunks<Corner, CHUNK>,
    ticks: Vec<u64>,
}

/// How a renderer draws one of the floor's three lists, in this order.
pub struct Layer<'a> {
    pub corners: &'a Chunks<Corner, CHUNK>,
    /// The first of the corners, those up to the tick that is looked at.
    pub shown: usize,
    pub colour: [f32; 4],
    pub grow: f32,
    pub fade: f32,
    /// See-through: each pixel once, so that passes do not pile up.
    pub once: bool,
}

pub struct BrushFloor {
    /// The band's body, its soft edges and the side brushes' arcs.
    quads: [Quads; 3],
    /// The first mark not yet taken, of which revision.
    next: u64,
    revision: u64,
    /// The last mark of each side.
    last: [Option<Sweep>; 2],
    /// Where the band has got to while its next quad is not due.
    band: Option<Sweep>,
    /// The same for each side's blades.
    tips: [[Option<[f32; 3]>; BLADES]; 2],
    painted: HashSet<[i32; 2]>,
    /// The tick of the first arc in each cell.
    inked: HashMap<[i32; 2], u64>,
    /// The tick that is looked at.
    pub(crate) upto: u64,
}

impl Default for BrushFloor {
    fn default() -> Self {
        Self {
            quads: Default::default(),
            next: 0,
            revision: 0,
            last: [None; 2],
            band: None,
            tips: Default::default(),
            painted: HashSet::new(),
            inked: HashMap::new(),
            upto: u64::MAX,
        }
    }
}

impl BrushFloor {
    /// Take the marks the view has gained. Marks it has let go stay on the
    /// floor; a view whose coverage was cleared clears it.
    pub(crate) fn take(&mut self, view: &View) {
        let (mut range, mut left) = view.sweeps(u64::MAX, 0, self.next);
        if range.revision != self.revision {
            *self = Self {
                revision: range.revision,
                upto: self.upto,
                ..Self::default()
            };
            (range, left) = view.sweeps(u64::MAX, 0, 0);
        }
        // Marks that were let go before they were seen: nothing joins the next.
        if range.first > self.next {
            (self.last, self.band, self.tips) = Default::default();
        }
        let (_, right) = view.sweeps(u64::MAX, 1, self.next);
        self.next = range.end;
        for (i, mark) in left.into_iter().enumerate() {
            self.add(0, mark);
            if let Some(&mark) = right.get(i) {
                self.add(1, mark);
            }
        }
    }

    /// The mark `b` of the brushes of `side`.
    fn add(&mut self, side: usize, b: Sweep) {
        let Some(a) = self.last[side].replace(b) else {
            return;
        };
        // The second side has the main brush of the first.
        if side == 0 {
            if b.join & JOIN_MAIN != 0 {
                let from = self.band.take().unwrap_or(a);
                if apart(from.a, b.a).max(apart(from.b, b.b)) >= BAND_STEP {
                    self.sweep(from, b, b.tick);
                } else {
                    self.band = Some(from);
                }
            } else if let Some(from) = self.band.take() {
                self.sweep(from, a, b.tick);
            }
        }
        for i in 0..b.blades as usize {
            if b.join & JOIN_SIDE != 0 {
                let from = self.tips[side][i].take().unwrap_or(a.tips[i]);
                if apart(from, b.tips[i]) >= ARC_STEP {
                    self.arc(from, b.tips[i], b.tick);
                } else {
                    self.tips[side][i] = Some(from);
                }
            } else if let Some(from) = self.tips[side][i].take() {
                self.arc(from, a.tips[i], b.tick);
            }
        }
    }

    /// The main brush's band from where it was at `from` to where it is at `to`.
    fn sweep(&mut self, from: Sweep, to: Sweep, tick: u64) {
        let [a0, a1, b0, b1] = [from.a, from.b, to.a, to.b].map(|[x, y, z]| [x, y, z + BAND_LIFT]);
        if !self.paint([a0, a1, b1, b0]) {
            return;
        }
        let inner = |at| Corner { at, out: [0.; 2] };
        self.quad(0, [a0, a1, b1, b0].map(inner), tick);
        // Each long edge fades away from the other.
        for (from, to, other) in [(a0, b0, a1), (a1, b1, a0)] {
            let outer = |at: [f32; 3]| {
                let (x, y) = (from[0] - other[0], from[1] - other[1]);
                let length = x.hypot(y).max(f32::MIN_POSITIVE);
                Corner {
                    at,
                    out: [x / length, y / length],
                }
            };
            self.quad(1, [inner(from), inner(to), outer(to), outer(from)], tick);
        }
    }

    /// Whether the band's quad has a cell that is not painted yet, or none at
    /// all; its cells are painted.
    fn paint(&mut self, quad: [[f32; 3]; 4]) -> bool {
        let xy = quad.map(|[x, y, _]| [f64::from(x) / BAND_CELL, f64::from(y) / BAND_CELL]);
        let [first, last] = [f64::min, f64::max]
            .map(|pick| [0, 1].map(|i| xy.iter().map(|p| p[i]).reduce(pick).expect("four") as i32));
        let (mut any, mut new) = (false, false);
        for i in first[0] - 1..=last[0] {
            for j in first[1] - 1..=last[1] {
                let (x, y) = (f64::from(i) + 0.5, f64::from(j) + 0.5);
                // Even-odd: on a pivot the ends cross.
                let inside = (0..4).filter(|&k| {
                    let (u, v) = (xy[k], xy[(k + 1) % 4]);
                    (u[1] > y) != (v[1] > y)
                        && u[0] + (y - u[1]) / (v[1] - u[1]) * (v[0] - u[0]) > x
                });
                if inside.count() % 2 == 1 {
                    any = true;
                    new |= self.painted.insert([i, j]);
                }
            }
        }
        new || !any
    }

    /// A piece of a blade's arc, left out where an older one already is.
    fn arc(&mut self, from: [f32; 3], to: [f32; 3], tick: u64) {
        let length = apart(from, to) as f32;
        if length < 1e-6 {
            return;
        }
        let middle = std::array::from_fn(|i| (from[i] + to[i]) / 2.);
        if self.inked_before(middle, tick) && self.inked_before(to, tick) {
            return;
        }
        let pieces = (length / brushes().arc_spacing as f32).ceil();
        for i in 0..=pieces as u32 {
            let part = i as f32 / pieces;
            let p = std::array::from_fn(|k| from[k] + (to[k] - from[k]) * part);
            self.inked.entry(ink_cell(p)).or_insert(tick);
        }
        let across = [(from[1] - to[1]) / length, (to[0] - from[0]) / length];
        let corner = |[x, y, z]: [f32; 3], sign: f32| Corner {
            at: [x, y, z + ARC_LIFT],
            out: across.map(|v| sign * v),
        };
        let quad = [
            corner(from, 1.),
            corner(to, 1.),
            corner(to, -1.),
            corner(from, -1.),
        ];
        self.quad(2, quad, tick);
    }

    /// Whether an arc drawn well before `tick` is at `p`: the next pieces of
    /// the same arc meet their own ink.
    fn inked_before(&self, p: [f32; 3], tick: u64) -> bool {
        self.inked
            .get(&ink_cell(p))
            .is_some_and(|&first| tick.saturating_sub(first) > OLDER)
    }

    fn quad(&mut self, list: usize, [a, b, c, d]: [Corner; 4], tick: u64) {
        self.quads[list].corners.extend(&[a, b, c, a, c, d]);
        self.quads[list].ticks.push(tick);
    }

    /// The three layers, `px` metres being one pixel: the main brush's two and
    /// the side brushes', each empty while its brush is not shown. They lie on
    /// a scene's mesh, which is light in both appearances: so are the colours
    /// those for a light floor.
    pub fn layers(&self, px: f64, [main, side]: [bool; 2]) -> [Layer<'_>; 3] {
        let ink = |ink: Ink, opacity| {
            let [r, g, b] = ink.rgb(false).map(|v| f32::from(v) / 255.);
            [r, g, b, opacity]
        };
        let px = px as f32;
        let style = brushes();
        let band = ink(Ink::BrushBand, style.band_opacity);
        let styles = [
            (band, 0., 0., true),
            (band, px, 1., true),
            (
                ink(Ink::BrushArc, style.arc_opacity),
                px.max(style.arc_width as f32) / 2.,
                0.,
                false,
            ),
        ];
        std::array::from_fn(|i| {
            let (colour, grow, fade, once) = styles[i];
            let Quads { corners, ticks } = &self.quads[i];
            let wanted = if i < 2 { main } else { side };
            let upto = 6 * ticks.partition_point(|&tick| tick <= self.upto);
            Layer {
                corners,
                shown: if wanted { upto } else { 0 },
                colour,
                grow,
                fade,
                once,
            }
        })
    }
}

fn ink_cell(p: [f32; 3]) -> [i32; 2] {
    let spacing = brushes().arc_spacing;
    [p[0], p[1]].map(|v| (f64::from(v) / spacing).floor() as i32)
}

/// How far apart two places are on the floor.
fn apart(a: [f32; 3], b: [f32; 3]) -> f64 {
    f64::from((a[0] - b[0]).hypot(a[1] - b[1]))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::Motion;
    use sweepersim_engine::host::PhysicsRow;

    /// A mark of a robot at `x` going ahead, with three blades.
    fn mark(x: f32, tick: u64, join: u32) -> Sweep {
        let mut mark = Sweep::default();
        (mark.a, mark.b) = ([x, 0.1, 0.], [x, -0.1, 0.]);
        (mark.tick, mark.join, mark.blades) = (tick, join, 3);
        mark.tips[..3].copy_from_slice(&[[x, 1., 0.], [x, 2., 0.], [x, 3., 0.]]);
        mark
    }

    fn corners(floor: &BrushFloor, i: usize) -> Vec<Corner> {
        floor.quads[i].corners.parts.concat()
    }

    fn millimetres(v: f32) -> i32 {
        (v * 1000.).round() as i32
    }

    const BOTH: u32 = JOIN_MAIN | JOIN_SIDE;

    #[test]
    fn each_brush_has_its_own_layer_of_the_floor() {
        let mut floor = BrushFloor::default();
        for (i, join) in [0, BOTH, BOTH].into_iter().enumerate() {
            floor.add(0, mark(0.1 * i as f32, i as u64, join));
        }
        let shown = |main, side| floor.layers(0.01, [main, side]).map(|l| l.shown > 0);
        assert_eq!(shown(true, false), [true, true, false]);
        assert_eq!(shown(false, true), [false, false, true]);
    }

    #[test]
    fn a_band_with_soft_edges_and_an_arc_for_every_blade() {
        let mut floor = BrushFloor::default();
        for (i, join) in [0, BOTH, BOTH].into_iter().enumerate() {
            floor.add(0, mark(0.1 * i as f32, i as u64, join));
        }
        // Two steps: a quad of the body, two of the edges, three arcs.
        let [body, edges, arcs] = [0, 1, 2].map(|i| corners(&floor, i));
        assert_eq!((body.len(), edges.len(), arcs.len()), (12, 24, 36));
        assert!(body
            .iter()
            .all(|c| c.out == [0.; 2] && c.at[1].abs() == 0.1));
        // The edges go out from the band's long edges.
        assert!(
            edges
                .iter()
                .all(|c| c.at[1].abs() == 0.1
                    && (c.out == [0.; 2] || c.out == [0., c.at[1].signum()]))
        );
        // An arc's corners go to both sides of its line.
        assert!(arcs.iter().all(|c| c.out[0] == 0. && c.out[1].abs() == 1.));
        assert!(body.iter().all(|c| c.at[2] == BAND_LIFT));
        assert!(arcs.iter().all(|c| c.at[2] == ARC_LIFT));
        let [band, edge, arc] = floor.layers(0.01, [true; 2]);
        let style = brushes();
        assert_eq!(
            (band.colour[3], band.once, edge.fade),
            (style.band_opacity, true, 1.)
        );
        assert_eq!((edge.grow, arc.grow, arc.once), (0.01, 0.005, false));
        assert_eq!(
            floor.layers(0.001, [true; 2])[2].grow,
            style.arc_width as f32 / 2.
        );
        assert_eq!(arc.shown, 36);
    }

    #[test]
    fn marks_close_together_share_a_quad_of_the_band() {
        let mut floor = BrushFloor::default();
        // Ten marks 3 mm apart: a quad where 12 and 24 mm are reached, and the
        // rest when the brush stops.
        for i in 0..10 {
            floor.add(0, mark(0.003 * i as f32, i, JOIN_MAIN));
        }
        assert_eq!(corners(&floor, 0).len(), 2 * 6);
        floor.add(0, mark(1., 10, 0));
        let mut far: Vec<i32> = corners(&floor, 0)
            .iter()
            .map(|c| millimetres(c.at[0]))
            .collect();
        far.sort_unstable();
        far.dedup();
        assert_eq!(far, [0, 12, 24, 27]);
    }

    #[test]
    fn what_is_painted_already_is_not_painted_again() {
        let mut floor = BrushFloor::default();
        // Forth, and a second later back over the same floor.
        for (i, x) in [0., 0.1, 0.2, 0.1].into_iter().enumerate() {
            floor.add(0, mark(x, i as u64 * HZ as u64, BOTH));
        }
        let [body, _, arcs] = [0, 1, 2].map(|i| corners(&floor, i).len());
        assert_eq!((body, arcs), (2 * 6, 2 * 3 * 6));
    }

    #[test]
    fn a_look_back_shows_what_was_there() {
        let mut floor = BrushFloor::default();
        for i in 0..3 {
            floor.add(0, mark(0.1 * i as f32, 10 * i, BOTH));
        }
        floor.upto = 10;
        let shown = floor.layers(0.001, [true; 2]).map(|layer| layer.shown);
        assert_eq!(shown, [6, 12, 18]);
    }

    /// Feeds `floor` the marks of a robot that drives lanes 0.2 m apart over
    /// 4 m x 3 m at 0.25 m/s, each round a little aside, from the thirtieth of
    /// a second `from` to `to`.
    fn drive(motion: &mut Motion, model: u32, from: u64, to: u64) {
        for n in from..to {
            let s = n as f64 / 30. * 0.25;
            let round = (s / 60.).floor();
            let i = ((s - round * 60.) / 4.).floor();
            let along = s - round * 60. - i * 4.;
            let back = i as u64 % 2 == 1;
            let pose = [
                if back { 4. - along } else { along },
                i * 0.2 + (round * 0.037) % 0.2,
                if back { std::f64::consts::PI } else { 0. },
            ];
            // Both brush motors driven.
            let row = PhysicsRow {
                ns: (n + 1) * 1_000_000_000 / 30,
                sequence: n + 1,
                model,
                flags: 1 << 7 | 1 << 8,
                ..Default::default()
            };
            motion.take(&[row]);
            motion.observe(n as f64 / 30., pose, [0.; 3]);
        }
    }

    #[test]
    fn the_floor_keeps_what_the_view_lets_go_until_coverage_is_cleared() {
        let mut motion = Motion::default();
        // Longer than the view holds its marks.
        drive(&mut motion, 1, 0, 25 * 1800);
        let floor = &motion.floor;
        assert!(floor.quads[2].ticks[0] < HZ as u64);
        let began = floor.quads[2].corners.began;
        motion.clear_coverage();
        assert!(motion.floor.quads.iter().all(|q| q.corners.is_empty()));
        assert_ne!(motion.floor.quads[2].corners.began, began);
    }

    #[test]
    fn a_long_run_costs_a_picture_no_more_than_a_short_one() {
        for robot in sweepersim_robot_catalog::ROBOTS {
            let (mut motion, mut at) = (Motion::default(), 0);
            let mut until = |minute| {
                drive(&mut motion, robot.id, at * 1800, minute * 1800);
                at = minute;
                let [body, edges, arcs] = [0, 1, 2].map(|i| motion.floor.quads[i].corners.len());
                [body + edges, arcs]
            };
            let [first, late, later] = [0, 20, 40].map(|minute| {
                let before = until(minute);
                let after = until(minute + 1);
                [after[0] - before[0], after[1] - before[1]]
            });
            // Once the floor is painted the band adds next to nothing and the
            // arcs less than at first: what is made and uploaded for a picture
            // does not grow with the run.
            assert!(
                50 * late[0] < first[0] && 50 * later[0] < first[0],
                "{}: {first:?} {late:?} {later:?}",
                robot.name
            );
            assert!(late[1] < first[1] && later[1] < first[1]);
        }
    }
}
