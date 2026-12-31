// SPDX-License-Identifier: Apache-2.0
//! Where the K10+'s navigation program holds the robot to be, in the frame of
//! its map, read like the grid: from memory the guest goes on writing.
//!
//! The program keeps a description of a square map: the side in metres, twice
//! (f32), the side in cells of 5 cm, twice (u32), and behind them x and y (m)
//! and the heading (rad) of the robot (f32). It begins at a 4-byte boundary.
//! That form alone is looked for, within one page of memory.

use super::map::{Ram, CELL_M, PAGE, SETTLE};
use crate::robot_classes::library_map;
use std::{f64::consts::PI, sync::atomic::Ordering::Relaxed};

/// x and y in m, heading in rad.
pub(super) type Pose = [f64; 3];

/// The description's 4-byte words.
const WORDS: u64 = 7;
/// The sides taken for a map's.
const SIDE_M: std::ops::RangeInclusive<f32> = 5.0..=200.0;
/// Descriptions followed in one search.
const MOST: usize = 16;
/// Reads that show no change before the description is searched for again: the
/// one held may be a left-over.
const UNCHANGED: u32 = 50;
/// Reads left out after a search that found none.
const PAUSE: u32 = 4;
/// What the believed and the true robot may differ by in one step, before the
/// program is taken to have placed itself anew.
const JUMP_M: f64 = 0.3;
const JUMP_RAD: f64 = 0.8;
/// Less than this is standing still.
const STILL_M: f64 = 0.02;
const STILL_RAD: f64 = 0.05;

fn half(ram: &Ram, index: u64) -> Option<u32> {
    let word = ram.get(usize::try_from(index / 2).ok()?)?.load(Relaxed);
    Some((word >> (index % 2 * 32)) as u32)
}

/// The pose in the description at the physical address `at`.
fn parse(ram: &Ram, at: u64) -> Option<Pose> {
    if at % PAGE > PAGE - WORDS * 4 {
        return None;
    }
    let word = |i| half(ram, at / 4 + i);
    let (side, cells) = (word(0)?, word(2)?);
    let metres = f32::from_bits(side);
    let square = word(1)? == side
        && word(3)? == cells
        && SIDE_M.contains(&metres)
        && (f64::from(cells) * CELL_M - f64::from(metres)).abs() < 1e-3;
    if !square {
        return None;
    }
    let pose = [word(4)?, word(5)?, word(6)?].map(|v| f64::from(f32::from_bits(v)));
    let [x, y, heading] = pose;
    let inside =
        x.abs() <= f64::from(metres) && y.abs() <= f64::from(metres) && heading.abs() <= PI + 0.01;
    inside.then_some(pose)
}

/// The addresses of the descriptions in memory.
fn search(ram: &Ram) -> Vec<u64> {
    let mut found = Vec::new();
    for (index, pair) in ram.windows(2).enumerate() {
        let (first, second) = (pair[0].load(Relaxed), pair[1].load(Relaxed));
        // The two sides are looked at first: almost nothing passes them.
        for (at, sides_alike) in [
            (0, first as u32 == (first >> 32) as u32),
            (4, (first >> 32) as u32 == second as u32),
        ] {
            let at = index as u64 * 8 + at;
            if sides_alike && found.len() < MOST && parse(ram, at).is_some() {
                found.push(at);
            }
        }
    }
    found
}

/// The pose of the description at `at`, read twice alike.
fn twice(ram: &Ram, at: u64) -> Option<Pose> {
    let pose = parse(ram, at)?;
    std::thread::sleep(SETTLE);
    (parse(ram, at) == Some(pose)).then_some(pose)
}

/// Finds the pose again and again: first where it was last, else anywhere.
#[derive(Default)]
pub(super) struct Finder {
    at: Option<u64>,
    last: Option<Pose>,
    unchanged: u32,
    pause: u32,
}

impl Finder {
    /// The pose now; `Some(None)` where memory holds no description. `None`
    /// when what it holds cannot be trusted: keep the last one.
    pub(super) fn read(&mut self, ram: &Ram) -> Option<Option<Pose>> {
        if self.unchanged >= UNCHANGED {
            (self.at, self.unchanged) = (None, 0);
        }
        if self.at.is_some_and(|at| parse(ram, at).is_none()) {
            self.at = None;
        }
        if self.at.is_none() {
            if self.pause > 0 {
                self.pause -= 1;
                return None;
            }
            let found = search(ram);
            let Some(&first) = found.first() else {
                self.pause = PAUSE;
                return Some(None);
            };
            // Two that disagree: which is the program's cannot be told.
            if found.iter().any(|&at| parse(ram, at) != parse(ram, first)) {
                self.pause = PAUSE;
                return None;
            }
            self.at = Some(first);
        }
        let pose = twice(ram, self.at?)?;
        self.unchanged = if self.last == Some(pose) {
            self.unchanged + 1
        } else {
            0
        };
        self.last = Some(pose);
        Some(Some(pose))
    }
}

fn turn(from: f64, to: f64) -> f64 {
    crate::derived::wrap(to - from)
}

fn way(from: Pose, to: Pose) -> f64 {
    (to[0] - from[0]).hypot(to[1] - from[1])
}

/// What one pose adds to what is known.
pub(super) struct Step {
    /// The program placed itself anew: what was fitted says nothing of it.
    pub restarted: bool,
    /// The pose and the path, where the robot moved.
    pub moved: Option<(Pose, Vec<[f64; 2]>)>,
}

/// The believed poses in their order, against the true ones.
#[derive(Default)]
pub(super) struct Track {
    /// The believed and the true pose of the read before.
    before: Option<(Pose, Pose)>,
    told: Option<Pose>,
    path: Vec<[f64; 2]>,
}

impl Track {
    pub(super) fn take(&mut self, believed: Pose, truth: Pose) -> Step {
        // Both move by the same way and turn, however the frames lie.
        let restarted = self.before.is_some_and(|(b, t)| {
            (way(b, believed) - way(t, truth)).abs() > JUMP_M
                || turn(turn(b[2], t[2]), turn(believed[2], truth[2])).abs() > JUMP_RAD
        });
        self.before = Some((believed, truth));
        if restarted {
            (self.told, self.path) = (None, Vec::new());
        }
        let still = self.told.is_some_and(|told| {
            way(told, believed) < STILL_M && turn(told[2], believed[2]).abs() < STILL_RAD
        });
        let moved = (!still).then(|| {
            self.told = Some(believed);
            library_map::drive(&mut self.path, [believed[0], believed[1]]);
            (believed, self.path.clone())
        });
        Step { restarted, moved }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicU64;

    fn ram() -> Vec<AtomicU64> {
        (0..4 * PAGE / 8).map(|_| AtomicU64::new(0)).collect()
    }

    fn put(ram: &Ram, at: u64, word: u32) {
        let (held, shift) = (&ram[(at / 8) as usize], at % 8 * 8);
        let kept = held.load(Relaxed) & !(u64::from(u32::MAX) << shift);
        held.store(kept | u64::from(word) << shift, Relaxed);
    }

    fn describe(ram: &Ram, at: u64, side: f32, cells: u32, pose: [f32; 3]) {
        let [x, y, heading] = pose.map(f32::to_bits);
        for (i, word) in [side.to_bits(), side.to_bits(), cells, cells, x, y, heading]
            .into_iter()
            .enumerate()
        {
            put(ram, at + i as u64 * 4, word);
        }
    }

    #[test]
    fn a_description_is_found_at_any_4_byte_boundary_and_followed() {
        for at in [PAGE, PAGE + 0x4c] {
            let ram = ram();
            describe(&ram, at, 40.0, 800, [1.5, -0.5, 3.0]);
            let mut finder = Finder::default();
            assert_eq!(finder.read(&ram), Some(Some([1.5, -0.5, 3.0])));
            describe(&ram, at, 40.0, 800, [1.75, -0.5, -3.0]);
            assert_eq!(finder.read(&ram), Some(Some([1.75, -0.5, -3.0])));
            // Gone from there, and written elsewhere.
            describe(&ram, at, 0.0, 0, [0.0; 3]);
            describe(&ram, at + PAGE, 40.0, 800, [2.0, 0.0, 0.0]);
            assert_eq!(finder.read(&ram), Some(Some([2.0, 0.0, 0.0])));
        }
    }

    #[test]
    fn what_has_not_the_form_is_no_description() {
        let ram = ram();
        // Not as many cells as the side asks for, a pose outside the map, a
        // heading of no circle, a description over two pages.
        describe(&ram, 0x100, 40.0, 700, [0.0; 3]);
        describe(&ram, 0x200, 40.0, 800, [41.0, 0.0, 0.0]);
        describe(&ram, 0x300, 40.0, 800, [0.0, 0.0, 4.0]);
        describe(&ram, 0x400, 40.0, 800, [f32::NAN, 0.0, 0.0]);
        describe(&ram, PAGE - 8, 40.0, 800, [0.0; 3]);
        let mut finder = Finder::default();
        assert_eq!(finder.read(&ram), Some(None));
        assert_eq!(finder.read(&ram[..0]), None);
    }

    #[test]
    fn a_left_over_that_disagrees_is_not_trusted_until_it_is_gone() {
        let ram = ram();
        describe(&ram, 0x100, 40.0, 800, [0.0; 3]);
        describe(&ram, PAGE, 40.0, 800, [1.0, 0.0, 0.0]);
        let mut finder = Finder::default();
        assert_eq!(finder.read(&ram), None);
        describe(&ram, 0x100, 0.0, 0, [0.0; 3]);
        let found = (0..=PAUSE).find_map(|_| finder.read(&ram));
        assert_eq!(found, Some(Some([1.0, 0.0, 0.0])));
    }

    #[test]
    fn a_pose_that_stays_is_searched_for_again() {
        let ram = ram();
        describe(&ram, 0x100, 40.0, 800, [0.0; 3]);
        let mut finder = Finder::default();
        for _ in 0..=UNCHANGED {
            finder.read(&ram);
        }
        // Another, where the program now writes: the two disagree.
        describe(&ram, PAGE, 40.0, 800, [1.0, 0.0, 0.0]);
        assert_eq!(finder.read(&ram), None);
    }

    /// The true robot, seen from a believed frame turned by a quarter.
    fn believed([x, y, heading]: Pose) -> Pose {
        [y - 2.0, 1.0 - x, turn(PI / 2.0, heading)]
    }

    #[test]
    fn a_robot_that_drives_is_not_placed_anew() {
        let mut track = Track::default();
        for step in 0..20 {
            let truth = [
                1.0 + f64::from(step) * 0.1,
                1.0,
                3.0 + f64::from(step) * 0.05,
            ];
            let told = track.take(believed(truth), truth);
            assert!(!told.restarted);
            assert_eq!(
                told.moved.map(|(_, path)| path.len()),
                Some(step as usize + 1)
            );
        }
        let truth = [2.9, 1.0, 3.95];
        assert!(track.take(believed(truth), truth).moved.is_none());
    }

    #[test]
    fn a_jump_of_the_believed_or_the_true_robot_begins_anew() {
        let start = [1.0, 1.0, 0.0];
        for (believed_then, truth_then) in [
            // Another map, the robot where it was.
            ([0.0, 0.0, 0.0], start),
            // Carried away.
            (believed(start), [2.0, 1.0, 0.0]),
            // The frame turned about the robot.
            ([believed(start)[0], believed(start)[1], 0.0], start),
        ] {
            let mut track = Track::default();
            track.take(believed(start), start);
            track.take(believed([1.1, 1.0, 0.0]), [1.1, 1.0, 0.0]);
            track.take(believed(start), start);
            let step = track.take(believed_then, truth_then);
            assert!(step.restarted);
            assert_eq!(
                step.moved.unwrap().1,
                [[believed_then[0], believed_then[1]]]
            );
        }
    }
}
