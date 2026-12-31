// SPDX-License-Identifier: Apache-2.0
//! The robot's motion as the views keep it: the physics steps, and the floor its
//! brushes have swept.
use crate::{brush_floor::BrushFloor, geometry::Geometry};
use std::collections::VecDeque;
use sweepersim_engine::{
    host::PhysicsRow,
    view::{PhysicsV1, Stats, Sweep, View},
};

/// The brush marks of one side, and where they stand among all of them.
#[derive(Default)]
struct Layer {
    revision: u64,
    first: u64,
    end: u64,
}

#[derive(Default)]
pub struct Motion {
    view: View,
    /// The newest step.
    pub latest: PhysicsRow,
    /// Left, right.
    pub marks: [VecDeque<Sweep>; 2],
    /// The same floor as triangles, kept for the whole run.
    pub floor: BrushFloor,
    layers: [Layer; 2],
}

impl Motion {
    /// The motion of the robot drawn as `geometry` says, whose brushes paint
    /// the floor.
    pub(crate) fn of(geometry: &Geometry) -> Self {
        let mut motion = Self::default();
        motion.view.fit(geometry.main_brush, &geometry.side_brushes);
        motion
    }

    pub(crate) fn take(&mut self, rows: &[PhysicsRow]) {
        self.view.push_rows(rows);
        if let Some(row) = self.view.cursor(u64::MAX) {
            self.latest = row;
        }
    }

    /// Where the robot stands, which the brushes sweep as it moves on.
    pub(crate) fn observe(&mut self, seconds: f64, [x, y, yaw]: [f64; 3], pose: [f64; 3]) {
        self.view.observe(seconds, x, y, yaw, pose);
        self.floor.take(&self.view);
    }

    /// The view itself, for the reading functions of view.h.
    pub fn view(&mut self) -> &mut View {
        &mut self.view
    }

    pub fn stats(&self) -> Stats {
        self.view.stats()
    }

    /// The newest step at or before the MCU tick.
    pub fn cursor(&self, tick: u64) -> PhysicsRow {
        self.view.cursor(tick).unwrap_or_default()
    }

    /// The steps between two MCU ticks.
    pub fn steps(&self, start: u64, end: u64) -> impl Iterator<Item = &PhysicsV1> {
        self.view.steps(start, end)
    }

    /// Bring the brush marks up to the MCU tick.
    pub fn coverage(&mut self, tick: u64) {
        self.floor.upto = tick;
        for side in 0..2 {
            let (range, _) = self.view.sweeps(tick, side as u32, u64::MAX);
            let old = &self.layers[side];
            let layer = &mut self.marks[side];
            if old.revision != range.revision || range.first > old.end || range.end < old.end {
                layer.clear();
            } else if range.first > old.first {
                layer.drain(0..((range.first - old.first) as usize).min(layer.len()));
            }
            let (_, new) = self
                .view
                .sweeps(tick, side as u32, range.first + layer.len() as u64);
            layer.extend(new);
            self.layers[side] = Layer {
                revision: range.revision,
                first: range.first,
                end: range.end,
            };
        }
    }

    pub fn clear_coverage(&mut self) {
        self.view.clear_coverage();
        self.floor.take(&self.view);
    }
}
