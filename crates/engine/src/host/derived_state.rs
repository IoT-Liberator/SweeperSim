// SPDX-License-Identifier: Apache-2.0
//! What a run adds up to, as `derived` works it out: taken in from the poses
//! and the physics steps when it is asked for.

use super::{scene_berth, scene_command, rows::{DerivedRow, PoseRow}};
use crate::{
    derived::{Berth, FloorPlan, Slip, Travel},
    library_runner::engine::SceneSpec,
    observe::readouts::Readouts,
    session::SessionConfig,
};

pub(super) struct Derived {
    spec: SceneSpec,
    radius: f64,
    berth: Option<Berth>,
    travel: Travel,
    slip: Slip,
    reachable: Vec<bool>,
    swept: Vec<Option<f64>>,
    /// Where the sweep last marked.
    marked: [f64; 2],
    covered: u64,
    row: DerivedRow,
    /// The next pose, and the worker and step of the next physics row.
    pub(super) pose_after: u64,
    steps: (u32, u64),
}

impl Derived {
    pub(super) fn new(config: &SessionConfig, robot: &str) -> Result<Self, String> {
        let command = scene_command(&config.scene.asset, &config.scene.start).map_err(|e| e.to_string())?;
        let spec = SceneSpec::parse(&command)?;
        let radius = crate::host::chosen(Some(robot))?.robot.radius;
        let floor = FloorPlan { width: spec.width, height: spec.height, cell: spec.cell, grid: spec.grid.as_bytes(), no_go: &[] };
        let reachable = floor.reachable(spec.start, radius);
        let swept = vec![None; spec.width * spec.height];
        let berth = scene_berth(&config.scene.asset, robot)?;
        let travel = Travel::from(spec.start);
        let area = |cells: u64| cells as f64 * spec.cell * spec.cell;
        let row = DerivedRow {
            reachable_m2: area(reachable.iter().filter(|cell| **cell).count() as u64),
            dock_m: -1.0,
            dock_rad: -1.0,
            ..DerivedRow::default()
        };
        Ok(Self {
            spec,
            radius,
            berth,
            travel,
            slip: Slip::default(),
            reachable,
            swept,
            marked: [f64::MAX; 2],
            covered: 0,
            row,
            pose_after: 0,
            steps: (0, 0),
        })
    }

    pub(super) fn pose(&mut self, pose: &PoseRow) {
        self.travel.to(pose.ns as f64 / 1e6, pose.x, pose.y, None);
        let Self { spec, swept, marked, reachable, covered, radius, .. } = self;
        let floor = FloorPlan { width: spec.width, height: spec.height, cell: spec.cell, grid: spec.grid.as_bytes(), no_go: &[] };
        floor.sweep(swept, marked, (pose.ns as f64 / 1e9, pose.x, pose.y), *radius, |cell| {
            *covered += u64::from(reachable[cell]);
        });
        self.row.ns = pose.ns;
        if let Some(berth) = &self.berth {
            let error = berth.error([pose.x, pose.y, pose.yaw]);
            (self.row.dock_m, self.row.dock_rad) = (error.distance_m, error.heading_error_rad);
        }
    }

    /// Take in the physics steps so far and give the row as it stands.
    pub(super) fn row(&mut self, published: &Readouts) -> DerivedRow {
        loop {
            let (run, after) = self.steps;
            let slip = &mut self.slip;
            let mut last = None;
            let (count, lost) = published.forces(run, after, 1024, |_, row| {
                slip.row(&row);
                last = Some((row.run, row.sequence));
            });
            if let Some(last) = last {
                self.steps = last;
            }
            if count < 1024 && lost == 0 {
                break;
            }
        }
        let travel = &self.travel;
        DerivedRow {
            distance_m: travel.distance_m,
            speed_m_s: travel.speed_m_s,
            top_speed_m_s: travel.top_speed_m_s,
            stationary_s: travel.stationary_s,
            slip_s: self.slip.seconds(),
            covered_m2: self.covered as f64 * self.spec.cell * self.spec.cell,
            ..self.row
        }
    }
}
