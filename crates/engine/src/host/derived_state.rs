// SPDX-License-Identifier: Apache-2.0
//! What a run adds up to, as `derived` works it out. The poses are summed by
//! the run as they come ([`Driven`]), so that no reader loses any; what only
//! the reading needs of the scene is made when somebody asks ([`Derived`]).

use super::{rows::DerivedRow, scene_berth, scene_command};
use crate::{
    derived::{Berth, FloorPlan, Slip, Travel},
    scene::command::SceneSpec,
    session::SessionConfig,
};
use sweepersim_error::Error;

/// The sums over the true poses of a run.
pub(crate) struct Driven {
    width: usize,
    height: usize,
    cell: f64,
    radius: f64,
    travel: Travel,
    swept: Vec<Option<f64>>,
    /// Where the sweep last marked.
    marked: [f64; 2],
    /// Cells swept since they were last taken: each cell once.
    new: Vec<usize>,
    /// The latest pose: virtual time in nanoseconds, x, y and heading.
    pose: Option<(u64, [f64; 3])>,
}

impl Driven {
    pub(crate) fn new(spec: &SceneSpec, radius: f64) -> Self {
        Self {
            width: spec.width,
            height: spec.height,
            cell: spec.cell,
            radius,
            travel: Travel::from(spec.start),
            swept: vec![None; spec.width * spec.height],
            marked: [f64::MAX; 2],
            new: Vec::new(),
            pose: None,
        }
    }

    pub(crate) fn to(&mut self, ns: u64, [x, y, yaw]: [f64; 3]) {
        self.travel.to(ns as f64 / 1e6, x, y, None);
        let floor = FloorPlan {
            width: self.width,
            height: self.height,
            cell: self.cell,
            grid: &[],
            no_go: &[],
        };
        let new = &mut self.new;
        floor.sweep(
            &mut self.swept,
            &mut self.marked,
            (ns as f64 / 1e9, x, y),
            self.radius,
            |cell| new.push(cell),
        );
        self.pose = Some((ns, [x, y, yaw]));
    }

    /// The robot is put at `(x, y)`, which it did not drive to.
    pub(crate) fn place(&mut self, x: f64, y: f64) {
        self.travel.place(x, y);
    }
}

pub(super) struct Derived {
    berth: Option<Berth>,
    reachable: Vec<bool>,
    covered: u64,
    cell_m2: f64,
}

impl Derived {
    pub(super) fn new(config: &SessionConfig, robot: &str) -> Result<Self, Error> {
        let command = scene_command(&config.scene.asset, &config.scene.start)
            .map_err(|e| Error::fault(e.to_string()).caused_by(e))?;
        let spec = SceneSpec::parse(&command)?;
        let radius = crate::host::chosen(Some(robot))?.robot.radius;
        let floor = FloorPlan {
            width: spec.width,
            height: spec.height,
            cell: spec.cell,
            grid: spec.grid.as_bytes(),
            no_go: &[],
        };
        Ok(Self {
            berth: scene_berth(&config.scene.asset, robot)?,
            reachable: floor.reachable(spec.start, radius),
            covered: 0,
            cell_m2: spec.cell * spec.cell,
        })
    }

    /// The row as `driven` and the `slipped` steps of the physics stand.
    pub(super) fn row(&mut self, driven: &mut Driven, slipped: u64) -> DerivedRow {
        self.covered += driven
            .new
            .drain(..)
            .filter(|&cell| self.reachable[cell])
            .count() as u64;
        let dock = self
            .berth
            .zip(driven.pose)
            .map(|(berth, (_, pose))| berth.error(pose));
        let travel = &driven.travel;
        DerivedRow {
            ns: driven.pose.map_or(0, |(ns, _)| ns),
            distance_m: travel.distance_m,
            speed_m_s: travel.speed_m_s,
            top_speed_m_s: travel.top_speed_m_s,
            stationary_s: travel.stationary_s,
            slip_s: Slip::of(slipped).seconds(),
            covered_m2: self.covered as f64 * self.cell_m2,
            reachable_m2: self.reachable.iter().filter(|cell| **cell).count() as f64 * self.cell_m2,
            dock_m: dock.as_ref().map_or(-1.0, |dock| dock.distance_m),
            dock_rad: dock.as_ref().map_or(-1.0, |dock| dock.heading_error_rad),
        }
    }
}
