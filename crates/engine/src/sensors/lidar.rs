// SPDX-License-Identifier: Apache-2.0
//! A spinning planar scanner in a room given as a bottom-up occupancy grid,
//! with what the scene adds to it cast in three dimensions. Metres, radians,
//! +X right, +Y up, positive yaw counterclockwise. The reported pose refers
//! to the axle; the turntable axis stands wherever the robot's body puts it.
//! A ray starts at the emitting lens, which sits `Sensor::lens` away from
//! that axis on the rotating head (on the axis when the model has no such
//! offset).

use crate::scene::geometry_files::{Ground, GroundSpec};
use sweepersim_error::{Context, Error};
mod beam;
mod casting;
mod cover;
mod finish;
pub(crate) use finish::{Answer, GLASS};
mod furnishings;
mod glass;
mod placement;
mod sensor;
mod sight;
use super::noise::gaussian;
mod spindle;
pub use beam::Beam;
pub(crate) use cover::Cover;
pub use glass::Bend;
pub use sensor::{RangeNoise, Sensor, DEFAULT_PHASE};
pub(crate) use spindle::*;
use std::{f64::consts::TAU, sync::Arc};

/// The seed of the range noise, before the session's is mixed in.
const SEED: u64 = 0x1D5;
/// Which stream of random values a draw belongs to.
const RAY: u64 = 0;
const TURN: u64 = 1;

/// The scanner's turntable as the board drives it: whether its motor is
/// powered and how fast it turns. A ray source without one sweeps at the
/// sensor's nominal rate; see [`Lidar::set_table`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Table {
    pub driven: bool,
    pub rpm: f64,
    /// For a module that counts its angles from where it was supplied: the
    /// board tick at which the head was at a bin, and that bin. Without it
    /// the head stands wherever it has turned to.
    pub start: Option<(u64, u64)>,
}

impl Table {
    /// Samples per tick at this speed, for a frame of `bins` samples. A
    /// stopped table, driven or not, takes none.
    fn rate(&self, bins: u64) -> f64 {
        if self.rpm.is_finite() && self.rpm > 0.0 {
            self.rpm / 60.0 * bins as f64 / crate::tick::PER_SECOND as f64
        } else {
            0.0
        }
    }
}

/// Where the scanner's turntable points: see [`Lidar::head`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Head {
    /// Bearing from the robot's heading, radians, and speed in rpm.
    pub angle: f64,
    pub rpm: f64,
    pub spinning: bool,
    /// Position among the samples, 0 up to `bins`.
    pub bin: f64,
    pub bins: u64,
}

/// Where the robot stands at one instant, in world coordinates.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Placement {
    /// Axle midpoint on the floor and heading, `[x, y, yaw]`.
    pub axle: [f64; 3],
    /// The scanner's turntable axis projected on the floor, and the
    /// heading of the scanner's zero direction.
    pub scanner: [f64; 3],
    /// World height of the turntable axis at the optical plane, m, and the
    /// body's roll and pitch, rad. They raise and tilt the beam where the scene gives
    /// heights: a mesh, dock or soft scene, a wide beam or a pane.
    pub scanner_z: f64,
    pub tilt: [f64; 2],
}

impl Placement {
    /// A robot standing level, its turntable `forward` ahead of the axle.
    pub fn level(axle: [f64; 3], forward: f64) -> Self {
        let [x, y, yaw] = axle;
        let (s, c) = yaw.sin_cos();
        Self {
            axle,
            scanner: [x + forward * c, y + forward * s, yaw],
            ..Self::default()
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ray {
    pub tick: u64,
    pub bin: u64,
    /// Where the light left the lens and where it ended, in the map: x, y and
    /// height. In a scene that is a grid alone the beam is level.
    pub origin: [f64; 3],
    pub end: [f64; 3],
    pub distance: f64,
    /// Where `end` is only the reading: the path panes gave the light.
    pub bend: Bend,
    /// The cover interrupted transmission or reception. The LDS wire
    /// adapter distinguishes these samples from ordinary missing echoes.
    pub(crate) blocked: bool,
}

#[derive(Clone)]
pub struct Lidar {
    /// A fault: the scanner turns and no echo comes back.
    pub(crate) dark: bool,
    width: usize,
    height: usize,
    cell: f64,
    grid: Box<[u8]>,
    start: [f64; 3],
    epoch: u64,
    tick: u64,
    /// Axle and scanner at `tick`, map coordinates.
    pose: [f64; 3],
    scanner: [f64; 3],
    total: u64,
    delta: Vec<Ray>,
    initial: bool,
    sensor: Sensor,
    seed: u64,
    cap: Cover,
    /// What the scanner makes of the scene's finishes.
    answers: Arc<[Answer]>,
    /// The turntable as the board drives it, once it has said.
    table: Option<Table>,
    /// Samples the turntable has turned through, fractions included. Only
    /// kept while there is a table.
    turn: f64,
    /// The geometry the scene names beside the grid, the map height of
    /// world z = 0 (the mesh floor under the robot when the scene was
    /// attached), and the placement at `tick`.
    ground: Option<Arc<Ground>>,
    ground_z: f64,
    pub(crate) dock: Option<crate::dock::Dock>,
    pub(crate) furnishings: Vec<crate::physics::soft::Spec>,
    pub(crate) skins: Vec<crate::physics::soft::Skin>,
    before: Vec<crate::physics::soft::Skin>,
    skin_start: u64,
    placed: Placement,
}

impl Lidar {
    pub fn new(
        width: usize,
        height: usize,
        cell: f64,
        grid: &str,
        start: [f64; 3],
        tick: u64,
        pose: [f64; 3],
    ) -> Result<Self, Error> {
        if width == 0 || height == 0 || width.checked_mul(height) != Some(grid.len()) {
            return Err(Error::fault(
                "LiDAR grid dimensions do not match its cell count",
            ));
        }
        if !grid
            .bytes()
            .all(|c| matches!(c, b'#' | b'?' | b'.' | b'A'..=b'J'))
        {
            return Err(Error::fault("Unknown LiDAR grid symbol"));
        }
        if cell <= 0.0 || !cell.is_finite() || !start.into_iter().chain(pose).all(f64::is_finite) {
            return Err(Error::fault("Invalid LiDAR resolution or pose"));
        }
        let at = Placement::level(pose, Sensor::REFERENCE.forward);
        Ok(Self {
            width,
            height,
            cell,
            grid: grid.as_bytes().into(),
            start,
            epoch: tick,
            tick,
            pose: map_pose(start, at.axle),
            scanner: map_pose(start, at.scanner),
            total: 0,
            delta: Vec::new(),
            initial: true,
            sensor: Sensor::REFERENCE,
            seed: SEED,
            cap: Cover::default(),
            answers: Arc::default(),
            table: None,
            turn: 0.0,
            dark: false,
            ground: None,
            ground_z: 0.0,
            dock: None,
            furnishings: Vec::new(),
            skins: Vec::new(),
            before: Vec::new(),
            skin_start: 0,
            placed: at,
        })
    }

    #[cfg(test)]
    pub fn with_ground(self, spec: &GroundSpec) -> Result<Self, Error> {
        self.with_ground_for(spec, crate::description::s50())
    }

    /// Load the geometry `spec` names. With a mesh, world z = 0 is the
    /// highest floor of its floor layer under the axle where the robot
    /// stands now. A spec that names nothing leaves the grid scene as it is.
    pub(crate) fn with_ground_for(
        mut self,
        spec: &GroundSpec,
        robot: &crate::description::Robot,
    ) -> Result<Self, Error> {
        self.cap.clone_from(&robot.cap);
        self.answers = robot.finishes.as_slice().into();
        if spec.is_empty() {
            return Ok(self);
        }
        let ground = Ground::load_for(
            spec,
            self.width,
            self.height,
            self.cell,
            &self.grid_text()?,
            self.start,
            robot,
        )?;
        let mut scan = self.attach_ground(ground)?;
        scan.dock = crate::dock::Dock::load_for(spec, scan.world_in_map(), robot)?;
        if let Some(path) = &spec.soft {
            scan.furnishings = crate::physics::soft::load(path)?;
            scan.check_furnishings()
                .context(format!("soft {}", path.display()))?;
            scan.skins = scan
                .furnishings
                .iter()
                .map(crate::physics::soft::Skin::rest)
                .collect();
        }
        Ok(scan)
    }

    /// [`Self::with_ground`] with the geometry already loaded.
    pub(crate) fn attach_ground(mut self, ground: Option<Arc<Ground>>) -> Result<Self, Error> {
        if let Some(mesh) = ground.as_ref().and_then(|g| g.mesh.as_ref()) {
            let [x, y, _] = self.pose;
            self.ground_z = mesh.floor_height(x, y).ok_or_else(|| {
                Error::fault(format!(
                    "the mesh has no floor under the robot at x {x:.3} y {y:.3}"
                ))
            })?;
        }
        self.ground = ground;
        Ok(self)
    }

    fn grid_text(&self) -> Result<String, Error> {
        String::from_utf8(self.grid.to_vec()).map_err(|_| Error::fault("LiDAR grid is not text"))
    }

    /// The relief the scene names, if any.
    pub(crate) fn relief(&self) -> Option<Arc<crate::scene::floor_relief::Surface>> {
        self.ground.as_ref().and_then(|g| g.relief.clone())
    }

    /// The mesh's floor triangles with a surface of their own and their
    /// friction (see [`Ground::region_friction`]); empty without regions.
    pub(crate) fn region_friction(&self) -> Vec<(u32, f64)> {
        self.ground
            .as_ref()
            .map_or_else(Vec::new, |g| g.region_friction())
    }

    /// The scene's mesh and the pose that carries its map frame into the
    /// world frame.
    pub(crate) fn mesh_frame(
        &self,
    ) -> Option<(
        Arc<crate::scene::mesh::MeshScene>,
        rapier3d_f64::prelude::Pose,
    )> {
        let mesh = self.ground.as_ref()?.mesh.clone()?;
        Some((mesh, self.world_in_map().inverse()))
    }

    pub(crate) fn world_in_map(&self) -> rapier3d_f64::prelude::Pose {
        use rapier3d_f64::prelude::{Pose, Rotation, Vector};
        let [x, y, yaw] = self.start;
        Pose::from_parts(
            Vector::new(x, y, self.ground_z),
            Rotation::from_rotation_z(yaw),
        )
    }

    /// Fit a robot's scanner. Until the robot's body places it, the
    /// turntable stands level `sensor.forward` ahead of the axle.
    pub fn with_sensor(mut self, sensor: Sensor) -> Self {
        let [x, y, yaw] = self.pose;
        let (s, c) = yaw.sin_cos();
        self.scanner = [x + sensor.forward * c, y + sensor.forward * s, yaw];
        self.sensor = sensor;
        self
    }

    /// From the scanner's clock on, take samples as the turntable turns:
    /// its angle advances by `rpm` and a sample is taken at the tick it
    /// crosses a bin boundary, at 300 rpm every 40,000 ticks. A table that
    /// does not turn takes none. A change of speed counts from the clock,
    /// so a caller flushes to the instant of the change first. Without a
    /// table the scanner sweeps at the sensor's nominal rate from the
    /// epoch; once there is one, there is no way back.
    pub fn set_table(&mut self, table: Table) {
        if self.table.is_none() {
            // Keep the angle where the nominal sweep has it.
            let before = self.epoch + self.sensor.due(self.total);
            let gap = self.sensor.due(self.total + 1) - self.sensor.due(self.total);
            let into = self.tick.saturating_sub(before) as f64;
            self.turn = self.total as f64 + if gap == 0 { 0.0 } else { into / gap as f64 };
        }
        if let Some((since, bin)) = table.start {
            let bins = self.sensor.bins;
            let head = (bin as f64 + table.rate(bins) * self.tick.saturating_sub(since) as f64)
                % bins as f64;
            // The samples already taken stay counted: the head's place is
            // the next one onwards with this bin.
            let ahead = (head - self.turn).rem_euclid(bins as f64);
            self.turn += ahead;
            self.total = self.turn as u64;
        }
        self.table = Some(table);
    }

    /// Map height of the floor the robot started on (world z = 0).
    pub(crate) fn floor_z(&self) -> f64 {
        self.ground_z
    }

    /// A pose in the world frame of the physics, in the frame of the scene
    /// (the one `pose` and the rays are in).
    pub(crate) fn to_scene(&self, world: [f64; 3]) -> [f64; 3] {
        map_pose(self.start, world)
    }

    /// Where the turntable points at the scanner's clock, as a bearing from
    /// the robot's heading between two samples interpolated, its speed in
    /// rpm and whether it turns. None for a robot without a scanner. Reads
    /// state only.
    pub(crate) fn head(&self) -> Option<Head> {
        if !self.sensor.enabled || self.sensor.bins == 0 {
            return None;
        }
        let bins = self.sensor.bins;
        // Samples the head has turned through; sample n is taken as it
        // reaches n + 1.
        let turn = match self.table {
            Some(_) => self.turn,
            None => {
                let before = self.epoch + self.sensor.due(self.total);
                let gap = self.sensor.due(self.total + 1) - self.sensor.due(self.total);
                let into = self.tick.saturating_sub(before) as f64;
                self.total as f64 + if gap == 0 { 0.0 } else { into / gap as f64 }
            }
        };
        let at = (turn - 1.0).rem_euclid(bins as f64);
        let bin = (at.floor() as u64).min(bins - 1);
        let (spin, next) = (self.spin(), (bin + 1) % bins);
        let first = self.sensor.beam_angle_at(0.0, bin, spin);
        let step = self.sensor.beam_angle_at(0.0, next, spin) - first;
        let step = crate::derived::wrap(step);
        Some(Head {
            angle: first + (at - bin as f64) * step,
            rpm: spin * 60.0 / TAU,
            spinning: spin > 0.0,
            bin: at,
            bins,
        })
    }

    /// Put the robot where its body is now, without advancing the clock.
    pub(crate) fn place(&mut self, at: Placement) {
        self.placed = at;
        self.pose = map_pose(self.start, at.axle);
        self.scanner = map_pose(self.start, at.scanner);
    }

    /// The floor plan as `scene::build` takes it: width and height in
    /// cells, cell size, the cells bottom-up, and the map pose of the world
    /// origin.
    pub(crate) fn plan(&self) -> (usize, usize, f64, &[u8], [f64; 3]) {
        (self.width, self.height, self.cell, &self.grid, self.start)
    }

    fn tile(&self, x: isize, y: isize) -> u8 {
        if (x as usize) < self.width && (y as usize) < self.height {
            self.grid[y as usize * self.width + x as usize]
        } else {
            b'?'
        }
    }

    /// Rotation rate of the head, rad/s, as the sector timing sees it.
    fn spin(&self) -> f64 {
        match self.table {
            Some(table) => table.rpm.max(0.0) * TAU / 60.0,
            None => self.sensor.hz * TAU,
        }
    }

    fn blocked(&self, bin: u64) -> bool {
        self.cap.outgoing(bin, &self.sensor, self.spin())
    }

    /// The sample of the bin whose beam points nearest to the heading, from
    /// where the robot stands now.
    #[cfg(test)]
    pub(crate) fn ahead(&self) -> Ray {
        let off = |bin: u64| {
            let a = self.sensor.beam_angle_at(0.0, bin, self.spin());
            crate::derived::wrap(a)
        };
        let bin = (0..self.sensor.bins)
            .min_by(|&a, &b| off(a).abs().total_cmp(&off(b).abs()))
            .unwrap_or(0);
        self.sample(self.tick, bin, self.scanner, &self.placed)
    }

    /// The range noise of a session's seed, from now on.
    pub(crate) fn reseed(&mut self, mix: u64) {
        self.seed = SEED ^ mix;
    }

    /// The `n`th sample as the scanner reports it: [`Self::sample`], the true
    /// range, with what a finish makes of it and the noise of that sample and
    /// of its turn.
    fn measure(&self, n: u64, tick: u64, scanner: [f64; 3], at: &Placement) -> Ray {
        let mut ray = self.sample(tick, n % self.sensor.bins, scanner, at);
        self.apply_finish(&mut ray, n);
        let RangeNoise { ray: each, turn } = self.sensor.noise;
        if ray.distance == 0.0 || self.sensor.noise == RangeNoise::default() {
            return ray;
        }
        let d = ray.distance;
        let error = (each[0] + each[1] * d) * gaussian(self.seed, RAY, n, 0)
            + (turn[0] + turn[1] * d) * gaussian(self.seed, TURN, n / self.sensor.bins, 0);
        self.reread(&mut ray, d + error);
        ray
    }

    /// Move the echo of `ray` to `read` m, within the scanner's range.
    fn reread(&self, ray: &mut Ray, read: f64) {
        let d = ray.distance;
        let read = read.clamp(self.sensor.range_min, self.sensor.range);
        let turns = ray.bend.turns as usize;
        if turns > 0 {
            // The true end of a mirrored way moves along its last leg.
            let (from, to) = (ray.bend.places[turns - 1], ray.bend.places[turns]);
            let leg = (0..3)
                .map(|i| (to[i] - from[i]).powi(2))
                .sum::<f64>()
                .sqrt();
            if leg > 0.0 {
                ray.bend.places[turns] =
                    std::array::from_fn(|i| to[i] + (to[i] - from[i]) * (read - d) / leg);
            }
        }
        ray.end = std::array::from_fn(|i| ray.origin[i] + (ray.end[i] - ray.origin[i]) * read / d);
        ray.distance = read;
    }

    fn mesh(&self) -> Option<&crate::scene::mesh::MeshScene> {
        self.ground.as_ref()?.mesh.as_deref()
    }

    /// The inverse of [`Self::to_scene`].
    pub(crate) fn to_world(&self, [x, y, yaw]: [f64; 3]) -> [f64; 3] {
        let [sx, sy, turn] = self.start;
        let (s, c) = turn.sin_cos();
        let (dx, dy) = (x - sx, y - sy);
        [c * dx + s * dy, -s * dx + c * dy, yaw - turn]
    }

    /// Take every sample due up to and including `now`, each from where
    /// `at` puts the robot at that sample's own deadline. The headings that
    /// `at` gives are continuous, not wrapped.
    pub fn advance(&mut self, now: u64, at: impl Fn(u64) -> Placement) {
        if now <= self.tick {
            return;
        }
        match self.table {
            None => self.sweep(now, &at),
            Some(table) => self.follow(now, table, &at),
        }
        self.tick = now;
        self.place(at(now));
    }

    /// The nominal sweep from the epoch.
    fn sweep(&mut self, now: u64, at: &impl Fn(u64) -> Placement) {
        while self.sensor.enabled {
            let tick = self.epoch + self.sensor.due(self.total + 1);
            if tick > now {
                break;
            }
            let sample = at(tick);
            let scanner = map_pose(self.start, sample.scanner);
            let ray = self.measure(self.total, tick, scanner, &sample);
            self.delta.push(ray);
            self.total += 1;
        }
    }

    /// The turntable's own sweep from the clock to `now` at its speed.
    fn follow(&mut self, now: u64, table: Table, at: &impl Fn(u64) -> Placement) {
        let rate = table.rate(self.sensor.bins);
        if rate == 0.0 {
            return;
        }
        while self.sensor.enabled {
            let wait = ((self.total + 1) as f64 - self.turn) / rate;
            let tick = ((self.tick as f64 + wait).round() as u64).max(self.tick);
            if tick > now {
                break;
            }
            let sample = at(tick);
            let scanner = map_pose(self.start, sample.scanner);
            let ray = self.measure(self.total, tick, scanner, &sample);
            self.delta.push(ray);
            self.total += 1;
        }
        self.turn += rate * (now - self.tick) as f64;
    }

    /// Samples actually acquired, independent of any consumer draining rays.
    pub(crate) fn sample_count(&self) -> u64 {
        self.total
    }

    pub fn clear_delta(&mut self) {
        self.initial = false;
        self.delta.clear();
    }

    /// Transfer the acquired rays without changing the scanner clock or phase.
    pub(crate) fn take_delta(&mut self) -> ([f64; 3], Vec<Ray>) {
        self.initial = false;
        (self.pose, std::mem::take(&mut self.delta))
    }

    /// A frozen full circle, for a turntable at a standstill and only until the
    /// scan is first cleared. This leaves the acquisition phase and total
    /// unchanged.
    pub(crate) fn preview_rays(&self) -> Vec<Ray> {
        let bins = self.sensor.bins * u64::from(self.sensor.enabled && self.initial);
        // The samples the next turn would begin with.
        let next = self.total.next_multiple_of(self.sensor.bins);
        (0..bins)
            .map(|bin| self.measure(next + bin, self.tick, self.scanner, &self.placed))
            .collect()
    }

    pub(crate) fn hz(&self) -> f64 {
        self.sensor.hz
    }

    /// The samples since the scan was last cleared.
    pub(crate) fn delta(&self) -> &[Ray] {
        &self.delta
    }
}

fn map_pose([x, y, yaw]: [f64; 3], [u, v, angle]: [f64; 3]) -> [f64; 3] {
    let (s, c) = yaw.sin_cos();
    [x + c * u - s * v, y + s * u + c * v, yaw + angle]
}

#[cfg(test)]
mod tests;
