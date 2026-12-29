// SPDX-License-Identifier: Apache-2.0
//! Independent planar LDS on a bottom-up occupancy grid. Metres, radians,
//! +X right, +Y up, positive yaw counterclockwise. The reported pose refers
//! to the axle; the turntable axis stands wherever the robot's body puts it.
//! A ray starts at the emitting lens, which sits `Sensor::lens` away from
//! that axis on the rotating head (on the axis when the model has no such
//! offset).

use crate::scene::geometry_files::{Ground, GroundSpec};
mod beam;
mod glass;
use super::noise::gaussian;
mod spindle;
pub(crate) use spindle::*;
pub use beam::Beam;
pub use glass::Bend;
use std::{f64::consts::TAU, sync::Arc};

/// The angle, clockwise, from the scanner's zero direction (the robot's
/// heading) to bin 0: 98.4 degrees, in radians. An assumed value for the
/// S50's laser convention (interoperability analysis), not measured.
pub const PHASE: f64 = 98.4_f64.to_radians();

/// Geometry and timing of one robot's scanner.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sensor {
    /// A robot without a scanner still uses the grid as its floor plan.
    pub enabled: bool,
    /// Optical origin ahead of the axle midpoint, m.
    pub forward: f64,
    /// Farthest and nearest distance that yields an echo, m.
    pub range: f64,
    pub range_min: f64,
    /// Rotations per second and samples per rotation.
    pub hz: f64,
    pub bins: u64,
    /// The emitting lens on the rotating head: its distance from the
    /// turntable axis in metres, and the angle in radians by which the
    /// direction from the axis to the lens is turned off the direction
    /// opposite to the beam, towards the side the head turns to (clockwise).
    /// Zero radius puts the lens on the axis.
    pub lens: [f64; 2],
    /// Time in seconds the robot's software assumes between two steps
    /// within a sector of a frame (interoperability analysis). Zero applies no sector timing.
    pub sector_time: f64,
    /// The width of the laser's beam. None: a line.
    pub beam: Option<Beam>,
    /// Zero: the ranges are exact.
    pub noise: RangeNoise,
}

/// The scanner's range error: two gaussian parts, each a standard deviation
/// of `[at no distance, for each metre of distance]`, in metres.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RangeNoise {
    /// Drawn for every ray.
    pub ray: [f64; 2],
    /// Drawn once a turn and shared by all its rays.
    pub turn: [f64; 2],
}

/// The seed of the range noise, before the session's is mixed in.
const SEED: u64 = 0x1D5;
/// Which stream of random values a draw belongs to.
const RAY: u64 = 0;
const TURN: u64 = 1;

impl Sensor {
    /// The geometry used until a robot's own scanner is attached.
    pub const REFERENCE: Self = Self {
        enabled: true,
        forward: 0.031,
        range: 6.0,
        range_min: 0.0,
        hz: 5.0,
        bins: 360,
        lens: [0.0; 2],
        sector_time: 0.0,
        beam: None,
        noise: RangeNoise { ray: [0.0; 2], turn: [0.0; 2] },
    };
    /// Board tick of sample `n` after the scene's epoch. The sample rate
    /// need not divide the board clock.
    fn due(&self, n: u64) -> u64 {
        (n as f64 * crate::tick::PER_SECOND as f64 / (self.hz * self.bins as f64)).round() as u64
    }

    /// Position of a sample within its sector of the frame, as the robot
    /// software's angle correction counts it (interoperability analysis): sectors of 12 samples from sample 30 to
    /// 353, of 18 across the wrap. Only the 360-sample frame has them; with
    /// any other `bins` the result is 0. [`Sensor::beam_angle`] multiplies
    /// it by the per-step correction when `sector_time` is not 0.
    pub fn sector_step(&self, bin: u64) -> u64 {
        if self.bins != 360 {
            0
        } else if (30..354).contains(&bin) {
            (bin - 6) % 12
        } else {
            (bin + 6) % 360 % 18
        }
    }

    /// Direction of the beam for `bin`, in radians, relative to the
    /// scanner's zero direction (the robot's heading): counterclockwise
    /// positive, so the values are negative and decrease with `bin`, since
    /// the head turns clockwise. It is `-PHASE - TAU * bin / bins`, plus,
    /// when `sector_time` is not 0, `sector_step(bin) * (TAU / bins - spin *
    /// sector_time)`; that term vanishes when `sector_time` is 0. `spin` is
    /// the head's rotation rate in rad/s (rpm * TAU / 60, where the
    /// packet's speed field is rpm * 64). Not wrapped.
    ///
    /// To get the beam's direction in the world frame use
    /// [`Sensor::beam_angle_at`], which gives exactly the angle that
    /// `Lidar` casts with; `yaw + beam_angle(..)` may differ from it by rounding
    /// (a few ulps of the angle: under 2e-15 rad for headings within a turn) because the additions come in another order.
    pub fn beam_angle(&self, bin: u64, spin: f64) -> f64 {
        self.beam_angle_at(0.0, bin, spin)
    }

    /// [`Sensor::beam_angle`] for a scanner whose zero direction points
    /// along `yaw` (counterclockwise from +X, radians): the beam's world
    /// direction, bit-identical to the one `Lidar` casts. The operations run
    /// in the order `((yaw - PHASE) - TAU * bin / bins) + sector_term`.
    pub fn beam_angle_at(&self, yaw: f64, bin: u64, spin: f64) -> f64 {
        let mut angle = yaw - PHASE - TAU * bin as f64 / self.bins as f64;
        if self.sector_time != 0.0 {
            // The robot software's per-sector correction: each step into the
            // sector turns the head by the nominal bin angle less what it
            // turns in the time that software assumes for a step.
            let step = TAU / self.bins as f64 - spin * self.sector_time;
            angle += self.sector_step(bin) as f64 * step;
        }
        angle
    }

    /// Position of the emitting lens relative to the turntable axis, for a
    /// beam travelling in direction `angle` (radians, in whatever frame the
    /// result is wanted in: pass a world-frame beam angle to get a
    /// world-frame offset). The lens lies `lens[0]` metres from the axis,
    /// `lens[1]` radians off the direction opposite to the beam, towards the
    /// side the head turns to (for a beam along +X: at `(-r cos t, -r sin
    /// t)`). `[0.0, 0.0]` when the radius is 0. Ranges are measured from this
    /// point, not from the axis.
    pub fn lens_offset(&self, angle: f64) -> [f64; 2] {
        let (dy, dx) = angle.sin_cos();
        let [radius, tilt] = self.lens;
        if radius == 0.0 {
            [0.0, 0.0]
        } else {
            let (sin, cos) = tilt.sin_cos();
            [radius * (-cos * dx + sin * dy), radius * (-cos * dy - sin * dx)]
        }
    }
}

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
    /// body's roll and pitch, rad. Only a mesh, dock or soft scene casts in 3D and
    /// reads them; the grid's rays stay in the plan.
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

/// Chassis cover data. Measured inclusive acquisition slots stay fixed as
/// speed varies. Mechanical sectors use the beam direction before world yaw,
/// positive towards +Y from +X, in radians. A sector may cross zero.
#[derive(Clone, Debug, Default)]
pub(crate) struct Cover {
    pub fixed: Vec<(u64, u64)>,
    pub posts: Vec<(f64, f64)>, // centre and half width, radians
    pub radius: f64,
    pub receiver: Option<[f64; 2]>, // metres in the head frame
}

impl Cover {
    fn shadow(&self, bearing: f64) -> bool {
        self.posts.iter().any(|&(centre, half_width)| {
            let d = (bearing - centre).rem_euclid(TAU);
            // Both edges belong to the post. Converting degrees and wrapping
            // a turn can put an exact edge a few floating-point units outside.
            let rounding = f64::EPSILON * (bearing.abs() + centre.abs() + TAU);
            d.min(TAU - d) <= half_width + rounding
        })
    }

    fn outgoing(&self, bin: u64, sensor: &Sensor, spin: f64) -> bool {
        // A combined measurement already includes both optical paths.
        if !self.fixed.is_empty() {
            return self.fixed.iter().any(|&(first, last)| {
                if first <= last { (first..=last).contains(&bin) } else { bin >= first || bin <= last }
            });
        }
        if self.posts.is_empty() { return false; }
        // In the rotating head frame TX points along +X. Its intersection
        // with the support circle is at y = TX.y on the positive half.
        let tx = sensor.lens_offset(0.);
        self.shadow(sensor.beam_angle(bin, spin) + (tx[1] / self.radius).asin())
    }

    fn returning(&self, bin: u64, sensor: &Sensor, spin: f64, distance: f64) -> bool {
        if !self.fixed.is_empty() || self.posts.is_empty() { return false; }
        let Some([x, y]) = self.receiver else { return false; };
        // Reverse the return path. P is the actual hit on the outgoing ray,
        // not an assumed far-field direction or a second range measurement.
        // Work in the head plane, before body tilt and the world's yaw.
        let [tx, ty] = sensor.lens_offset(0.);
        let (dx, dy) = (tx + distance - x, ty - y);
        let a = dx * dx + dy * dy;
        if a == 0. { return false; }
        let b = x * dx + y * dy;
        let c = x * x + y * y - self.radius * self.radius;
        let t = ((b * b - a * c).sqrt() - b) / a;
        t <= 1. && self.shadow(sensor.beam_angle(bin, spin) + (y + t * dy).atan2(x + t * dx))
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ray {
    pub tick: u64,
    pub bin: u64,
    /// Where the light left the lens and where it ended, in the map: x, y and
    /// height. A plain grid scene's beam is level.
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
    ) -> Result<Self, String> {
        if width == 0 || height == 0 || width.checked_mul(height) != Some(grid.len()) {
            return Err("LiDAR grid dimensions do not match its cell count".into());
        }
        if !grid
            .bytes()
            .all(|c| matches!(c, b'#' | b'?' | b'.' | b'A'..=b'J'))
        {
            return Err("Unknown LiDAR grid symbol".into());
        }
        if cell <= 0.0 || !cell.is_finite() || !start.into_iter().chain(pose).all(f64::is_finite) {
            return Err("Invalid LiDAR resolution or pose".into());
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

    /// Load the geometry `spec` names. With a mesh, world z = 0 is the
    /// highest floor of its floor layer under the axle where the robot
    /// stands now. A spec that names nothing leaves the grid scene as it is.
    #[cfg(test)]
    pub fn with_ground(self, spec: &GroundSpec) -> Result<Self, String> {
        self.with_ground_for(spec, crate::description::s50())
    }

    pub(crate) fn with_ground_for(mut self, spec: &GroundSpec, robot: &crate::description::Robot) -> Result<Self, String> {
        self.cap.clone_from(&robot.cap);
        if spec.is_empty() {
            return Ok(self);
        }
        let ground = Ground::load_for(spec, self.width, self.height, self.cell, &self.grid_text()?, self.start, robot)?;
        let mut scan = self.attach_ground(ground)?;
        scan.dock = crate::dock::Dock::load_for(spec, scan.world_in_map(), robot)?;
        if let Some(path) = &spec.soft {
            scan.furnishings = crate::physics::soft::load(path)?;
            scan.check_furnishings().map_err(|e| format!("soft {}: {e}", path.display()))?;
            scan.skins = scan.furnishings.iter().map(crate::physics::soft::Skin::rest).collect();
        }
        Ok(scan)
    }

    /// Match the static geometry installed by the physics worker. A mesh
    /// replaces the grid, including its invisible frame. Surface strips
    /// are in the worker's world coordinates, all other tests in map space.
    fn check_furnishings(&self) -> Result<(), String> {
        use rapier3d_f64::prelude::{Cuboid, Pose, Rotation, Vector};
        let grid = if self.mesh().is_none() {
            Some(crate::scene::grid_boxes::build(
                self.width, self.height, self.cell, &self.grid, None, crate::scene::grid_boxes::Options::default(),
            )?)
        } else {
            None
        };
        for (i, body) in self.furnishings.iter().enumerate() {
            let label = format!("<{}> #{}", body.element(), i + 1);
            for pane in self.panes() {
                let turn = Rotation::from_rotation_z(pane.yaw);
                let pose = self.world_in_map() * Pose::from_parts(Vector::from(pane.center), turn);
                if body.penetrates(&pose, &Cuboid::new(Vector::from(pane.half))) {
                    return Err(format!("{label} overlaps surface glass"));
                }
            }
            if let Some(mesh) = self.mesh() {
                body.check_mesh(mesh).map_err(|e| format!("{label} {e}"))?;
                continue;
            }
            if let Some(plan) = &grid {
                for slab in &plan.slabs {
                    if !matches!(slab.kind, crate::scene::grid_boxes::Kind::Wall | crate::scene::grid_boxes::Kind::Unknown) {
                        continue;
                    }
                    let pose = Pose::from_translation(Vector::from(slab.center));
                    if body.penetrates(&pose, &Cuboid::new(Vector::from(slab.half))) {
                        return Err(format!("{label} overlaps grid {:?}", slab.kind));
                    }
                }
                // The worker installs a single thick support block under
                // the grid. A thin per-cell slab misses a buried box.
                let floor = crate::physics::dynamics::DEFAULT_FLOOR;
                let pose = self.world_in_map() * Pose::from_translation(Vector::from(floor.center));
                if body.penetrates(&pose, &Cuboid::new(Vector::from(floor.half))) {
                    return Err(format!("{label} overlaps the grid floor"));
                }
            }
            if let Some(surface) = self.relief() {
                for ([x, y], [u, v], z) in surface.platform_bounds() {
                    let half = Vector::new(u - x, v - y, z) * 0.5;
                    let pose = Pose::from_translation(Vector::new(x, y, 0.) + half);
                    if body.penetrates(&pose, &Cuboid::new(half)) {
                        return Err(format!("{label} overlaps surface platform"));
                    }
                }
                let pose = |block: &crate::physics::dynamics::Block| {
                    self.world_in_map() * Pose::from_parts(Vector::from(block.center), Rotation::from_rotation_z(block.yaw))
                };
                for block in &surface.fixtures {
                    if body.penetrates(&pose(block), &Cuboid::new(Vector::from(block.half))) {
                        return Err(format!("{label} overlaps surface skirting"));
                    }
                }
                for &(block, run, high_right) in &surface.thresholds {
                    let threshold = block.threshold_shape(run, high_right);
                    let shape = threshold.as_ref().and_then(|s| s.as_support_map())
                        .ok_or_else(|| format!("{label} cannot check a degenerate threshold"))?;
                    if body.penetrates(&pose(&block), shape) {
                        return Err(format!("{label} overlaps surface threshold"));
                    }
                }
            }
        }
        Ok(())
    }

    /// [`Self::with_ground`] with the geometry already loaded.
    pub(crate) fn attach_ground(mut self, ground: Option<Arc<Ground>>) -> Result<Self, String> {
        if let Some(mesh) = ground.as_ref().and_then(|g| g.mesh.as_ref()) {
            let [x, y, _] = self.pose;
            self.ground_z = mesh
                .floor_height(x, y)
                .ok_or_else(|| format!("the mesh has no floor under the robot at x {x:.3} y {y:.3}"))?;
        }
        self.ground = ground;
        Ok(self)
    }

    fn grid_text(&self) -> Result<String, String> {
        String::from_utf8(self.grid.to_vec()).map_err(|_| "LiDAR grid is not text".to_string())
    }

    pub(crate) fn begin_skin_span(&mut self, start: Option<u64>) {
        if let Some(tick) = start {
            self.skin_start = tick;
            std::mem::swap(&mut self.before, &mut self.skins);
        } else {
            self.before.clear();
        }
        self.skins.clear();
    }

    /// The relief the scene names, if any.
    pub(crate) fn relief(&self) -> Option<Arc<crate::scene::floor_relief::Surface>> {
        self.ground.as_ref().and_then(|g| g.relief.clone())
    }

    /// The mesh's floor triangles with a surface of their own and their
    /// friction (see [`Ground::region_friction`]); empty without regions.
    pub(crate) fn region_friction(&self) -> Vec<(u32, f64)> {
        self.ground.as_ref().map_or_else(Vec::new, |g| g.region_friction())
    }

    /// The scene's mesh and the pose that carries its map frame into the
    /// world frame.
    pub(crate) fn mesh_frame(&self) -> Option<(Arc<crate::scene::mesh::MeshScene>, rapier3d_f64::prelude::Pose)> {
        let mesh = self.ground.as_ref()?.mesh.clone()?;
        Some((mesh, self.world_in_map().inverse()))
    }

    pub(crate) fn world_in_map(&self) -> rapier3d_f64::prelude::Pose {
        use rapier3d_f64::prelude::{Pose, Rotation, Vector};
        let [x, y, yaw] = self.start;
        Pose::from_parts(Vector::new(x, y, self.ground_z), Rotation::from_rotation_z(yaw))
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
            let head = (bin as f64 + table.rate(bins) * self.tick.saturating_sub(since) as f64) % bins as f64;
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
        let step = (step + std::f64::consts::PI).rem_euclid(TAU) - std::f64::consts::PI;
        Some(Head { angle: first + (at - bin as f64) * step, rpm: spin * 60.0 / TAU, spinning: spin > 0.0, bin: at, bins })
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

    /// Check a circular footprint centred on the world axle. The map edge,
    /// unknown cells and occupied cells exclude overlap. Tangency is allowed.
    #[cfg(test)]
    pub fn can_place(&self, pose: [f64; 3], radius: f64) -> bool {
        self.can_place_for(pose, radius, &crate::description::s50().model)
    }

    pub(crate) fn can_place_for(&self, pose: [f64; 3], radius: f64, model: &crate::description::Model) -> bool {
        let [x, y, _] = map_pose(self.start, pose);
        if let Some(dock) = &self.dock {
            // The caster rides onto the plate. Only the walls block the
            // shell, so the seated pose remains a legal placement.
            for block in &dock.walls {
                let p = block.pose.inverse_transform_point([pose[0], pose[1], 0.].into());
                let dx = p.x.abs() - block.size[0] * 0.5;
                let dy = p.y.abs() - block.size[1] * 0.5;
                if dx.max(0.).hypot(dy.max(0.)) < radius || (dx < 0. && dy < 0.) {
                    return false;
                }
            }
        }
        let band = body_band(model);
        if !self.furnishings.is_empty() {
            let z = self.mesh().and_then(|m| m.floor_height(x, y)).unwrap_or(0.);
            if self.furnishings.iter().any(|b| b.overlaps(x, y, z, band, radius)) {
                return false;
            }
        }
        if self.panes().iter().any(|p| {
            let in_band = p.center[2] - p.half[2] < band[1] && p.center[2] + p.half[2] > band[0];
            in_band && overlaps_disc(p, [pose[0], pose[1]], radius)
        }) {
            return false;
        }
        if let Some(mesh) = self.ground.as_ref().and_then(|g| g.mesh.as_ref()) {
            // The body's own volume against every layer of the mesh.
            return mesh.clear(x, y, radius, body_band(model));
        }
        // Low strips of a relief stop the body but not the laser.
        if let Some(surface) = self.ground.as_ref().and_then(|g| g.relief.as_ref()) {
            if surface.fixtures.iter().any(|strip| overlaps_disc(strip, [pose[0], pose[1]], radius)) {
                return false;
            }
        }
        if radius < 0.0
            || x - radius < 0.0
            || y - radius < 0.0
            || x + radius > self.width as f64 * self.cell
            || y + radius > self.height as f64 * self.cell
        {
            return false;
        }
        let span = |p: f64| {
            ((p - radius) / self.cell).floor() as isize
                ..=((p + radius) / self.cell).floor() as isize
        };
        for j in span(y) {
            for i in span(x) {
                if matches!(self.tile(i, j), b'#' | b'?') {
                    let left = i as f64 * self.cell;
                    let bottom = j as f64 * self.cell;
                    let dx = x - x.clamp(left, left + self.cell);
                    let dy = y - y.clamp(bottom, bottom + self.cell);
                    if radius == 0.0 || dx * dx + dy * dy < radius * radius {
                        return false;
                    }
                }
            }
        }
        true
    }

    /// DDA entry distance in metres. Only the first occupied face returns
    /// light. Unknown space terminates the visible beam without a return.
    fn cast(&self, origin: [f64; 2], dir: [f64; 2]) -> (f64, bool) {
        self.cast_until(origin, dir, self.sensor.range)
    }

    fn cast_until(&self, origin: [f64; 2], dir: [f64; 2], max: f64) -> (f64, bool) {
        let axis = |p: f64, d: f64| {
            let i = (p / self.cell).floor() as isize;
            let step = if d < 0.0 { -1 } else { 1 };
            let edge = (i as f64 + if d < 0.0 { 0.0 } else { 1.0 }) * self.cell;
            let next = if d == 0.0 {
                f64::INFINITY
            } else {
                ((edge - p) / d).max(0.0)
            };
            (i, step, next, self.cell / d.abs())
        };
        let (mut x, sx, mut tx, dx) = axis(origin[0], dir[0]);
        let (mut y, sy, mut ty, dy) = axis(origin[1], dir[1]);
        let mut entry = 0.0;
        loop {
            match self.tile(x, y) {
                b'#' => return (entry, true),
                b'?' => return (entry, false),
                _ => {}
            }
            entry = tx.min(ty);
            if entry > max {
                return (max, false);
            }
            // Cross both faces together at a shared corner, skipping cells
            // that the ideal ray only grazes at a single point.
            let boundary = entry + 8.0 * f64::EPSILON * entry.max(1.0);
            if tx <= boundary {
                x += sx;
                tx += dx;
            }
            if ty <= boundary {
                y += sy;
                ty += dy;
            }
        }
    }

    /// First dock surface along a world ray. Shared by the LDS and the
    /// wall-following sensor. The dock has the same pose as in the solver.
    pub(crate) fn dock_ray(&self, origin: [f64; 3], dir: [f64; 3], max: f64) -> Option<f64> {
        self.dock_surface(origin, dir, max).map(|(t, _)| t)
    }

    /// [`Self::dock_ray`], and whether the surface met returns a scanner's
    /// light (see `sim:echo` of a station's pieces).
    fn dock_surface(&self, origin: [f64; 3], dir: [f64; 3], max: f64) -> Option<(f64, bool)> {
        use rapier3d_f64::prelude::{Cuboid, Ray, RayCast, Vector};
        let dock = self.dock.as_ref()?;
        let ray = Ray::new(origin.into(), dir.into());
        dock.walls.iter().chain([&dock.plate]).filter_map(|b| {
            let t = Cuboid::new(Vector::from(b.size) * 0.5).cast_ray(&b.pose, &ray, max, true)?;
            Some((t, !b.dark))
        }).reduce(|near, other| if other.0 < near.0 { other } else { near })
    }

    /// Scanner and beacon sample the same moving, deforming occluders.
    fn skin_ray(&self, tick: u64, origin: [f64; 3], dir: [f64; 3], bound: f64) -> Option<f64> {
        self.skins.iter().enumerate().filter_map(|(i, skin)| {
            let from = self.before.get(i).unwrap_or(skin);
            let u = (tick.saturating_sub(self.skin_start) as f64 / crate::physics::SPAN as f64).min(1.);
            skin.ray_between(from, u, origin.into(), dir.into(), bound)
        }).reduce(f64::min)
    }

    /// Visibility between two world points at a transmitted edge. The
    /// emitter is part of the dock itself. Use the actual scene geometry
    /// between it and the receiver, independent of scanner range or spin.
    pub(crate) fn ir_clear(&self, tick: u64, from: [f64; 3], to: [f64; 3]) -> bool {
        use rapier3d_f64::prelude::{Cuboid, Pose, Ray, RayCast, Rotation, Vector};
        let map = self.world_in_map();
        let start = Vector::from(from);
        let delta = Vector::from(to) - start;
        let Some(dir) = delta.try_normalize() else { return true };
        let distance = delta.length();
        let p = map * start;
        let d = map.rotation * dir;
        if let Some(mesh) = self.mesh() {
            if mesh.ray(p.into(), d.into(), distance).is_some() {
                return false;
            }
        } else {
            let length = d.x.hypot(d.y);
            if length > 0. {
                let max = distance * length;
                let (t, _) = self.cast_until([p.x, p.y], [d.x / length, d.y / length], max);
                if t < max {
                    return false;
                }
            }
            if let Some(surface) = self.relief() {
                let ray = Ray::new(start, dir);
                let pose = |b: &crate::physics::dynamics::Block| {
                    Pose::from_parts(b.center.into(), Rotation::from_rotation_z(b.yaw))
                };
                for b in &surface.fixtures {
                    if Cuboid::new(b.half.into()).cast_ray(&pose(b), &ray, distance, true).is_some() {
                        return false;
                    }
                }
                for (b, run, high_right) in &surface.thresholds {
                    if from[2].min(to[2]) > b.center[2] + b.half[2] {
                        continue;
                    }
                    if b.threshold_shape(*run, *high_right).and_then(|shape|
                        shape.cast_ray(&pose(b), &ray, distance, true)
                    ).is_some() {
                        return false;
                    }
                }
                for ([x, y], [u, v], z) in surface.platform_bounds() {
                    let half = Vector::new(u - x, v - y, z) * 0.5;
                    let pose = Pose::from_translation(Vector::new(x, y, 0.) + half);
                    if Cuboid::new(half).cast_ray(&pose, &Ray::new(p, d), distance, true).is_some() {
                        return false;
                    }
                }
            }
        }
        self.skin_ray(tick, p.into(), d.into(), distance).is_none()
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

    /// One sample from a scanner whose turntable axis stands at
    /// `[x, y, heading]`. The beam leaves the lens (see [`Sensor::lens`]),
    /// so a target's bearing from the axis depends on its range. The echo's
    /// distance is from the lens, as the robot's software takes it.
    fn ray(&self, tick: u64, bin: u64, [x, y, yaw]: [f64; 3]) -> Ray {
        let angle = self.sensor.beam_angle_at(yaw, bin, self.spin());
        let (dy, dx) = angle.sin_cos();
        let origin = if self.sensor.lens[0] == 0.0 {
            [x, y]
        } else {
            let off = self.sensor.lens_offset(angle);
            [x + off[0], y + off[1]]
        };
        if self.blocked(bin) {
            return level(tick, bin, origin);
        }
        let (extent, hit) = self.cast(origin, [dx, dy]);
        if hit && self.cap.returning(bin, &self.sensor, self.spin(), extent) {
            return level(tick, bin, origin);
        }
        Ray {
            bend: Bend::default(),
            blocked: false,
            tick,
            bin,
            origin: [origin[0], origin[1], 0.0],
            end: [origin[0] + dx * extent, origin[1] + dy * extent, 0.0],
            distance: if hit && extent >= self.sensor.range_min { extent } else { 0.0 },
        }
    }

    /// [`Self::ray`] at the height of the lens.
    fn flat_ray(&self, tick: u64, bin: u64, scanner: [f64; 3], at: &Placement) -> Ray {
        let mut ray = self.ray(tick, bin, scanner);
        ray.origin[2] = at.scanner_z + self.ground_z;
        ray.end[2] = ray.origin[2];
        ray
    }

    /// The sample of the bin whose beam points nearest to the heading, from
    /// where the robot stands now.
    #[cfg(test)]
    pub(crate) fn ahead(&self) -> Ray {
        let off = |bin: u64| {
            let a = self.sensor.beam_angle_at(0.0, bin, self.spin());
            (a + TAU / 2.0).rem_euclid(TAU) - TAU / 2.0
        };
        let bin = (0..self.sensor.bins).min_by(|&a, &b| off(a).abs().total_cmp(&off(b).abs())).unwrap_or(0);
        self.sample(self.tick, bin, self.scanner, &self.placed)
    }

    /// The range noise of a session's seed, from now on.
    pub(crate) fn reseed(&mut self, mix: u64) {
        self.seed = SEED ^ mix;
    }

    /// The `n`th sample as the scanner reports it: [`Self::sample`], the true
    /// range, with the noise of that sample and of its turn.
    fn measure(&self, n: u64, tick: u64, scanner: [f64; 3], at: &Placement) -> Ray {
        let mut ray = self.sample(tick, n % self.sensor.bins, scanner, at);
        let RangeNoise { ray: each, turn } = self.sensor.noise;
        if ray.distance == 0.0 || self.sensor.noise == RangeNoise::default() {
            return ray;
        }
        let d = ray.distance;
        let error = (each[0] + each[1] * d) * gaussian(self.seed, RAY, n, 0)
            + (turn[0] + turn[1] * d) * gaussian(self.seed, TURN, n / self.sensor.bins, 0);
        let read = (d + error).clamp(self.sensor.range_min, self.sensor.range);
        let turns = ray.bend.turns as usize;
        if turns > 0 {
            // The true end of a mirrored way moves along its last leg.
            let (from, to) = (ray.bend.places[turns - 1], ray.bend.places[turns]);
            let leg = (0..3).map(|i| (to[i] - from[i]).powi(2)).sum::<f64>().sqrt();
            if leg > 0.0 {
                ray.bend.places[turns] = std::array::from_fn(|i| to[i] + (to[i] - from[i]) * (read - d) / leg);
            }
        }
        ray.end = std::array::from_fn(|i| ray.origin[i] + (ray.end[i] - ray.origin[i]) * read / d);
        ray.distance = read;
        ray
    }

    fn mesh(&self) -> Option<&crate::scene::mesh::MeshScene> {
        self.ground.as_ref()?.mesh.as_deref()
    }

    fn sample(&self, tick: u64, bin: u64, scanner: [f64; 3], at: &Placement) -> Ray {
        let mut ray = if self.mesh().is_none() && self.skins.is_empty() && self.dock.is_none() {
            self.flat_ray(tick, bin, scanner, at)
        } else {
            self.ray_3d(tick, bin, scanner, at)
        };
        if (self.sensor.beam.is_some() || !self.panes().is_empty()) && !self.blocked(bin) {
            self.receive(&mut ray, scanner, at);
        }
        if self.dark {
            (ray.blocked, ray.distance, ray.end, ray.bend) = (true, 0.0, ray.origin, Bend::default());
        }
        ray
    }

    /// The inverse of [`Self::to_scene`].
    pub(crate) fn to_world(&self, [x, y, yaw]: [f64; 3]) -> [f64; 3] {
        let [sx, sy, turn] = self.start;
        let (s, c) = turn.sin_cos();
        let (dx, dy) = (x - sx, y - sy);
        [c * dx + s * dy, -s * dx + c * dy, yaw - turn]
    }

    /// Where the beam of `bin` leaves the lens and where it points, in the
    /// map, as the body's roll and pitch carry the turntable. `[x, y, yaw]`
    /// is the turntable axis.
    fn aim(&self, bin: u64, [x, y, yaw]: [f64; 3], at: &Placement) -> ([f64; 3], [f64; 3]) {
        let angle = self.sensor.beam_angle_at(yaw, bin, self.spin());
        let (dy, dx) = angle.sin_cos();
        let off = self.sensor.lens_offset(angle);
        let [roll, pitch] = at.tilt;
        // The turntable's plane turned by the body's tilt about its own
        // heading: Rz(yaw) Ry(pitch) Rx(roll) Rz(-yaw), the identity when
        // level.
        let tilt = |v: [f64; 3]| -> [f64; 3] {
            if roll == 0.0 && pitch == 0.0 {
                return v;
            }
            let (sy, cy) = yaw.sin_cos();
            let (sp, cp) = pitch.sin_cos();
            let (sr, cr) = roll.sin_cos();
            let b = [cy * v[0] + sy * v[1], -sy * v[0] + cy * v[1], v[2]];
            let b = [b[0], cr * b[1] - sr * b[2], sr * b[1] + cr * b[2]];
            let b = [cp * b[0] + sp * b[2], b[1], -sp * b[0] + cp * b[2]];
            [cy * b[0] - sy * b[1], sy * b[0] + cy * b[1], b[2]]
        };
        let lens = tilt([off[0], off[1], 0.0]);
        let origin = [x + lens[0], y + lens[1], at.scanner_z + self.ground_z + lens[2]];
        (origin, tilt([dx, dy, 0.0]))
    }

    /// How far a ray goes before it meets something solid to light, at most
    /// `max`, and whether that returns light. Glass is not asked (see `glass`).
    fn first_surface(&self, tick: u64, origin: [f64; 3], dir: [f64; 3], max: f64) -> (f64, bool) {
        let (bound, rigid_hit) = if let Some(mesh) = self.mesh() {
            mesh.ray(origin, dir, max).map_or((max, false), |t| (t, true))
        } else {
            // Grid columns stop a tilted beam at the same plan position.
            // Unknown cells limit its extent but return no light.
            let scale = dir[0].hypot(dir[1]);
            if scale == 0. {
                (max, false)
            } else {
                let (d, hit) = self.cast_until([origin[0], origin[1]], [dir[0]/scale, dir[1]/scale], max);
                ((d / scale).min(max), hit && d <= max * scale)
            }
        };
        let (bound, rigid_hit) = if self.dock.is_some() {
            let world = self.world_in_map().inverse();
            let p = world * rapier3d_f64::prelude::Vector::from(origin);
            let d = world.rotation * rapier3d_f64::prelude::Vector::from(dir);
            self.dock_surface(p.into(), d.into(), bound).unwrap_or((bound, rigid_hit))
        } else {
            (bound, rigid_hit)
        };
        let soft = self.skin_ray(tick, origin, dir, bound);
        soft.map_or((bound, rigid_hit), |t| (t, true))
    }

    /// [`Self::ray`] in a scene with a mesh, a dock or soft bodies: the same
    /// bin, beam angle and lens, from the lens's position in space along the
    /// beam, against every layer of the mesh. On a level body the beam's plan
    /// direction is exactly the grid ray's. The ray reports the lens and the
    /// point hit (or the end of the range), and the distance along the beam.
    fn ray_3d(&self, tick: u64, bin: u64, scanner: [f64; 3], at: &Placement) -> Ray {
        let (origin, dir) = self.aim(bin, scanner, at);
        let covered = Ray { tick, bin, origin, end: origin, distance: 0., bend: Bend::default(), blocked: true };
        if self.blocked(bin) {
            return covered;
        }
        let (extent, hit) = self.first_surface(tick, origin, dir, self.sensor.range);
        if hit && self.cap.returning(bin, &self.sensor, self.spin(), extent) {
            return covered;
        }
        Ray {
            bend: Bend::default(),
            blocked: false,
            tick,
            bin,
            origin,
            end: std::array::from_fn(|i| origin[i] + dir[i] * extent),
            distance: if hit && extent >= self.sensor.range_min { extent } else { 0.0 },
        }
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
        (0..bins).map(|bin| self.measure(next + bin, self.tick, self.scanner, &self.placed)).collect()
    }

    pub(crate) fn hz(&self) -> f64 {
        self.sensor.hz
    }

    /// The samples since the scan was last cleared.
    pub(crate) fn delta(&self) -> &[Ray] {
        &self.delta
    }
}

/// Whether a disc in plan reaches into a box standing on the floor.
fn overlaps_disc(block: &crate::physics::dynamics::Block, [x, y]: [f64; 2], radius: f64) -> bool {
    let (s, c) = block.yaw.sin_cos();
    let (dx, dy) = (x - block.center[0], y - block.center[1]);
    let u = (dx * c + dy * s).abs() - block.half[0];
    let v = (dy * c - dx * s).abs() - block.half[1];
    u.max(0.0).hypot(v.max(0.0)) < radius || (u < 0.0 && v < 0.0)
}

/// Heights above the floor between which the chassis link's collision
/// shapes lie, m: the band a mesh scene checks for room at a placement.
pub(crate) fn body_band(model: &crate::description::Model) -> [f64; 2] {
    use crate::description::Shape;
    let link = &model.links[0];
    let mut band = [f64::INFINITY, f64::NEG_INFINITY];
    for c in &link.collisions {
        let z = link.pose[2] + c.pose[2];
        let half = match c.shape {
            Shape::Cylinder { length, .. } if c.pose[3] == 0.0 && c.pose[4] == 0.0 => length / 2.0,
            Shape::Cylinder { radius, length } => radius.max(length / 2.0),
            Shape::Sphere { radius } => radius,
            // A tilted box reaches as far up and down as its turned edges do.
            Shape::Box { size } => {
                let up = crate::description::rotation(c.pose)[2];
                (0..3).map(|i| up[i].abs() * size[i] / 2.0).sum()
            }
        };
        band = [band[0].min(z - half), band[1].max(z + half)];
    }
    band
}

/// The sample of a covered bin of the flat grid, its height still to be given.
fn level(tick: u64, bin: u64, [x, y]: [f64; 2]) -> Ray {
    let origin = [x, y, 0.0];
    Ray { tick, bin, origin, end: origin, distance: 0., bend: Bend::default(), blocked: true }
}

fn map_pose([x, y, yaw]: [f64; 3], [u, v, angle]: [f64; 3]) -> [f64; 3] {
    let (s, c) = yaw.sin_cos();
    [x + c * u - s * v, y + s * u + c * v, yaw + angle]
}

#[cfg(test)]
mod tests;
