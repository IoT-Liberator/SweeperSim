// SPDX-License-Identifier: Apache-2.0
//! Independent planar LDS on a bottom-up occupancy grid. Metres, radians,
//! +X right, +Y up, positive yaw counterclockwise. The reported pose refers
//! to the axle; the turntable axis stands wherever the robot's body puts it.
//! A ray starts at the emitting lens, which sits `Sensor::lens` away from
//! that axis on the rotating head (on the axis when the model has no such
//! offset).

use crate::ground::{Ground, GroundSpec};
use std::{f64::consts::TAU, fmt::Write, sync::Arc};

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
}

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
    };
    /// Board tick of sample `n` after the scene's epoch. The sample rate
    /// need not divide the board clock.
    fn due(&self, n: u64) -> u64 {
        (n as f64 * 72e6 / (self.hz * self.bins as f64)).round() as u64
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
    // Public geometry for the recording header and the scan matcher, which
    // are not in this binary yet; `beam_angle_at` is its one implementation.
    #[allow(dead_code)]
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
}

impl Table {
    /// Samples per tick at this speed, for a frame of `bins` samples. A
    /// stopped table, driven or not, takes none.
    fn rate(&self, bins: u64) -> f64 {
        if self.rpm.is_finite() && self.rpm > 0.0 {
            self.rpm / 60.0 * bins as f64 / 72e6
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
    pub origin: [f64; 2],
    pub end: [f64; 2],
    pub distance: f64,
    /// The cover interrupted transmission or reception. The LDS wire
    /// adapter distinguishes these samples from ordinary missing echoes.
    pub(crate) blocked: bool,
}

impl Ray {
    fn append(&self, out: &mut String) {
        let [ox, oy] = self.origin;
        let [x, y] = self.end;
        write!(
            out,
            "[{},{},{ox:.8},{oy:.8},{x:.8},{y:.8},{}]",
            self.tick, self.bin, self.distance
        )
        .unwrap();
    }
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
    pub(crate) furnishings: Vec<crate::soft::Spec>,
    pub(crate) skins: Vec<crate::soft::Skin>,
    before: Vec<crate::soft::Skin>,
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
    pub fn with_ground(self, spec: &GroundSpec) -> Result<Self, String> {
        self.with_ground_for(spec, crate::robot::active())
    }

    pub(crate) fn with_ground_for(mut self, spec: &GroundSpec, robot: &crate::robot::Robot) -> Result<Self, String> {
        self.cap.clone_from(&robot.cap);
        if spec.is_empty() {
            return Ok(self);
        }
        let ground = Ground::load_for(spec, self.width, self.height, self.cell, &self.grid_text()?, self.start, robot)?;
        let mut scan = self.attach_ground(ground)?;
        scan.dock = crate::dock::Dock::load_for(spec, scan.world_in_map(), robot)?;
        if let Some(path) = &spec.soft {
            scan.furnishings = crate::soft::load(path)?;
            scan.check_furnishings().map_err(|e| format!("soft {}: {e}", path.display()))?;
            scan.skins = scan.furnishings.iter().map(crate::soft::Skin::rest).collect();
        }
        Ok(scan)
    }

    /// Match the static geometry installed by the physics worker. A mesh
    /// replaces the grid, including its invisible frame. Surface strips
    /// are in the worker's world coordinates, all other tests in map space.
    fn check_furnishings(&self) -> Result<(), String> {
        use rapier3d_f64::prelude::{Cuboid, Pose, Rotation, Vector};
        let grid = if self.mesh().is_none() {
            Some(crate::scene::build(
                self.width, self.height, self.cell, &self.grid, None, crate::scene::Options::default(),
            )?)
        } else {
            None
        };
        for (i, body) in self.furnishings.iter().enumerate() {
            let label = format!("<{}> #{}", body.element(), i + 1);
            if let Some(mesh) = self.mesh() {
                body.check_mesh(mesh).map_err(|e| format!("{label} {e}"))?;
                continue;
            }
            if let Some(plan) = &grid {
                for slab in &plan.slabs {
                    if !matches!(slab.kind, crate::scene::Kind::Wall | crate::scene::Kind::Unknown) {
                        continue;
                    }
                    let pose = Pose::from_translation(Vector::from(slab.center));
                    if body.penetrates(&pose, &Cuboid::new(Vector::from(slab.half))) {
                        return Err(format!("{label} overlaps grid {:?}", slab.kind));
                    }
                }
                // The worker installs a single thick support block under
                // the grid. A thin per-cell slab misses a buried box.
                let floor = crate::dynamics::DEFAULT_FLOOR;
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
                let pose = |block: &crate::dynamics::Block| {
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
    pub(crate) fn relief(&self) -> Option<Arc<crate::surface::Surface>> {
        self.ground.as_ref().and_then(|g| g.relief.clone())
    }

    /// The mesh's floor triangles with a surface of their own and their
    /// friction (see [`Ground::region_friction`]); empty without regions.
    pub(crate) fn region_friction(&self) -> Vec<(u32, f64)> {
        self.ground.as_ref().map_or_else(Vec::new, |g| g.region_friction())
    }

    /// The scene's mesh and the pose that carries its map frame into the
    /// world frame.
    pub(crate) fn mesh_frame(&self) -> Option<(Arc<crate::mesh_scene::MeshScene>, rapier3d_f64::prelude::Pose)> {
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
    pub fn can_place(&self, pose: [f64; 3], radius: f64) -> bool {
        self.can_place_for(pose, radius, &crate::robot::active().model)
    }

    pub(crate) fn can_place_for(&self, pose: [f64; 3], radius: f64, model: &crate::robot::Model) -> bool {
        let [x, y, _] = map_pose(self.start, pose);
        if let Some(dock) = &self.dock {
            // The caster rides onto the plate. Only the upright blocks
            // the shell, so the seated pose remains a legal placement.
            let block = &dock.upright;
            let p = block.pose.inverse_transform_point([pose[0], pose[1], 0.].into());
            let dx = p.x.abs() - block.size[0] * 0.5;
            let dy = p.y.abs() - block.size[1] * 0.5;
            if dx.max(0.).hypot(dy.max(0.)) < radius || (dx < 0. && dy < 0.) {
                return false;
            }
        }
        if !self.furnishings.is_empty() {
            let band = body_band(model);
            let z = self.mesh().and_then(|m| m.floor_height(x, y)).unwrap_or(0.);
            if self.furnishings.iter().any(|b| b.overlaps(x, y, z, band, radius)) {
                return false;
            }
        }
        if let Some(mesh) = self.ground.as_ref().and_then(|g| g.mesh.as_ref()) {
            // The body's own volume against every layer of the mesh.
            return mesh.clear(x, y, radius, body_band(model));
        }
        // Low strips of a relief stop the body but not the laser.
        if let Some(surface) = self.ground.as_ref().and_then(|g| g.relief.as_ref()) {
            for strip in &surface.fixtures {
                let (s, c) = strip.yaw.sin_cos();
                let dx = pose[0] - strip.center[0];
                let dy = pose[1] - strip.center[1];
                let u = (dx * c + dy * s).abs() - strip.half[0];
                let v = (dy * c - dx * s).abs() - strip.half[1];
                if u.max(0.0).hypot(v.max(0.0)) < radius || (u < 0.0 && v < 0.0) {
                    return false;
                }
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
        use rapier3d_f64::prelude::{Cuboid, Ray, RayCast, Vector};
        let dock = self.dock.as_ref()?;
        let ray = Ray::new(origin.into(), dir.into());
        [&dock.upright, &dock.plate].into_iter().filter_map(|b| {
            Cuboid::new(Vector::from(b.size) * 0.5).cast_ray(&b.pose, &ray, max, true)
        }).reduce(f64::min)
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
                let pose = |b: &crate::dynamics::Block| {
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
            return Ray { tick, bin, origin, end: origin, distance: 0., blocked: true };
        }
        let (extent, hit) = self.cast(origin, [dx, dy]);
        if hit && self.cap.returning(bin, &self.sensor, self.spin(), extent) {
            return Ray { tick, bin, origin, end: origin, distance: 0., blocked: true };
        }
        Ray {
            blocked: false,
            tick,
            bin,
            origin,
            end: [origin[0] + dx * extent, origin[1] + dy * extent],
            distance: if hit && extent >= self.sensor.range_min { extent } else { 0.0 },
        }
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

    fn mesh(&self) -> Option<&crate::mesh_scene::MeshScene> {
        self.ground.as_ref()?.mesh.as_deref()
    }

    fn sample(&self, tick: u64, bin: u64, scanner: [f64; 3], at: &Placement) -> Ray {
        let mut ray = if self.mesh().is_none() && self.skins.is_empty() && self.dock.is_none() {
            self.ray(tick, bin, scanner)
        } else {
            self.ray_3d(self.mesh(), tick, bin, scanner, at)
        };
        if self.dark {
            (ray.blocked, ray.distance, ray.end) = (true, 0.0, ray.origin);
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

    /// [`Self::ray`] in a scene with a mesh: the same bin, beam angle and
    /// lens, from the lens's position in space along the beam as the body's
    /// roll and pitch carry the turntable, against every layer of the mesh.
    /// `[x, y, yaw]` is the turntable axis in the map. On a level body the
    /// beam's plan direction is exactly the grid ray's. The ray reports the
    /// lens and the point hit (or the end of the range) in plan, and the
    /// distance along the beam.
    fn ray_3d(
        &self,
        mesh: Option<&crate::mesh_scene::MeshScene>,
        tick: u64,
        bin: u64,
        [x, y, yaw]: [f64; 3],
        at: &Placement,
    ) -> Ray {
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
        if self.blocked(bin) {
            let origin = [origin[0], origin[1]];
            return Ray { tick, bin, origin, end: origin, distance: 0., blocked: true };
        }
        let dir = tilt([dx, dy, 0.0]);
        let (bound, rigid_hit) = if let Some(mesh) = mesh {
            mesh.ray(origin, dir, self.sensor.range).map_or((self.sensor.range, false), |t| (t, true))
        } else {
            // Grid columns stop a tilted beam at the same plan position.
            // Unknown cells limit its extent but return no light.
            let scale = dir[0].hypot(dir[1]);
            if scale == 0. {
                (self.sensor.range, false)
            } else {
                let (d, hit) = self.cast([origin[0], origin[1]], [dir[0]/scale, dir[1]/scale]);
                ((d / scale).min(self.sensor.range), hit && d <= self.sensor.range * scale)
            }
        };
        let (bound, rigid_hit) = if self.dock.is_some() {
            let world = self.world_in_map().inverse();
            let p = world * rapier3d_f64::prelude::Vector::from(origin);
            let d = world.rotation * rapier3d_f64::prelude::Vector::from(dir);
            self.dock_ray(p.into(), d.into(), bound).map_or((bound, rigid_hit), |t| (t, true))
        } else {
            (bound, rigid_hit)
        };
        let soft = self.skin_ray(tick, origin, dir, bound);
        let (extent, hit) = soft.map_or((bound, rigid_hit), |t| (t, true));
        if hit && self.cap.returning(bin, &self.sensor, self.spin(), extent) {
            let origin = [origin[0], origin[1]];
            return Ray { tick, bin, origin, end: origin, distance: 0., blocked: true };
        }
        Ray {
            blocked: false,
            tick,
            bin,
            origin: [origin[0], origin[1]],
            end: [origin[0] + dir[0] * extent, origin[1] + dir[1] * extent],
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
            let ray = self.sample(tick, self.total % self.sensor.bins, scanner, &sample);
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
            let ray = self.sample(tick, self.total % self.sensor.bins, scanner, &sample);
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

    /// A frozen full circle for placement while the simulation is paused.
    /// This leaves the acquisition phase and total unchanged.
    pub fn preview(&self, out: &mut String) {
        out.push('[');
        for bin in 0..self.sensor.bins * u64::from(self.sensor.enabled) {
            if bin != 0 {
                out.push(',');
            }
            self.sample(self.tick, bin, self.scanner, &self.placed).append(out);
        }
        out.push(']');
    }

    pub fn describe(&self, out: &mut String) {
        write!(
            out,
            r#","lidar":{{"total":{},"hz":{},"bins":{},"range":{},"pose":{:?},"rays":["#,
            self.total, self.sensor.hz, self.sensor.bins, self.sensor.range, self.pose
        )
        .unwrap();
        for (i, ray) in self.delta.iter().enumerate() {
            if i != 0 {
                out.push(',');
            }
            ray.append(out);
        }
        out.push(']');
        if self.initial {
            out.push_str(r#","preview":"#);
            self.preview(out);
        }
        out.push('}');
    }
}

/// Heights above the floor between which the chassis link's collision
/// shapes lie, m: the band a mesh scene checks for room at a placement.
pub(crate) fn body_band(model: &crate::robot::Model) -> [f64; 2] {
    use crate::robot::Shape;
    let link = &model.links[0];
    let mut band = [f64::INFINITY, f64::NEG_INFINITY];
    for c in &link.collisions {
        let z = link.pose[2] + c.pose[2];
        let half = match c.shape {
            Shape::Cylinder { length, .. } if c.pose[3] == 0.0 && c.pose[4] == 0.0 => length / 2.0,
            Shape::Cylinder { radius, length } => radius.max(length / 2.0),
            Shape::Sphere { radius } => radius,
            Shape::Box { size } if c.pose[3] == 0.0 && c.pose[4] == 0.0 => size[2] / 2.0,
            Shape::Box { size } => size.iter().fold(0.0, |m: f64, s| m.max(s / 2.0)),
        };
        band = [band[0].min(z - half), band[1].max(z + half)];
    }
    band
}

fn map_pose([x, y, yaw]: [f64; 3], [u, v, angle]: [f64; 3]) -> [f64; 3] {
    let (s, c) = yaw.sin_cos();
    [x + c * u - s * v, y + s * u + c * v, yaw + angle]
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn scene() -> Lidar {
        Lidar::new(5, 3, 1.0, "#####.ABJ#..?..", [0.5, 1.5, 0.0], 91, [0.0; 3]).unwrap()
    }

    fn near(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-10, "{a} vs {b}");
    }

    /// A robot standing still at a world pose.
    fn still(pose: [f64; 3]) -> impl Fn(u64) -> Placement {
        move |_| Placement::level(pose, 0.031)
    }

    fn enclosed(robot: &crate::robot::Robot, yaw: f64) -> Lidar {
        Lidar::new(5, 5, 1., "######...##...##...######", [2.5, 2.5, yaw], 0, [0.; 3])
            .unwrap().with_sensor(robot.scanner()).with_ground_for(&GroundSpec::default(), robot).unwrap()
    }

    #[test]
    fn cap_shadows_keep_every_sample_in_body_coordinates() {
        for (name, expected) in [
            ("roborock_s50", [99..=105, 223..=230, 350..=355]),
        ] {
            let robot = crate::robot::resolve_value(name).unwrap().robot;
            let sensor = robot.scanner();
            let blocked: Vec<_> = expected.into_iter().flatten().collect();
            for yaw in [0., 0.48, std::f64::consts::PI] {
                let mut scan = enclosed(&robot, yaw);
                scan.advance(sensor.due(2 * sensor.bins), |tick|
                    Placement::level([0., 0., tick as f64 / 5e6], sensor.forward));
                let (_, rows) = scan.take_delta();
                assert_eq!(rows.len(), 2 * sensor.bins as usize);
                for (i, row) in rows.iter().enumerate() {
                    assert_eq!((row.tick, row.bin), (sensor.due(i as u64 + 1), i as u64 % sensor.bins));
                }
                for turn in rows.chunks(sensor.bins as usize) {
                    let tx: Vec<_> = turn.iter().filter(|row| scan.blocked(row.bin)).map(|row| row.bin).collect();
                    assert_eq!(tx, blocked, "{name} yaw={yaw}");
                    let misses = turn.iter().filter(|row| row.distance == 0.).count();
                    assert_eq!(misses, 21);
                    assert!(turn.iter().all(|row| row.blocked == (row.distance == 0.)));
                    for row in turn.iter().filter(|row| row.distance == 0.) {
                        assert_eq!(row.origin, row.end);
                    }
                }
            }
        }
    }

    #[test]
    fn faces_segments_and_unknown_on_a_bottom_up_grid() {
        let map = scene();
        let p = [2.25, 1.5];
        assert_eq!(map.cast(p, [1.0, 0.0]), (1.75, true));
        assert_eq!(map.cast(p, [0.0, -1.0]), (0.5, true));
        assert_eq!(map.cast(p, [0.0, 1.0]), (0.5, false));
        assert_eq!(map.cast(p, [-1.0, 0.0]), (2.25, false));
        let ray = map.ray(91, 90, [2.25, 1.5, PHASE]);
        near(ray.end[1], 1.0);
        near(ray.distance, ray.origin[1] - 1.0);
        let miss = map.ray(91, 270, [2.25, 1.5, PHASE]);
        near(miss.end[1], 2.0);
        assert_eq!(miss.distance, 0.0);
    }

    #[test]
    fn diagonal_corner_and_maximum_range() {
        let map = Lidar::new(3, 3, 1.0, ".#.#....#", [0.0; 3], 0, [0.0; 3]).unwrap();
        let (s, c) = (TAU / 8.0).sin_cos();
        let (d, hit) = map.cast([0.5; 2], [c, s]);
        assert!(hit);
        near(d, 1.5 * 2.0_f64.sqrt());
        let far = Lidar::new(9, 1, 1.0, ".......#.", [0.0; 3], 0, [0.0; 3]).unwrap();
        assert_eq!(far.cast([1.0, 0.5], [1.0, 0.0]), (6.0, true));
        let ray = far.ray(0, 0, [0.5, 0.5, PHASE]);
        near(ray.end[0] - ray.origin[0], 6.0);
        assert_eq!(ray.distance, 0.0);
    }

    #[test]
    fn preview_is_frozen_and_absent_after_clear() {
        let mut map = scene();
        let mut out = String::new();
        map.describe(&mut out);
        assert!(out.contains(r#""total":0"#));
        assert!(out.contains(r#""rays":[],"preview":[[91,0,"#));
        assert_eq!(out.matches("[91,").count(), 360);
        map.clear_delta();
        map.advance(91, still([0.0; 3]));
        map.describe(&mut String::new());
        assert_eq!(map.total, 0);
        assert!(map.delta.is_empty());
        out.clear();
        map.describe(&mut out);
        assert!(!out.contains("preview"));
    }

    #[test]
    fn one_second_in_physics_steps_has_exactly_five_rotations() {
        let mut map = scene();
        let mut measured = 0;
        for i in 1..=4000 {
            map.clear_delta();
            map.advance(91 + i * 18_000, still([0.0; 3]));
            for ray in &map.delta {
                assert_eq!(ray.bin, measured % 360);
                measured += 1;
                assert_eq!(ray.tick, 91 + measured * 40_000);
            }
        }
        assert_eq!((map.total, measured), (1800, 1800));
    }

    #[test]
    fn each_ray_starts_where_the_body_puts_the_scanner_at_its_deadline() {
        let start = [2.0, 1.0, FRAC_PI_2];
        let mut map = Lidar::new(5, 5, 1.0, &".".repeat(25), start, 7, [0.0; 3]).unwrap();
        // The robot moves from [0, 0, 0] at tick 7 to [1, 0.5, pi/2] at
        // tick 80,007 in the world, as a physics span interpolates it.
        let moving = |t: u64| {
            let f = (t - 7) as f64 / 80_000.0;
            Placement::level([f, 0.5 * f, FRAC_PI_2 * f], 0.031)
        };
        map.advance(80_007, moving);
        assert_eq!(map.delta.len(), 2);
        let [x, y] = map.delta[0].origin;
        let shift = 0.031 / 2.0_f64.sqrt();
        near(x, 1.75 - shift);
        near(y, 1.5 + shift);
        near(map.delta[1].origin[0], 1.5 - 0.031);
        near(map.delta[1].origin[1], 2.0);
        near(map.pose[2], TAU / 2.0);
        map.clear_delta();
        map.advance(80_007, moving);
        assert!(map.delta.is_empty());
        // A tilted body moves the turntable off the level offset; the rays
        // follow the turntable and the pose stays the axle's.
        let tilted = |_| Placement {
            axle: [1.0, 0.5, FRAC_PI_2],
            scanner: [1.002, 0.533, FRAC_PI_2],
            ..Placement::default()
        };
        map.advance(120_007, tilted);
        assert_eq!(map.delta[0].bin, 2);
        near(map.delta[0].origin[0], 2.0 - 0.533);
        near(map.delta[0].origin[1], 1.0 + 1.002);
        assert_eq!(map.pose, map_pose(start, [1.0, 0.5, FRAC_PI_2]));
    }

    /// An open 20 m square whose edge is unknown space.
    fn open() -> Lidar {
        Lidar::new(20, 20, 1.0, &".".repeat(400), [0.0; 3], 0, [0.0; 3]).unwrap()
    }

    fn turning(rpm: f64) -> Table {
        Table { driven: true, rpm }
    }

    /// A robot moving along a curve, as a physics span would give it.
    fn driving(t: u64) -> Placement {
        let f = t as f64 / 72e6;
        Placement::level([5.0 + 0.3 * f, 5.0 + 0.1 * f, 0.5 * f], 0.031)
    }

    #[test]
    fn a_table_at_nominal_speed_is_the_nominal_sweep() {
        let mut free = open();
        let mut tied = open();
        tied.set_table(turning(300.0));
        for i in 1..=1500 {
            free.advance(i * 18_000, driving);
            tied.advance(i * 18_000, driving);
            assert_eq!(free.delta, tied.delta, "step {i}");
            assert_eq!(free.total, tied.total);
        }
        assert_eq!(tied.total, 1500 * 18_000 / 40_000);
        // The same from a scene whose epoch is not zero, and when the table
        // is announced after the sweep has begun.
        let mut free = scene();
        let mut late = scene();
        free.advance(1_000_000, still([0.0; 3]));
        late.advance(1_000_000, still([0.0; 3]));
        late.set_table(turning(300.0));
        free.advance(3_000_000, still([0.0; 3]));
        late.advance(3_000_000, still([0.0; 3]));
        assert_eq!(free.delta, late.delta);
    }

    #[test]
    fn the_sample_rate_follows_the_table() {
        let ticks = |rpm: f64, span: u64| {
            let mut map = open();
            map.set_table(turning(rpm));
            map.advance(span, driving);
            map.delta.iter().map(|r| (r.tick, r.bin)).collect::<Vec<_>>()
        };
        let slow = ticks(150.0, 72_000_000);
        assert_eq!(slow.len(), 900);
        assert!(slow.iter().enumerate().all(|(i, &(t, b))| t == (i as u64 + 1) * 80_000 && b == i as u64 % 360));
        let fast = ticks(600.0, 72_000_000);
        assert_eq!(fast.len(), 3600);
        assert!(fast.iter().enumerate().all(|(i, &(t, b))| t == (i as u64 + 1) * 20_000 && b == i as u64 % 360));
        // A speed that is no divisor of the clock still gives whole bins and
        // ascending ticks.
        let odd = ticks(217.3, 72_000_000);
        assert_eq!(odd.len(), 217 * 6 + 1);
        assert!(odd.windows(2).all(|w| w[0].0 < w[1].0 && w[1].1 == (w[0].1 + 1) % 360));
    }

    #[test]
    fn a_table_that_does_not_turn_takes_no_samples() {
        for driven in [false, true] {
            let mut map = open();
            map.set_table(Table { driven, rpm: 0.0 });
            map.advance(10_000_000, driving);
            assert!(map.delta.is_empty() && map.total == 0);
        }
        // Driven or not, a table that still coasts keeps sampling.
        let mut map = open();
        map.set_table(Table { driven: false, rpm: 300.0 });
        map.advance(400_000, driving);
        assert_eq!(map.total, 10);
        // The angle is kept across a stop: 1.5 bins turned, 0.5 left.
        let mut map = open();
        map.set_table(turning(300.0));
        map.advance(60_000, driving);
        assert_eq!(map.total, 1);
        map.set_table(turning(0.0));
        map.advance(1_000_000, driving);
        assert_eq!(map.total, 1);
        map.set_table(turning(300.0));
        map.advance(1_020_000, driving);
        assert_eq!((map.total, map.delta.last().unwrap().tick), (2, 1_020_000));
        // A table announced after a stopped sweep starts from its angle.
        let mut map = open();
        map.advance(60_000, driving);
        map.set_table(turning(300.0));
        map.advance(100_000, driving);
        assert_eq!(map.delta.iter().map(|r| r.tick).collect::<Vec<_>>(), [40_000, 80_000]);
    }

    #[test]
    fn rays_depend_only_on_the_sequence_of_inputs() {
        let run = |chunks: &[(u64, f64)]| {
            let mut map = open();
            for &(now, rpm) in chunks {
                map.set_table(turning(rpm));
                map.advance(now, driving);
            }
            map.delta
        };
        let script = [(900_001, 120.0), (1_700_003, 317.5), (4_000_000, 0.0), (4_900_000, 280.0)];
        assert_eq!(run(&script), run(&script));
        // Cutting an interval in two at constant speed moves no sample by
        // more than the tick it is rounded to.
        let one = run(&[(5_000_001, 217.3)]);
        let two = run(&[(1_234_567, 217.3), (5_000_001, 217.3)]);
        assert_eq!(one.len(), two.len());
        for (a, b) in one.iter().zip(&two) {
            assert_eq!(a.bin, b.bin);
            assert!(a.tick.abs_diff(b.tick) <= 1);
        }
    }

    /// Where the head has turned to by `bin`, from the axis, as a bearing.
    fn bearing(map: &Lidar, bin: u64, centre: [f64; 2]) -> f64 {
        let ray = map.ray(0, bin, [centre[0], centre[1], PHASE]);
        let from_axis = [ray.end[0] - centre[0], ray.end[1] - centre[1]];
        from_axis[1].atan2(from_axis[0])
    }

    fn lensless() -> Sensor {
        Sensor { range_min: 0.0, lens: [0.0; 2], sector_time: 0.0, ..Sensor::REFERENCE }
    }

    #[test]
    fn a_zero_offset_reproduces_the_plain_ray_bit_for_bit() {
        let map = scene().with_sensor(lensless());
        for bin in [0, 1, 17, 90, 123, 270, 359] {
            for pose in [[2.25, 1.5, PHASE], [2.2, 1.45, 0.3 - TAU]] {
                let (dy, dx) = (pose[2] - PHASE - TAU * bin as f64 / 360.0).sin_cos();
                let (extent, hit) = map.cast([pose[0], pose[1]], [dx, dy]);
                let plain = Ray {
                    blocked: false,
                    tick: 5,
                    bin,
                    origin: [pose[0], pose[1]],
                    end: [pose[0] + dx * extent, pose[1] + dy * extent],
                    distance: if hit { extent } else { 0.0 },
                };
                assert_eq!(map.ray(5, bin, pose), plain);
            }
        }
        // A model that says nothing about its lens has none.
        assert_eq!(Sensor::REFERENCE.lens, [0.0; 2]);
        assert_eq!(Sensor::REFERENCE.sector_time, 0.0);
    }

    #[test]
    fn the_s50_lens_shifts_the_bearing_as_the_geometry_predicts() {
        let s50 = crate::robot::active().scanner();
        let [radius, tilt] = s50.lens;
        assert_eq!((radius, tilt.to_degrees()), (0.020, 7.0));
        // Bin 0 looks along +x. The lens is `radius` from the axis, 7 degrees
        // off straight behind, to the clockwise (-y) side: at x = -r cos a,
        // y = -r sin a. Its beam runs along +x at that height, so a wall at
        // x = X is hit at y = -r sin a and measured from the lens.
        let (lens_x, lens_y) = (-radius * tilt.cos(), -radius * tilt.sin());
        let mut found = Vec::new();
        for measured in [0.15, 1.0, 5.0] {
            // A wall whose face stands `measured` from the lens.
            let wall = measured + lens_x;
            let face = 15.0;
            let axis = [face - wall, 10.5];
            let mut cells = vec![b'.'; 400];
            for row in 0..20 {
                cells[row * 20 + 15] = b'#';
            }
            let mut map = Lidar::new(20, 20, 1.0, std::str::from_utf8(&cells).unwrap(), [0.0; 3], 0, [0.0; 3])
                .unwrap()
                .with_sensor(Sensor { range_min: 0.0, sector_time: 0.0, ..s50 });
            map.place(Placement::level([0.0; 3], 0.0));
            let ray = map.ray(0, 0, [axis[0], axis[1], PHASE]);
            near(ray.origin[0], axis[0] + lens_x);
            near(ray.origin[1], axis[1] + lens_y);
            near(ray.distance, measured);
            near(ray.end[0], face);
            // The bearing from the axis: the hit is `wall` ahead and
            // r sin a to the clockwise side.
            let seen = bearing(&map, 0, axis);
            near(seen, (lens_y / wall).atan());
            found.push((measured, seen.to_degrees()));
        }
        // The report: 1.07 degrees at 0.15 m, fading with range.
        assert!((found[0].1 + 1.07).abs() < 0.05, "{found:?}");
        assert!((found[1].1 + 0.1385).abs() < 0.01, "{found:?}");
        assert!(found[2].1 < 0.0 && found[2].1 > -0.03, "{found:?}");
        // Taking the same range from the axis would give 0.93 degrees at
        // 0.15 m, which the report does not.
        assert!(((lens_y / 0.15).atan().to_degrees() + 0.93).abs() < 0.01);
    }

    #[test]
    fn a_ray_ends_on_the_first_occupied_face_from_the_lens() {
        // Two walls one cell apart, the second a full cell thick.
        let mut cells = vec![b'.'; 100];
        for row in 0..10 {
            cells[row * 10 + 6] = b'#';
            cells[row * 10 + 8] = b'#';
        }
        let s50 = crate::robot::active().scanner();
        let map = Lidar::new(10, 10, 1.0, std::str::from_utf8(&cells).unwrap(), [0.0; 3], 0, [0.0; 3])
            .unwrap()
            .with_sensor(s50);
        for bin in 0..360 {
            let ray = map.ray(0, bin, [2.3, 5.1, PHASE]);
            let dir = [ray.end[0] - ray.origin[0], ray.end[1] - ray.origin[1]];
            if ray.distance == 0.0 {
                continue;
            }
            near(dir[0].hypot(dir[1]), ray.distance);
            // Only the first wall it meets is lit; the end is on its face
            // (the near side, or the edge of the gap when it runs along).
            assert!(ray.end[0] <= 7.0 + 1e-9 || ray.end[0] >= 8.0 - 1e-9);
            if ray.end[0] > 5.0 {
                assert!(
                    (ray.end[0] - 6.0).abs() < 1e-9 || (ray.end[0] - 8.0).abs() < 1e-9 && ray.origin[0] > 7.0,
                    "bin {bin} ends at {:?}",
                    ray.end
                );
            }
        }
    }

    #[test]
    fn no_ray_starts_inside_a_wall_when_the_robot_touches_it() {
        let s50 = crate::robot::active().scanner();
        // A wall on the east side of x = 5, solid in every row.
        let mut cells = vec![b'.'; 100];
        for row in 0..10 {
            cells[row * 10 + 5] = b'#';
        }
        let map = Lidar::new(10, 10, 1.0, std::str::from_utf8(&cells).unwrap(), [0.0; 3], 0, [0.0; 3])
            .unwrap()
            .with_sensor(s50);
        for degrees in (0..360).step_by(5) {
            let yaw = f64::from(degrees).to_radians();
            // The shell touches the wall at its face, to a nanometre.
            let pose = [5.0 - 0.1765 - 1e-9, 4.5, yaw];
            assert!(map.can_place(pose, 0.1765));
            let at = Placement::level(pose, s50.forward);
            for bin in 0..360 {
                let ray = map.ray(0, bin, at.scanner);
                assert!(ray.origin[0] < 5.0, "yaw {degrees} bin {bin} starts at {:?}", ray.origin);
            }
        }
    }

    #[test]
    fn sector_timing_turns_the_beam_by_the_vendor_correction() {
        let nominal = |bin: u64| {
            let map = scene().with_sensor(lensless());
            bearing(&map, bin, [2.5, 1.5])
        };
        let timed = |bin: u64, rpm: Option<f64>| {
            let mut map = scene().with_sensor(Sensor { sector_time: 512e-6, ..lensless() });
            if let Some(rpm) = rpm {
                map.set_table(turning(rpm));
            }
            bearing(&map, bin, [2.5, 1.5])
        };
        // (bin, steps into its sector): sectors of 12 from bin 30, of 18
        // from bin 354 across the wrap.
        for (bin, steps) in [(30, 0), (41, 11), (42, 0), (353, 11), (354, 0), (359, 5), (0, 6), (11, 17), (12, 0), (29, 17)] {
            let shift = timed(bin, None) - nominal(bin);
            let wrapped = (shift + TAU / 2.0).rem_euclid(TAU) - TAU / 2.0;
            // One degree a step less what the head turns in 512 us at 300 rpm.
            let want = f64::from(steps) * (1.0_f64 - 1800.0 * 512e-6).to_radians();
            assert!((wrapped - want).abs() < 1e-9, "bin {bin}: {wrapped} vs {want}");
        }
        // The largest correction is the report's 1.33 degrees.
        assert!((17.0 * (1.0 - 1800.0 * 512e-6) - 1.33_f64).abs() < 0.01);
        // It follows the speed the head has: at 150 rpm it turns half as far.
        let slow = timed(11, Some(150.0)) - nominal(11);
        assert!((slow - 17.0 * (1.0_f64 - 900.0 * 512e-6).to_radians()).abs() < 1e-9);
    }

    #[test]
    fn footprint_checks_exact_cell_corners_and_uses_the_world_transform() {
        let mut map = scene();
        assert!(map.can_place([0.0; 3], 0.5));
        assert!(!map.can_place([0.0; 3], 0.501));
        // At map (1.875, 1.875), only the cell corner at (2,2) is nearby.
        assert!(map.can_place([1.375, 0.375, 0.0], 0.1765));
        assert!(!map.can_place([1.38, 0.38, 0.0], 0.1765));
        map.start[2] = FRAC_PI_2;
        assert!(map.can_place([0.0, -2.0, 0.0], 0.1765));
        assert!(!map.can_place([0.0, -3.4, 0.0], 0.1765));
    }

    const TEST_BINS: [u64; 9] = [0, 1, 29, 30, 41, 42, 353, 354, 359];

    fn spins() -> [f64; 3] {
        [300.0 * TAU / 60.0, 150.0 * TAU / 60.0, 0.0]
    }

    fn with_sector(lens: [f64; 2]) -> Sensor {
        Sensor { lens, sector_time: 0.0007, ..Sensor::REFERENCE }
    }

    #[test]
    fn beam_angle_is_the_closed_form() {
        let sensor = with_sector([0.0; 2]);
        for spin in spins() {
            for bin in TEST_BINS {
                let step = TAU / 360.0 - spin * 0.0007;
                let expected = 0.0 - PHASE - TAU * bin as f64 / 360.0
                    + sensor.sector_step(bin) as f64 * step;
                assert_eq!(sensor.beam_angle(bin, spin), expected, "bin {bin} spin {spin}");
                assert!(sensor.beam_angle(bin, spin) < 0.0);
            }
        }
        // Sectors of 12 from 30 to 353, of 18 across the wrap.
        assert_eq!(TEST_BINS.map(|b| sensor.sector_step(b)), [6, 7, 17, 0, 11, 0, 11, 0, 5]);
    }

    #[test]
    fn without_sector_time_the_angle_is_the_plain_bin_step() {
        let sensor = Sensor { sector_time: 0.0, ..with_sector([0.02, 0.12]) };
        for spin in spins() {
            for bin in TEST_BINS {
                assert_eq!(sensor.beam_angle(bin, spin), -PHASE - TAU * bin as f64 / 360.0);
            }
        }
    }

    #[test]
    fn the_lens_offset_has_the_radius_and_tilt() {
        let sensor = with_sector([0.020, 7.0_f64.to_radians()]);
        for angle in [-6.0, -2.5, 0.0, 0.3, 1.7, 4.0] {
            let off = sensor.lens_offset(angle);
            let (dy, dx) = angle.sin_cos();
            near(off[0].hypot(off[1]), 0.020);
            // The angle to the reversed beam is the tilt, towards the
            // side the head turns to: the cross product of reversed beam
            // and offset is sin(tilt) * radius.
            near((-dx * off[0] - dy * off[1]) / 0.020, 7.0_f64.to_radians().cos());
            near((-dx * off[1] + dy * off[0]) / 0.020, 7.0_f64.to_radians().sin());
        }
        assert_eq!(with_sector([0.0, 0.5]).lens_offset(1.0), [0.0, 0.0]);
    }

    /// A consumer building a world-frame ray from an axis pose gets
    /// `Lidar`'s own ray exactly with `beam_angle_at` and `lens_offset`;
    /// `yaw + beam_angle` instead differs by rounding (up to a few 1e-15 rad).
    #[test]
    fn a_lidar_ray_is_what_the_public_geometry_gives() {
        let s50 = crate::robot::active().scanner();
        let sensor = Sensor { range_min: 0.0, ..s50 };
        let map = scene().with_sensor(sensor);
        let mut naive_worst = 0.0_f64;
        for rpm in [300.0, 150.0] {
            let mut map = map.clone();
            map.set_table(Table { driven: true, rpm });
            let spin = rpm * TAU / 60.0;
            for pose in [[2.25, 1.5, 0.37], [2.2, 1.45, 0.3 - TAU], [1.1, 1.9, 2.9]] {
                for bin in TEST_BINS {
                    let ray = map.ray(0, bin, pose);
                    let angle = sensor.beam_angle_at(pose[2], bin, spin);
                    let off = sensor.lens_offset(angle);
                    let (dy, dx) = angle.sin_cos();
                    let origin = [pose[0] + off[0], pose[1] + off[1]];
                    assert_eq!(ray.origin, origin, "bin {bin}");
                    let (extent, hit) = map.cast(origin, [dx, dy]);
                    assert_eq!(ray.end, [origin[0] + dx * extent, origin[1] + dy * extent]);
                    assert_eq!(hit && extent >= sensor.range_min, ray.distance != 0.0);
                    let naive = pose[2] + sensor.beam_angle(bin, spin);
                    naive_worst = naive_worst.max((naive - angle).abs());
                }
            }
        }
        // The naive formula is off by rounding of the angle, a few ulps of
        // its magnitude (up to about 2e-15 here).
        assert!(naive_worst < 1e-14, "{naive_worst}");
    }

    /// A 5 m square map, a wall in the grid and in the mesh from x = 4 m,
    /// the world origin at map (1, 2.5) heading +X.
    fn walled(mesh: bool) -> Lidar {
        use crate::mesh_scene::{tests::patch, MeshScene};
        let grid: String = (0..20).flat_map(|_| (0..20).map(|i| if i >= 16 { '#' } else { '.' })).collect();
        let map = Lidar::new(20, 20, 0.25, &grid, [1.0, 2.5, 0.0], 0, [0.0; 3]).unwrap();
        let s50 = crate::robot::active().scanner();
        let map = map.with_sensor(Sensor { range_min: 0.0, ..s50 });
        if !mesh {
            return map;
        }
        let floor = patch(&crate::mesh_scene::tests::square(5., 0.));
        let wall = patch(&[[4., 0., 0., 4., 5., 0., 4., 5., 1.], [4., 0., 0., 4., 5., 1., 4., 0., 1.]]);
        let ground = Ground { mesh: Some(Arc::new(MeshScene::new(floor, Some(wall), None))), relief: None, regions: Vec::new() };
        map.attach_ground(Some(Arc::new(ground))).unwrap()
    }

    #[test]
    fn beacon_can_be_occluded_only_between_two_physics_boundaries() {
        use rapier3d_f64::prelude::{Pose, Vector};
        let mut scan = walled(false);
        // A triangle moving across a horizontal beam at map y=2.5.
        let mut skin = crate::soft::Skin {
            kind: 1,
            pose: Pose::translation(2., 2.2, 0.05),
            vertices: Arc::new(vec![
                Vector::new(0., -0.10, -0.04),
                Vector::new(0., 0.10, -0.04),
                Vector::new(0., 0., 0.04),
            ]),
            faces: Arc::new(vec![[0, 1, 2]]),
            half: Vector::new(0.01, 0.10, 0.04),
        };
        let start = 3 * crate::physics::SPAN;
        scan.skins.push(skin.clone());
        scan.begin_skin_span(Some(start));
        skin.pose.translation.y = 2.8;
        scan.skins.push(skin);
        let clear = |dt| scan.ir_clear(start + dt, [0., 0., 0.05], [2., 0., 0.05]);
        assert!(clear(0));
        assert!(!clear(crate::physics::SPAN / 2));
        assert!(clear(crate::physics::SPAN));
    }

    #[test]
    fn dock_ir_stops_at_grid_and_mesh_walls_independently_of_the_scanner() {
        for mesh in [false, true] {
            let mut scan = walled(mesh);
            scan.sensor.range = 0.2;
            let eye = [0., 0., 0.05];
            assert!(scan.ir_clear(0, eye, [2.9, 0., 0.04]));
            assert!(!scan.ir_clear(0, eye, [3.1, 0., 0.04]));
            assert_eq!(scan.ir_clear(0, [0., 0., 1.1], [3.1, 0., 1.1]), mesh);
        }
    }

    #[test]
    fn a_level_body_casts_the_grid_rays_beam_into_the_mesh() {
        let grid = walled(false);
        let mesh = walled(true);
        let at = Placement { axle: [0.0; 3], scanner: [0.031, 0.0, 0.0], scanner_z: 0.088, tilt: [0.0; 2] };
        let scanner = map_pose([1.0, 2.5, 0.0], at.scanner);
        let m = mesh.mesh().unwrap();
        let mut walls = 0;
        for bin in 0..360 {
            let a = grid.ray(7, bin, scanner);
            let b = mesh.ray_3d(Some(m), 7, bin, scanner, &at);
            assert_eq!((a.tick, a.bin, a.origin), (b.tick, b.bin, b.origin), "bin {bin}");
            // The same plan direction, bit for bit.
            let (dy, dx) = mesh.sensor.beam_angle_at(scanner[2], bin, mesh.spin()).sin_cos();
            let extent = if b.distance == 0.0 { mesh.sensor.range } else { b.distance };
            assert_eq!(b.end, [b.origin[0] + dx * extent, b.origin[1] + dy * extent], "bin {bin}");
            let t = (4.0 - b.origin[0]) / dx;
            if dx > 0.2 && t <= mesh.sensor.range && (0.0..=5.0).contains(&(b.origin[1] + dy * t)) {
                // Both see the wall at x = 4 m; the level beam never meets
                // the floor.
                walls += 1;
                near(b.distance, (4.0 - b.origin[0]) / dx);
                assert!((a.distance - b.distance).abs() < 1e-9, "bin {bin}: {} vs {}", a.distance, b.distance);
            } else if dx < -0.2 {
                // Open to the west in the mesh: no return within range.
                assert_eq!(b.distance, 0.0);
                near(b.end[0], b.origin[0] + dx * mesh.sensor.range);
            }
        }
        assert!(walls > 60, "{walls}");
    }

    #[test]
    fn a_tilted_body_carries_lens_and_beam_with_it() {
        let mesh = walled(true);
        let m = mesh.mesh().unwrap();
        let (roll, pitch) = (2.0_f64.to_radians(), 3.0_f64.to_radians());
        let at = Placement { axle: [0.0; 3], scanner: [0.031, 0.0, 0.0], scanner_z: 0.088, tilt: [roll, pitch] };
        let scanner = map_pose([1.0, 2.5, 0.0], at.scanner);
        // Rz(yaw) Ry(pitch) Rx(roll), as a matrix.
        let yaw = scanner[2];
        let (sy, cy) = yaw.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        let (sr, cr) = roll.sin_cos();
        let r = [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ];
        let body = |v: [f64; 2]| -> [f64; 3] {
            // Into the body frame by -yaw, then out through the full attitude.
            let b = [cy * v[0] + sy * v[1], -sy * v[0] + cy * v[1], 0.0];
            std::array::from_fn(|i| r[i][0] * b[0] + r[i][1] * b[1] + r[i][2] * b[2])
        };
        let mut floor_hits = 0;
        for bin in 0..360 {
            let ray = mesh.ray_3d(Some(m), 0, bin, scanner, &at);
            let angle = mesh.sensor.beam_angle_at(yaw, bin, mesh.spin());
            let (dy, dx) = angle.sin_cos();
            let lens = body(mesh.sensor.lens_offset(angle));
            let d = body([dx, dy]);
            let o = [scanner[0] + lens[0], scanner[1] + lens[1], 0.088 + lens[2]];
            assert!((ray.origin[0] - o[0]).abs() < 1e-12 && (ray.origin[1] - o[1]).abs() < 1e-12, "bin {bin}");
            // The floor is the 5 m square.
            let to_floor = match -o[2] / d[2] {
                t if d[2] < 0.0 && (0.0..=5.0).contains(&(o[0] + d[0] * t)) && (0.0..=5.0).contains(&(o[1] + d[1] * t)) => t,
                _ => f64::INFINITY,
            };
            // The wall stands from y = 0 to 5 m, 1 m high.
            let to_wall = match (4.0 - o[0]) / d[0] {
                t if d[0] > 0.0 && (0.0..=5.0).contains(&(o[1] + d[1] * t)) && (0.0..=1.0).contains(&(o[2] + d[2] * t)) => t,
                _ => f64::INFINITY,
            };
            let expected = to_floor.min(to_wall);
            if expected <= mesh.sensor.range {
                assert!((ray.distance - expected).abs() < 1e-9, "bin {bin}: {} vs {expected}", ray.distance);
                near(ray.end[0], o[0] + d[0] * expected);
                floor_hits += usize::from(to_floor < to_wall);
            } else {
                assert_eq!(ray.distance, 0.0, "bin {bin}");
            }
        }
        // Nose down and rolled: some beams reach the floor within range.
        assert!(floor_hits > 0);
    }

    // Load through the same file path as the bench and native scenes.
    fn soft_scene(grid: &str, body: &str, layers: Option<&str>, relief: Option<&str>) -> Result<Lidar, String> {
        let dir = std::env::temp_dir().join(format!(
            "soft-scene-{}-{:?}", std::process::id(), std::thread::current().id()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let write = |name, text| {
            let path = dir.join(name);
            std::fs::write(&path, text).unwrap();
            path
        };
        let spec = GroundSpec {
            soft: Some(write("objects.xml", format!("<soft>{body}</soft>"))),
            mesh: layers.map(|faces| write("room.mesh", format!("mesh1 3 3 1 {grid}\n{faces}"))),
            surface: relief.map(|strips| write("floor.xml", format!(r#"<surface width="3" height="3" cell="1">{strips}</surface>"#))),
            ..Default::default()
        };
        let result = Lidar::new(3, 3, 1., grid, [0.5, 0.5, 0.7], 0, [0.; 3]).unwrap().with_ground(&spec);
        std::fs::remove_dir_all(dir).unwrap();
        if let Err(message) = &result {
            assert!(message.contains("objects.xml") && message.contains("upholstery") && message.contains("overlap"), "{message}");
        }
        result
    }

    const PAD: &str = r#"<upholstery center="1.5 1.5 .2" size="1 1 .4"/>"#;

    #[test]
    fn soft_furniture_checks_grid_walls_unknown_space_and_the_support_plane() {
        for (grid, kind) in [("....#....", "Wall"), ("....?....", "Unknown")] {
            let error = soft_scene(grid, PAD, None, None).err().unwrap();
            assert!(error.contains(kind), "{error}");
        }
        soft_scene("...#.....", PAD, None, None).unwrap(); // Tangent wall.
        for height in [".19", "-.5"] {
            let below = PAD.replace("1.5 .2", &format!("1.5 {height}"));
            let error = soft_scene(".........", &below, None, None).err().unwrap();
            assert!(error.contains("grid floor"), "{error}");
        }
    }

    #[test]
    fn soft_furniture_checks_solids_in_rotated_grid_relief() {
        for element in [
            r#"<platform x="1.25" y="1.25" width=".4" height=".4" rise=".1"/>"#,
            r#"<skirting x="1" y="1.5" x2="2" y2="1.5" width=".02" height=".02" friction=".4"/>"#,
            r#"<threshold x="1" y="1.5" x2="2" y2="1.5" width=".04" height=".02" bevel=".01" friction=".4"/>"#,
        ] {
            let error = soft_scene(".........", PAD, None, Some(element)).err().unwrap();
            let kind = element[1..].split_whitespace().next().unwrap();
            assert!(error.contains(kind), "{error}");
        }
    }

    #[test]
    fn soft_furniture_checks_all_three_mesh_layers_and_allows_tangency() {
        let base = "2\n0 0 0 3 0 0 3 3 0\n0 0 0 3 3 0 0 3 0";
        let wall = "1\n1.5 0 0 1.5 3 0 1.5 1.5 1";
        for layers in [
            format!("{base}\n{wall}\n0"), format!("{base}\n0\n{wall}"),
            format!("3{}{}\n0\n0", &base[1..], &wall[1..]),
        ] {
            assert!(soft_scene(".........", PAD, Some(&layers), None).is_err());
        }
        // The mesh replaces the occupied grid cell. The floor is flush.
        assert!(soft_scene("....#....", PAD, Some(&format!("{base}\n0\n0")), None).is_ok());
    }

    #[test]
    fn soft_furniture_inside_a_closed_mesh_solid_is_rejected_even_without_crossing_a_face() {
        use rapier3d_f64::prelude::{Cuboid, Vector};
        let (points, faces) = Cuboid::new(Vector::splat(1.)).to_trimesh();
        let triangles: Vec<_> = faces.iter().map(|f| {
            f.iter().flat_map(|&i| (points[i as usize] + Vector::new(1.5, 1.5, 0.2)).to_array())
                .map(|x| x.to_string()).collect::<Vec<_>>().join(" ")
        }).collect();
        let layer = |n: usize| format!(
            "2\n0 0 0 3 0 0 3 3 0\n0 0 0 3 3 0 0 3 0\n{}\n{}\n0 0 0 0 2 0 0 1 1\n0",
            n + 1, triangles[..n].join("\n")
        );
        // A separate open triangle shares the layer. The hollow box with
        // a missing face is an open surface, the complete one is solid.
        assert!(soft_scene(".........", PAD, Some(&layer(10)), None).is_ok());
        assert!(soft_scene(".........", PAD, Some(&layer(12)), None).is_err());
    }

    #[test]
    fn placement_in_a_mesh_scene_needs_floor_and_room_for_the_body() {
        use crate::mesh_scene::{tests::patch, MeshScene};
        let floor = patch(&crate::mesh_scene::tests::square(5., 0.));
        // A 2 cm bar across x = 2 m, under the shell's 15 mm clearance plus
        // a few millimetres.
        let bar = patch(&[[2., 0., 0.02, 2.02, 0., 0.02, 2.02, 5., 0.02], [2., 0., 0.02, 2.02, 5., 0.02, 2., 5., 0.02]]);
        let ground = Ground { mesh: Some(Arc::new(MeshScene::new(floor, None, Some(bar)))), relief: None, regions: Vec::new() };
        let map = Lidar::new(20, 20, 0.25, &".".repeat(400), [1.0, 2.5, 0.0], 0, [0.0; 3])
            .unwrap()
            .attach_ground(Some(Arc::new(ground)))
            .unwrap();
        let band = body_band(&crate::robot::active().model);
        assert!(band[0] > 0.0 && band[0] < 0.02 && band[1] > 0.08, "{band:?}");
        assert!(map.can_place([0.0; 3], 0.1765));
        assert!(!map.can_place([0.9, 0.0, 0.0], 0.1765));
        assert!(map.can_place([0.6, 0.0, 0.0], 0.1765));
        // Off the mesh's floor.
        assert!(!map.can_place([-1.5, 0.0, 0.0], 0.1765));
        // The robot must stand on the mesh's floor to attach it.
        let away = Lidar::new(20, 20, 0.25, &".".repeat(400), [1.0, 2.5, 0.0], 0, [-1.5, 0.0, 0.0]).unwrap();
        let ground = Ground {
            mesh: Some(Arc::new(MeshScene::new(patch(&crate::mesh_scene::tests::square(5., 0.)), None, None))),
            relief: None,
            regions: Vec::new(),
        };
        assert!(away.attach_ground(Some(Arc::new(ground))).err().unwrap().contains("no floor under the robot"));
    }

    #[test]
    fn skirting_changes_placement_but_not_the_laser_return() {
        let grid = "...#".repeat(4);
        let start = [1.0, 2.0, std::f64::consts::FRAC_PI_2];
        let scan = Lidar::new(4, 4, 1.0, &grid, start, 0, [0.; 3]).unwrap();
        let ray = scan.cast([1., 2.], [1., 0.]);
        assert_eq!(ray, (2., true));
        assert!(scan.can_place([0., -1.82, 0.], 0.175));
        let xml = r#"<surface width="4" height="4" cell="1">
          <skirting x="2.994" y="1" x2="2.994" y2="3" height=".06" width=".012" friction=".4"/>
        </surface>"#;
        let relief = crate::surface::Surface::parse(xml, 4, 4, 1., &grid, start).unwrap();
        let scan = scan.attach_ground(Some(Arc::new(Ground { mesh: None, relief: Some(Arc::new(relief)), regions: Vec::new() }))).unwrap();
        assert_eq!(scan.cast([1., 2.], [1., 0.]), ray);
        assert!(!scan.ir_clear(0, [0., 0., 0.05], [0., -1.995, 0.05]));
        assert!(scan.ir_clear(0, [0., 0., 0.08], [0., -1.995, 0.08]));
        assert!(!scan.can_place([0., -1.82, 0.], 0.175));
        assert!(scan.can_place([0., -1.80, 0.], 0.175));
    }
}
