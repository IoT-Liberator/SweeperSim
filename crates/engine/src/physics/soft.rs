// SPDX-License-Identifier: Apache-2.0
//! Unilateral, rate-dependent contact on a mobile sack or a fixed padded
//! frame. The indentation field lives in material coordinates. Geometry,
//! sensor rays and the display read the same field. See docs/physics-models.md.
use crate::physics::dynamics::DT;
use rapier3d_f64::{parry::shape::SupportMap, prelude::*};
use std::{f64::consts::TAU, path::Path, sync::Arc};
use sweepersim_error::{Context, Error};

const WEIGHT: f64 = 9.80665;
pub const MAX_TRIANGLES: usize = 32768;

#[derive(Clone, Debug)]
pub struct Spec {
    pub pose: Pose,
    pub half: Vector,
    pub material: Material,
    pub sink: f64,
    pub recovery: f64,
    pub damping: f64,
    pub friction: f64,
    envelope: SharedShape,
    pub core: SharedShape,
    pub offset: Vector,
}

#[derive(Clone, Copy, Debug)]
pub enum Material {
    Sack {
        cut: f64,
        mass: f64,
        pull: f64,
        rim_sink: f64,
        retained: f64,
    },
    Foam {
        thickness: f64,
    },
}

/// XML declarations only. Both native preview and scene loading use this limit.
pub(crate) const MAX_FILE: u64 = 1 << 20;

pub fn load(path: &Path) -> Result<Vec<Spec>, Error> {
    use std::io::Read;
    let mut xml = String::new();
    std::fs::File::open(path)
        .and_then(|f| f.take(MAX_FILE + 1).read_to_string(&mut xml))
        .context(format!("soft {}: <soft>", path.display()))?;
    if xml.len() as u64 > MAX_FILE {
        return Err(Error::damaged(format!(
            "soft {}: <soft> exceeds {MAX_FILE} bytes",
            path.display()
        )));
    }
    parse(&xml).context(format!("soft {}", path.display()))
}

pub fn parse(xml: &str) -> Result<Vec<Spec>, Error> {
    let doc = roxmltree::Document::parse(xml).context("<soft>")?;
    let root = doc.root_element();
    if !root.has_tag_name("soft") || !root.attributes().is_empty() {
        return Err(Error::damaged("expected <soft>"));
    }
    let mut bodies: Vec<Spec> = Vec::new();
    let mut total = 0;
    for n in root.children().filter(|n| n.is_element()) {
        let kind = n.tag_name().name();
        let label = format!("<{kind}> #{}", bodies.len() + 1);
        let spec = parse_body(n).context(&label)?;
        total += if spec.kind() == 1 {
            SACK_FACES
        } else {
            BOX_FACES
        };
        if total > MAX_TRIANGLES {
            return Err(Error::damaged(format!(
                "{label}: <soft> exceeds {MAX_TRIANGLES} surface triangles"
            )));
        }
        for (i, other) in bodies.iter().enumerate() {
            if spec.penetrates(&other.pose, other) {
                return Err(Error::damaged(format!(
                    "{label} overlaps <{}> #{}",
                    other.element(),
                    i + 1
                )));
            }
        }
        bodies.push(spec);
    }
    if bodies.is_empty() {
        return Err(Error::damaged("<soft> requires at least one body"));
    }
    Ok(bodies)
}

fn parse_body(n: roxmltree::Node<'_, '_>) -> Result<Spec, Error> {
    let sack = match n.tag_name().name() {
        "sack" => true,
        "upholstery" => false,
        _ => return Err(Error::damaged("unknown soft body")),
    };
    for a in n.attributes() {
        match a.name() {
            "center" | "size" | "yaw" | "sink" | "recovery" | "damping" | "friction" => (),
            "mass" | "pull" | "rim_sink" | "retained" | "floor" if sack => (),
            "thickness" if !sack => (),
            name => return Err(Error::damaged(format!("unknown attribute {name}"))),
        }
    }
    if n.children().any(|c| c.is_element()) {
        return Err(Error::damaged("expected attributes only"));
    }
    let bounded = |name: &str, text: &str, min: f64, max: f64| {
        text.parse::<f64>()
            .ok()
            .filter(|v| (min..=max).contains(v))
            .ok_or_else(|| Error::damaged(format!("{name} must be finite and in [{min}, {max}]")))
    };
    let number = |name: &str, default: f64, min, max| {
        n.attribute(name)
            .map_or(Ok(default), |text| bounded(name, text, min, max))
    };
    let triple = |name: &str, min, max| -> Result<Vector, Error> {
        let mut words = n.attribute(name).unwrap_or("").split_whitespace();
        let count = || Error::damaged(format!("expected three numbers for {name}"));
        let mut result = Vector::ZERO;
        for i in 0..3 {
            result[i] = bounded(name, words.next().ok_or_else(count)?, min, max)?;
        }
        if words.next().is_some() {
            return Err(count());
        }
        Ok(result)
    };
    // Unmeasured furniture defaults and accepted modelling ranges (docs/scene-format.md).
    // Unlike dimensions and material parameters, poses are signed.
    let center = triple("center", -1000., 1000.)?;
    let half = triple("size", 0.05, 5.)? * 0.5;
    let pose = Pose::from_parts(
        center,
        Rotation::from_rotation_z(number("yaw", 0., -TAU, TAU)?),
    );
    let sink = if sack {
        number("sink", 0.036, 0.01, 0.15)?
    } else {
        number("sink", 0.006, 0.001, 0.1)?
    };
    let recovery = number("recovery", if sack { 3.5 } else { 0.09 }, 0.01, 600.)?;
    let friction = number("friction", if sack { 0.3 } else { 0.25 }, 0.01, 2.)?;
    let damping = number("damping", if sack { 5. } else { 2. }, 0.01, 40.)?;
    let material = if sack {
        let cut = number("floor", 0., -1000., 1000.)? - center.z;
        if cut < -half.z || half.z - cut < 0.01 {
            return Err(Error::damaged(
                "floor must intersect the ellipsoid and leave at least 0.01 m below its top",
            ));
        }
        Material::Sack {
            cut,
            mass: number("mass", 4., 0.25, 100.)?,
            pull: number("pull", 13., 0.1, 1000.)?,
            rim_sink: number("rim_sink", 0.055, 0.01, 0.15)?,
            retained: number("retained", 0.32, 0.01, 0.9)?,
        }
    } else {
        let thickness = number("thickness", 0.022, 0.002, 0.2)?;
        if thickness >= half.min_element() || sink >= thickness {
            return Err(Error::damaged(
                "require sink < thickness < smallest half size",
            ));
        }
        Material::Foam { thickness }
    };
    let (envelope, core, offset) = collision_shapes(half, material)?;
    Ok(Spec {
        pose,
        half,
        material,
        sink,
        recovery,
        damping,
        friction,
        envelope,
        core,
        offset,
    })
}

// Build both shapes while a failure can still identify the input element.
// They remain in material coordinates as the body moves or the world resets.
fn collision_shapes(
    h: Vector,
    material: Material,
) -> Result<(SharedShape, SharedShape, Vector), Error> {
    match material {
        Material::Foam { thickness: t } => Ok((
            SharedShape::cuboid(h.x, h.y, h.z),
            SharedShape::cuboid(h.x - t, h.y - t, h.z - t * 0.5),
            Vector::NEG_Z * (t * 0.5),
        )),
        Material::Sack { cut, .. } => {
            let points: Vec<_> = mesh_for(h, material).0.iter().map(|n| n.rest).collect();
            let envelope = SharedShape::convex_hull(&points)
                .ok_or_else(|| Error::damaged("size and floor give a degenerate sack envelope"))?;
            // Unmeasured packed plug defaults: top at 55% of remaining height,
            // radius 52% of the foot with a 10% minimum reference for a ball.
            let top = h.z * 0.55 + cut * 0.45;
            let small = h.x.min(h.y);
            let r = 0.52 * footprint(h, cut).max(if cut < 0. { 0.1 * small } else { 0. });
            let bottom = cut.max(-h.z * (1. - (r / small).powi(2)).sqrt());
            let z = (top - bottom) * 0.5;
            let mut plug = Vec::with_capacity(64);
            for i in 0..32 {
                let (s, c) = (TAU * i as f64 / 32.).sin_cos();
                for end in [-z, z] {
                    plug.push(Vector::new(r * c, r * s, end));
                }
            }
            let core = SharedShape::convex_hull(&plug)
                .ok_or_else(|| Error::damaged("size and floor give a degenerate packed plug"))?;
            Ok((envelope, core, Vector::Z * (bottom + z)))
        }
    }
}

fn footprint(h: Vector, cut: f64) -> f64 {
    h.x.min(h.y) * (1. - (cut / h.z).powi(2)).max(0.).sqrt()
}

// Exact tangency, e.g. a box seated on a floor, is legal. Contract only
// the query shape by 1e-8 about an interior point to absorb roundoff. For
// a high cut that point can be well above the centre of the ellipsoid.
struct Interior<'a>(&'a Spec);

impl SupportMap for Interior<'_> {
    fn local_support_point(&self, dir: Vector) -> Vector {
        self.0
            .local_support_point(dir)
            .lerp(self.0.interior(), 1e-8)
    }
}

impl Spec {
    pub fn element(&self) -> &'static str {
        match self.material {
            Material::Sack { .. } => "sack",
            Material::Foam { .. } => "upholstery",
        }
    }

    fn interior(&self) -> Vector {
        match self.material {
            Material::Sack { cut, .. } => Vector::Z * ((cut + self.half.z) * 0.5),
            Material::Foam { .. } => Vector::ZERO,
        }
    }

    pub fn penetrates(&self, pose: &Pose, other: &dyn SupportMap) -> bool {
        let relative = self.pose.inv_mul(pose);
        let query = Interior(self);
        // Parallel faces with a tiny gap can stall the iterative simplex
        // test. Use their exact support planes first, including the floor.
        let separate = |d: Vector| {
            query.local_support_point(d).dot(d) <= other.support_point(&relative, -d).dot(d)
        };
        for axis in [
            Vector::Z,
            Vector::X,
            Vector::Y,
            relative.rotation * Vector::X,
            relative.rotation * Vector::Y,
        ] {
            if separate(axis) || separate(-axis) {
                return false;
            }
        }
        rapier3d_f64::parry::query::details::intersection_test_support_map_support_map(
            &relative, &query, other,
        )
    }

    pub fn check_mesh(&self, scene: &crate::scene::mesh::MeshScene) -> Result<(), Error> {
        let bounds = Cuboid::new(self.half).compute_aabb(&self.pose);
        for (layer, shape) in scene.layers() {
            let triangles = shape
                .as_trimesh()
                .ok_or_else(|| Error::damaged("expected a triangle layer"))?;
            for (i, face) in triangles.triangles().enumerate() {
                if bounds.intersects(&face.compute_local_aabb())
                    && self.penetrates(&Pose::IDENTITY, &face)
                {
                    return Err(Error::damaged(format!(
                        "overlaps mesh {layer:?} triangle {i}"
                    )));
                }
            }
            if inside_solid(triangles, self.pose * self.interior())? {
                return Err(Error::damaged(format!(
                    "overlaps a closed solid in mesh {layer:?}"
                )));
            }
        }
        Ok(())
    }
}

// A complete enclosure has no triangle crossing the body. Check oriented
// closed components separately so an open wall in the same layer cannot
// conceal one. An outside point sees zero net solid angle, an inside point
// sees 4π. The mesh contract requires consistent outward winding.
fn inside_solid(mesh: &TriMesh, point: Vector) -> Result<bool, Error> {
    if !mesh.compute_local_aabb().contains_local_point(point) {
        return Ok(false);
    }
    let mut grouped = mesh.clone();
    grouped
        .set_flags(mesh.flags() | TriMeshFlags::CONNECTED_COMPONENTS)
        .map_err(|e| Error::damaged(e.to_string()).caused_by(e))?;
    let components = grouped
        .connected_components()
        .ok_or_else(|| Error::damaged("cannot group mesh triangles"))?;
    for range in components.ranges.windows(2) {
        let faces = &components.grouped_faces[range[0]..range[1]];
        let mut angle = 0.;
        let mut boundary = std::collections::BTreeSet::new();
        for &face in faces {
            let [i, j, k] = mesh.indices()[face as usize];
            for (a, b) in [(i, j), (j, k), (k, i)] {
                if !boundary.remove(&(b, a)) {
                    boundary.insert((a, b));
                }
            }
            let t = mesh.triangle(face);
            let [a, b, c] = [t.a, t.b, t.c].map(|p| (p - point).normalize_or_zero());
            angle += 2. * a.dot(b.cross(c)).atan2(1. + a.dot(b) + b.dot(c) + c.dot(a));
        }
        if boundary.is_empty() && angle.abs() > TAU {
            return Ok(true);
        }
    }
    Ok(false)
}

// Exact convex support of an axis-aligned ellipsoid cut flat by its
// supporting floor. When the unrestricted maximizer is below the cut,
// the maximum is on the ellipse of intersection.
impl SupportMap for Spec {
    fn local_support_point(&self, dir: Vector) -> Vector {
        let h = self.half;
        match self.material {
            Material::Foam { .. } => h * dir.signum(),
            Material::Sack { cut, .. } => {
                let v = dir * h;
                let p = h * v.normalize_or_zero();
                if p.z >= cut {
                    return p;
                }
                let radius = (1. - (cut / h.z).powi(2)).max(0.).sqrt();
                h * v.with_z(0.).normalize_or_zero() * radius + Vector::Z * cut
            }
        }
    }
}

impl Spec {
    pub fn kind(&self) -> u32 {
        match self.material {
            Material::Sack { .. } => 1,
            Material::Foam { .. } => 2,
        }
    }
    pub fn limit(&self) -> f64 {
        match self.material {
            // Unmeasured packing limit, as a fraction of the shortest radius.
            Material::Sack { .. } => self.half.min_element() * 0.48,
            Material::Foam { thickness } => thickness,
        }
    }
    // A dense bed of pellets occupies the area the bag actually rests
    // on. A light overhang can lift clear of a part before it gets there.
    pub fn footprint(&self) -> f64 {
        let Material::Sack { cut, .. } = self.material else {
            return 0.;
        };
        footprint(self.half, cut)
    }
    pub fn retained(&self) -> f64 {
        match self.material {
            Material::Sack { retained, .. } => retained,
            Material::Foam { .. } => 0.,
        }
    }

    /// Normal force (N) and recoverable spring potential (J). Depth is
    /// relative to the original envelope, set is the local permanent flow.
    pub fn elastic(&self, depth: f64, set: f64, nz: f64) -> (f64, f64) {
        let (scale, cubic) = match self.material {
            Material::Sack {
                rim_sink, retained, ..
            } => {
                let sink = self.sink + (rim_sink - self.sink) * nz.min(0.).powi(2);
                // Unmeasured cubic fraction at the reference load.
                (sink * (1. - retained), 0.42)
            }
            Material::Foam { thickness } => (self.sink, (self.sink / thickness).powi(2)),
        };
        let x = (depth.min(self.limit()) - set).max(0.) / scale;
        let force = WEIGHT * x * (1. - cubic + cubic * x * x);
        let energy = WEIGHT * scale * x * x * (0.5 * (1. - cubic) + 0.25 * cubic * x * x);
        (force, energy)
    }

    /// An isolated dashpot cannot reverse closing velocity in one step.
    /// The caller includes the point lever arm and simultaneous loads
    /// in inverse_mass. Both the skin and packed bed use this bound.
    pub fn damped(&self, force: f64, closing: f64, inverse_mass: f64) -> f64 {
        let c = (force * self.damping).min(1. / (DT * inverse_mass));
        (force + c * closing).max(0.)
    }
}

// Fixed, unmeasured tessellation defaults. The sack closes with two fans.
const N: usize = 64;
const RINGS: usize = 18;
const BASE_RINGS: usize = 5;
const SACK_FACES: usize = 2 * (RINGS + BASE_RINGS) * N;
const BOX: [usize; 3] = [32, 18, 8];
const BOX_FACES: usize = 4 * (32 * 18 + 32 * 8 + 18 * 8);

#[derive(Clone, Copy)]
struct Node {
    rest: Vector,
    normal: Vector,
    depth: f64,
    set: f64,
    // The recess that was unloaded last step. A second approach must
    // take up this gap before compressing the material again.
    free: f64,
    pressed: bool,
}

#[derive(Clone)]
pub struct Skin {
    pub kind: u32,
    pub pose: Pose,
    pub vertices: Arc<Vec<Vector>>,
    pub faces: Arc<Vec<[usize; 3]>>,
    pub half: Vector,
}

impl Skin {
    pub fn triangles(&self) -> impl Iterator<Item = [Vector; 3]> + '_ {
        self.faces
            .iter()
            .map(|f| f.map(|i| self.pose * self.vertices[i]))
    }

    pub fn ray(&self, at: Vector, dir: Vector, max: f64) -> Option<f64> {
        self.ray_between(self, 1., at, dir, max)
    }

    /// The cloth and the scanner are sampled at the same instant, even
    /// between two 400 Hz states. These bodies translate without rolling.
    pub fn ray_between(
        &self,
        before: &Skin,
        u: f64,
        at: Vector,
        dir: Vector,
        max: f64,
    ) -> Option<f64> {
        let mut pose = self.pose;
        pose.translation = before.pose.translation.lerp(pose.translation, u);
        let ray = Ray::new(
            pose.inverse_transform_point(at),
            pose.rotation.inverse() * dir,
        );
        Cuboid::new(self.half).cast_local_ray(&ray, max, true)?;
        let mut nearest = None;
        let moving = !Arc::ptr_eq(&before.vertices, &self.vertices) && u < 1.;
        for face in self.faces.iter() {
            let [a, b, c] = face.map(|i| {
                if moving {
                    before.vertices[i].lerp(self.vertices[i], u)
                } else {
                    self.vertices[i]
                }
            });
            if let Some(t) =
                Triangle::new(a, b, c).cast_local_ray(&ray, nearest.unwrap_or(max), false)
            {
                nearest = Some(t);
            }
        }
        nearest
    }
}

pub struct Furnishing {
    pub spec: Spec,
    pub skin: Skin,
    pub velocity: Vector,
    pub envelope: SharedShape,
    pub core: ColliderHandle,
    nodes: Vec<Node>,
    decay: f64,
    active: Vec<usize>,
    #[cfg(test)]
    pub stats: Stats,
}

#[cfg(test)]
#[derive(Default, Debug, Clone, Copy, PartialEq)]
pub struct Stats {
    pub dent: f64,
    pub shift: [f64; 2],
    pub bumper: f64,
    pub cap: f64,
    pub energy: f64,
    pub work: f64,
    pub compression: f64,
    pub load: f64,
    pub lift: f64,
}

fn mesh(spec: &Spec) -> (Vec<Node>, Vec<[usize; 3]>) {
    mesh_for(spec.half, spec.material)
}

fn mesh_for(h: Vector, material: Material) -> (Vec<Node>, Vec<[usize; 3]>) {
    let mut nodes = Vec::new();
    let mut faces = Vec::new();
    let mut node = |rest, normal| {
        let index = nodes.len();
        nodes.push(Node {
            rest,
            normal,
            depth: 0.,
            set: 0.,
            free: 0.,
            pressed: false,
        });
        index
    };
    match material {
        Material::Sack { cut, .. } => {
            let a = (cut / h.z).asin();
            let base = node(Vector::Z * cut, -Vector::Z);
            let top = node(Vector::Z * h.z, Vector::Z);
            // The flat base also needs samples: a fold may run from
            // the overhang onto the area supporting the filling.
            for j in 0..BASE_RINGS {
                let r = a.cos() * (j + 1) as f64 / (BASE_RINGS + 1) as f64;
                for i in 0..N {
                    let (s, c) = (TAU * i as f64 / N as f64).sin_cos();
                    let k = node(Vector::new(r * c * h.x, r * s * h.y, cut), -Vector::Z);
                    let next = if i + 1 == N { k + 1 - N } else { k + 1 };
                    if j == 0 {
                        faces.push([base, next, k]);
                    }
                    faces.extend([[k, next, next + N], [k, next + N, k + N]]);
                }
            }
            for j in 0..RINGS {
                let lat = a + (TAU * 0.25 - a) * j as f64 / RINGS as f64;
                for i in 0..N {
                    let (s, c) = (TAU * i as f64 / N as f64).sin_cos();
                    let p = h * Vector::new(lat.cos() * c, lat.cos() * s, lat.sin());
                    let k = node(p, (p / (h * h)).normalize());
                    let next = if i + 1 == N { k + 1 - N } else { k + 1 };
                    if j + 1 == RINGS {
                        faces.push([k, next, top]);
                    } else {
                        faces.extend([[k, next, next + N], [k, next + N, k + N]]);
                    }
                }
            }
        }
        Material::Foam { .. } => {
            // One material point per lattice site, including the edges
            // and corners. All incident faces share its displacement,
            // recess and recovery along their normal bisector.
            let mut ids = std::collections::BTreeMap::new();
            for axis in 0..3 {
                let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
                let (cols, rows) = (BOX[u], BOX[v]);
                for side in [0, BOX[axis]] {
                    let mut grid = Vec::with_capacity((cols + 1) * (rows + 1));
                    for j in 0..=rows {
                        for i in 0..=cols {
                            let mut index = [0; 3];
                            index[axis] = side;
                            index[u] = i;
                            index[v] = j;
                            grid.push(*ids.entry(index).or_insert_with(|| {
                                let mut p = Vector::ZERO;
                                let mut n = Vector::ZERO;
                                for a in 0..3 {
                                    p[a] = 2. * index[a] as f64 / BOX[a] as f64 - 1.;
                                    if index[a] == 0 || index[a] == BOX[a] {
                                        n[a] = p[a];
                                    }
                                }
                                node(h * p, n.normalize())
                            }));
                            if i > 0 && j > 0 {
                                let k = grid.len() - 1;
                                let [a, b, c, d] =
                                    [k - cols - 2, k - cols - 1, k, k - 1].map(|l| grid[l]);
                                if side == 0 {
                                    faces.extend([[b, a, c], [c, a, d]]);
                                } else {
                                    faces.extend([[a, b, c], [a, c, d]]);
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    (nodes, faces)
}

impl Furnishing {
    pub fn new(spec: Spec) -> Self {
        let (nodes, faces) = mesh(&spec);
        let points: Vec<_> = nodes.iter().map(|n| n.rest).collect();
        let h = spec.half;
        let envelope = spec.envelope.clone();
        let skin = Skin {
            kind: spec.kind(),
            pose: spec.pose,
            vertices: Arc::new(points),
            faces: Arc::new(faces),
            half: h,
        };
        let decay = (-DT / spec.recovery).exp();
        Self {
            spec,
            skin,
            nodes,
            velocity: Vector::ZERO,
            envelope,
            core: ColliderHandle::invalid(),
            active: Vec::new(),
            decay,
            #[cfg(test)]
            stats: Stats::default(),
        }
    }

    /// Positive compression lowers the free surface. A smooth compact
    /// footprint spreads it to adjacent cloth, with permanent flow only
    /// where the material actually took a deeper impression.
    pub fn press(&mut self, local: Vector, normal: Vector, depth: f64) -> f64 {
        let depth = depth.min(self.spec.limit());
        let retained = self.spec.retained();
        // Unmeasured lateral spread of a press (metres) and angular cutoff.
        let radius = if self.skin.kind == 1 { 0.18 } else { 0.115 };
        let mut set: f64 = 0.;
        let vertices = Arc::make_mut(&mut self.skin.vertices);
        for (i, n) in self.nodes.iter_mut().enumerate() {
            let r2 = n.rest.distance_squared(local) / (radius * radius);
            if r2 >= 1. || n.normal.dot(normal) < 0.5 {
                continue;
            }
            let w = (1. - r2).powi(2);
            let local_depth = depth * w;
            if n.depth == 0. {
                self.active.push(i);
            }
            n.depth = n.depth.max(local_depth);
            n.set = n.set.max(retained * local_depth);
            n.pressed = true;
            set = set.max(n.set.max(n.free) * w);
            vertices[i] = n.rest - n.normal * n.depth;
        }
        set.max(retained * depth)
    }

    /// Resolve cloth samples between the load-bearing patches. A
    /// massless fold drapes over the links without adding another spring
    /// or contributing permanent flow. Its displacement relaxes normally.
    pub fn drape(
        &mut self,
        shape: &dyn rapier3d_f64::parry::shape::Shape,
        part: &Pose,
        keep: impl Fn(Vector) -> bool,
    ) {
        let local = self.skin.pose.inv_mul(part);
        let bounds = shape.compute_aabb(&local);
        let limit = self.spec.limit();
        let p = local.inverse();
        for (i, n) in self.nodes.iter_mut().enumerate() {
            let at = self.skin.vertices[i];
            if at.cmplt(bounds.mins).any() || at.cmpgt(bounds.maxs).any() {
                continue;
            }
            let point = p * at;
            if !keep(point) || !shape.contains_local_point(point) {
                continue;
            }
            let inward = p.rotation * -n.normal;
            let ray = Ray::new(point, inward);
            if let Some(exit) = shape.cast_local_ray(&ray, f64::MAX, false) {
                let depth = (n.depth + exit).min(limit);
                if depth <= n.depth {
                    continue;
                }
                if n.depth == 0. {
                    self.active.push(i);
                }
                // This was an end-of-step contact too. Do not treat
                // the cloth draped by that contact as unloaded next step.
                n.pressed = true;
                n.depth = depth;
                Arc::make_mut(&mut self.skin.vertices)[i] = n.rest - n.normal * depth;
            }
        }
    }

    pub fn relax(&mut self) {
        if self.active.is_empty() {
            return;
        }
        let vertices = Arc::make_mut(&mut self.skin.vertices);
        self.active.retain(|&i| {
            let n = &mut self.nodes[i];
            n.depth = n.set + (n.depth - n.set) * self.decay;
            n.free = if n.pressed {
                n.set + (n.free - n.set).max(0.) * self.decay
            } else {
                n.depth
            };
            n.pressed = false;
            if n.depth < 1e-10 {
                n.depth = 0.;
                n.free = 0.;
            }
            vertices[i] = n.rest - n.normal * n.depth;
            n.depth > 0.
        });
    }

    #[cfg(test)]
    pub fn measured(&self) -> Stats {
        let mut stats = self.stats;
        for &i in &self.active {
            let n = self.nodes[i];
            stats.dent = stats.dent.max(n.depth);
            stats.lift = stats.lift.max(-n.normal.z * n.depth);
        }
        let delta = self.skin.pose.translation - self.spec.pose.translation;
        stats.shift = [delta.x, delta.y];
        if let Material::Sack { mass, .. } = self.spec.material {
            stats.energy += 0.5 * mass * self.velocity.length_squared();
        }
        stats
    }
}

impl Skin {
    pub fn rest(spec: &Spec) -> Self {
        let (nodes, faces) = mesh(spec);
        Self {
            kind: spec.kind(),
            pose: spec.pose,
            half: spec.half,
            vertices: Arc::new(nodes.iter().map(|n| n.rest).collect()),
            faces: Arc::new(faces),
        }
    }
}

impl Spec {
    pub fn overlaps(&self, x: f64, y: f64, z: f64, band: [f64; 2], radius: f64) -> bool {
        let half = (band[1] - band[0]) * 0.5;
        let pose = Pose::from_parts(
            Vector::new(x, y, z + band[0] + half),
            Rotation::from_rotation_x(TAU * 0.25),
        );
        let shape = Cylinder::new(half, radius);
        rapier3d_f64::parry::query::details::contact_support_map_support_map(
            &self.pose.inv_mul(&pose),
            self,
            &shape,
            0.,
        )
        .is_some_and(|c| c.dist < 0.)
    }
}

#[cfg(test)]
mod tests;
