// SPDX-License-Identifier: Apache-2.0
//! A robot's 3D model: its joints' poses, the camera round it and the preview.
pub use crate::joined_meshes::*;
use crate::strings as s;
use crate::{background::Pending, root, Result};
pub use glam::{Mat4, Vec3};
use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicU64, Ordering},
        Arc, Mutex, MutexGuard, Weak,
    },
    time::SystemTime,
};
use sweepersim_engine::{
    host::PhysicsRow,
    view::{rig_pose, robot_model},
};

/// The files a model is read from, with their sizes and times.
type Stamp = Vec<(PathBuf, u64, Option<SystemTime>)>;

fn stamp(description: &Path) -> Stamp {
    let folder = description.parent().unwrap_or(Path::new(""));
    let mut files = vec![description.to_path_buf()];
    for mesh in ["robot", "dock"] {
        if let Ok(entries) = std::fs::read_dir(folder.join(mesh)) {
            files.extend(entries.flatten().map(|e| e.path()));
        }
    }
    files.sort();
    files
        .into_iter()
        .filter_map(|file| {
            let found = std::fs::metadata(&file).ok()?;
            Some((file, found.len(), found.modified().ok()))
        })
        .collect()
}

/// What is known of one `--robot` value. The model itself belongs to whoever
/// draws it, and goes with the last of them.
#[derive(Default)]
struct Slot {
    /// The count of [`read_again`] at the last look at the files.
    at: u64,
    stamp: Stamp,
    read: Option<Result<Weak<Model>>>,
    reading: Option<Pending<(Stamp, Result<Arc<Model>>)>>,
}

impl Slot {
    fn held(&self) -> Option<Result<Arc<Model>>> {
        match self.read.as_ref()? {
            Ok(model) => model.upgrade().map(Ok),
            Err(why) => Some(Err(why.clone())),
        }
    }
}

static AGAIN: AtomicU64 = AtomicU64::new(0);

fn slots() -> MutexGuard<'static, BTreeMap<String, Slot>> {
    static SLOTS: Mutex<BTreeMap<String, Slot>> = Mutex::new(BTreeMap::new());
    SLOTS
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// Look at the files of every model again when it is next asked for: a session
/// starts.
pub fn read_again() {
    AGAIN.fetch_add(1, Ordering::Relaxed);
}

/// The model of the robot that `--robot value` selects: `None` until it is
/// there. Files are looked at and read off the thread that draws; while a
/// changed one is read, the model before it is returned.
pub fn shared(value: &str) -> Option<Result<Arc<Model>>> {
    let mut slots = slots();
    let slot = slots.entry(value.to_string()).or_default();
    if let Some((stamp, model)) = slot.reading.as_ref().and_then(Pending::take) {
        slot.reading = None;
        slot.stamp = stamp;
        slot.read = Some(model.as_ref().map(Arc::downgrade).map_err(String::clone));
        return Some(model);
    }
    let held = slot.held();
    let now = AGAIN.load(Ordering::Relaxed);
    if slot.reading.is_none() && (held.is_none() || slot.at != now) {
        slot.at = now;
        let (key, before, kept) = (value.to_string(), slot.stamp.clone(), held.clone());
        slot.reading = Some(Pending::run(move || {
            let found = stamp(&description(&key));
            let model = match kept {
                Some(kept) if found == before => kept,
                _ => Model::load(&key).map(Arc::new),
            };
            (found, model)
        }));
    }
    held
}

/// Why a mesh file of the robot that `--robot value` selects is not drawn, of
/// a model that is drawn now.
pub fn fault(value: &str) -> Option<String> {
    let held = slots().get(value)?.held()?;
    held.ok()?.fault.clone()
}

/// The built-in robot that `--robot value` names.
fn built_in(value: &str) -> Option<&'static Entry> {
    let key = |name: &str| name.to_ascii_lowercase().replace('_', "-");
    ROBOTS.iter().find(|r| key(r.name) == key(value))
}

/// The description's file of the robot that `--robot value` selects.
fn description(value: &str) -> PathBuf {
    match built_in(value) {
        Some(robot) => root().join("robots").join(robot.dir).join("robot.sdf"),
        None => PathBuf::from(value),
    }
}

/// What the robot that `--robot value` selects is called.
pub fn name_of(value: &str) -> String {
    match built_in(value) {
        Some(robot) => robot.title.to_string(),
        None => description(value)
            .file_name()
            .map_or_else(|| value.to_string(), |n| n.to_string_lossy().into_owned()),
    }
}

/// The robot a view shows: the one picked in the list, else the run's.
pub fn drawn<'a>(camera: Camera, run: Option<&'a crate::Session>) -> &'a str {
    match by_id(camera.model) {
        Some(picked) => picked.name,
        None => run.map_or(sweepersim_robot_catalog::default_robot().name, |s| {
            s.config.robot_value()
        }),
    }
}

/// `run`, where the robot that `camera` shows is the one it runs.
pub fn run_of_drawn(camera: Camera, run: Option<&crate::Session>) -> Option<&crate::Session> {
    run.filter(|s| {
        by_id(camera.model).is_none_or(|picked| {
            built_in(s.config.robot_value()).is_some_and(|own| own.name == picked.name)
        })
    })
}

impl Model {
    pub fn load(value: &str) -> Result<Self> {
        let found = robot_model(&description(value))?;
        let figures = Figures {
            rpm: found.rpm,
            radius: found.radius as f32,
            height: found.height as f32,
            fitted_at_start: found.fitted_at_start,
        };
        Ok(Self::new(
            found.profile,
            found.robot,
            found.station,
            figures,
            found.fault,
        ))
    }
    /// The removable parts on the robot as `run`, a run of it, has them;
    /// without one, as a run starts.
    pub fn fitted(&self, run: Option<&crate::Session>) -> [bool; 3] {
        run.map_or(self.figures.fitted_at_start, crate::Session::fitted)
    }
    pub fn pose(
        &self,
        frame: &PhysicsRow,
        live: bool,
        seconds: [f64; 2],
    ) -> Result<([Mat4; 18], bool)> {
        let neutral = PhysicsRow {
            model: self.id,
            ..Default::default()
        };
        let p = if frame.model == self.id && frame.sequence != 0 {
            frame
        } else {
            &neutral
        };
        let (out, light) = rig_pose(
            self.id,
            p,
            live && p.sequence != 0,
            &self.pivots,
            self.figures.rpm,
            seconds,
        )
        .ok_or_else(s::fault_joint_transform_failed)?;
        Ok((out.map(|a| Mat4::from_cols_array(&a)), light))
    }
}
pub fn triangle(data: &mut Vec<[f32; 9]>, tri: &[f32], rgb: [f32; 3]) {
    let a = Vec3::from_slice(tri);
    let b = Vec3::from_slice(&tri[3..]);
    let c = Vec3::from_slice(&tri[6..]);
    let n = (b - a).cross(c - a).normalize_or_zero();
    for p in [a, b, c] {
        data.push([p.x, p.y, p.z, n.x, n.y, n.z, rgb[0], rgb[1], rgb[2]])
    }
}

use std::f32::consts::PI;
#[derive(Clone, Copy, PartialEq)]
pub struct Camera {
    pub yaw: f32,
    pub tilt: f32,
    pub zoom: f32,
    pub subject: usize,
    pub model: u32,
    pub plate: bool,
}
impl Default for Camera {
    fn default() -> Self {
        Self {
            yaw: -0.83,
            tilt: 0.59,
            zoom: 1.,
            subject: 1,
            model: 0,
            plate: false,
        }
    }
}
impl Camera {
    pub fn preset(&mut self, mode: u32) {
        self.plate = mode == 3;
        if self.plate {
            self.subject = 0;
        }
        self.yaw = if mode == 0 {
            -0.83
        } else if self.subject == 2 {
            -1.42
        } else if mode == 1 {
            -PI
        } else {
            0.
        };
        self.tilt = match mode {
            0 => 0.59,
            1 => PI / 2.,
            _ => -PI / 2.,
        };
        self.zoom = if self.plate { 6. } else { 1. };
    }
    pub fn orbit(&mut self, x: f64, y: f64) {
        self.plate = false;
        self.yaw += x as f32 * 0.012;
        self.tilt = (self.tilt + y as f32 * 0.012).clamp(-PI / 2., PI / 2.);
    }
    pub fn scale(&mut self, f: f64) {
        self.zoom = (self.zoom * f as f32).clamp(0.25, 10.)
    }
}

pub struct Frame {
    pub camera: Mat4,
    pub eye: Vec3,
    pub links: [Option<Mat4>; 18],
}
impl Camera {
    pub fn frame(
        self,
        model: &Model,
        aspect: f32,
        p: &PhysicsRow,
        live: bool,
        time: [f64; 2],
        gl_depth: bool,
    ) -> Result<Frame> {
        let mut c = self;
        if model.station.is_none() {
            c.subject = 0;
        }
        let plate = model
            .plate
            .map_or(Vec3::ZERO, |p| Vec3::from_array(p.center));
        let (poses, beam) = model.pose(p, live, time)?;
        let (s, k) = c.yaw.sin_cos();
        let right = Vec3::new(-s, k, 0.);
        let front = Vec3::new(k, s, 0.);
        let eye = front * c.tilt.cos() + Vec3::Z * c.tilt.sin();
        let (a, b) = (c.tilt.cos().abs(), c.tilt.sin().abs());
        let (w, h, z) = match c.subject {
            1 => (640., 209. * a + 460. * b, 45.),
            0 => (
                model.figures.radius * 2.7,
                138. * a + model.figures.radius * 2.46 * b,
                model.figures.height / 2.,
            ),
            _ => (244., 151. * a + 245. * b, 48.),
        };
        let stand = Mat4::from_translation(if c.subject == 1 {
            -right * 106.
        } else {
            Vec3::ZERO
        });
        let dock = Mat4::from_translation(if c.subject == 1 {
            right * 196. - front * 88.
        } else {
            Vec3::ZERO
        }) * Mat4::from_rotation_z(PI - 1.42);
        let mut height = (w / aspect).max(h).max(140.);
        let mut target = if c.plate { plate } else { Vec3::Z * z };
        if let Some(station) = model.station.filter(|_| c.subject != 0 && !c.plate) {
            // The picture's height that holds the station, seen from 1300 mm.
            let need = |target: Vec3| {
                (0..8).fold(0f32, |most, corner| {
                    let at = std::array::from_fn(|k| station[corner >> k & 1][k]);
                    let from = dock.transform_point3(Vec3::from_array(at)) - target;
                    let across = from.dot(right).abs() / aspect;
                    let along = from.dot(eye.cross(right)).abs().max(across);
                    most.max(2. * along * 1300. / (1300. - from.dot(eye)))
                }) * 1.05
            };
            // One that does not fit is looked at higher up, and from as far as it needs.
            if need(target) > height {
                target.z = target.z.max(station[1].z / 2.);
                height = height.max(need(target));
            }
        }
        let height = height / c.zoom;
        let projection = if gl_depth {
            Mat4::perspective_rh_gl
        } else {
            Mat4::perspective_rh
        };
        let camera = projection(2. * (height / 2600.).atan(), aspect, 300., 3200.)
            * Mat4::look_at_rh(target + eye * 1300., target, eye.cross(right));
        let links = std::array::from_fn(|j| {
            if (c.subject != 1 && (j == 12) != (c.subject == 2)) || (!beam && matches!(j, 4 | 15)) {
                None
            } else if j == 12 {
                Some(dock)
            } else {
                Some(stand * poses[j])
            }
        });
        Ok(Frame { camera, eye, links })
    }
}
impl Model {
    /// The joints of the robot where the run has it in its scene: each from the
    /// model's millimetres to the scene's metres, none for what is not there.
    pub fn in_scene(&self, s: &crate::Session) -> Result<[Option<Mat4>; 18]> {
        let robot = Camera {
            subject: 0,
            ..Default::default()
        };
        let seconds = s.motion.stats().brush_seconds;
        let frame = robot.frame(self, 1., &s.motion.latest, s.running(), seconds, false)?;
        let [x, y, yaw] = s.live.pose.map(|v| v as f32);
        let world = Mat4::from_translation(Vec3::new(x, y, 0.))
            * Mat4::from_rotation_z(yaw)
            * Mat4::from_scale(Vec3::splat(0.001));
        Ok(frame.links.map(|link| link.map(|joint| world * joint)))
    }
}
/// Local preview controls only advance the example model. Live joint time
/// always comes from the same runtime history as the physics inspector.
#[derive(Clone, Copy, PartialEq)]
pub struct Preview {
    pub enabled: [bool; 2],
    pub slow: bool,
    elapsed: [f64; 2],
}
impl Default for Preview {
    fn default() -> Self {
        Self {
            enabled: [true; 2],
            slow: false,
            elapsed: [0.; 2],
        }
    }
}
impl Preview {
    pub fn reset(&mut self) {
        self.elapsed = [0.; 2]
    }
    pub fn active(camera: Camera, s: &crate::Session) -> bool {
        camera.model != 0 && camera.model != s.motion.latest.model
    }
    pub fn advance(&mut self, camera: Camera, s: &crate::Session, dt: f64) {
        if Self::active(camera, s) {
            for (t, enabled) in self.elapsed.iter_mut().zip(self.enabled) {
                if enabled {
                    *t += dt * if self.slow { 0.1 } else { 1. }
                }
            }
        }
    }
    pub fn seconds(&self, camera: Camera, s: &crate::Session) -> [f64; 2] {
        if Self::active(camera, s) {
            self.elapsed
        } else {
            s.motion.stats().brush_seconds
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// How far the parts of `bone` reach ahead, mm.
    fn reach(model: &Model, bone: &str) -> f32 {
        let mut far = f32::MIN;
        for part in model.parts.iter().filter(|p| p.bone == bone) {
            let start = part.first_index * 4;
            for index in model.indices[start..start + part.index_count * 4].chunks_exact(4) {
                let at = u32::from_le_bytes(index.try_into().unwrap()) as usize * 32;
                far = far.max(f32::from_le_bytes(
                    model.vertices[at..at + 4].try_into().unwrap(),
                ));
            }
        }
        far
    }

    #[test]
    fn a_robot_of_ones_own_is_drawn_from_its_shapes() {
        let folder = std::env::temp_dir().join(format!("sweepersim-drawn-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        let file = folder.join("nobody.sdf");
        let sdf = ROBOTS[0]
            .sdf
            .replace("<model name=\"roborock_s50\">", "<model name=\"nobody\">")
            .replace("<radius>0.1765</radius>", "<radius>0.19</radius>");
        std::fs::write(&file, sdf).unwrap();
        let own = Model::load(file.to_str().unwrap()).unwrap();
        // A robot with one processor and no scanner cap of the S50's kind.
        let k10 = folder.join("k10.sdf");
        std::fs::write(
            &k10,
            ROBOTS.iter().find(|r| r.dir == "k10-plus").unwrap().sdf,
        )
        .unwrap();
        let k10 = Model::load(k10.to_str().unwrap()).unwrap();
        std::fs::remove_dir_all(&folder).unwrap();
        assert!(own.station.is_none() && own.plate.is_none());
        assert!((reach(&own, "Bumper") - 190.3).abs() < 1.);
        assert_eq!(name_of(file.to_str().unwrap()), "nobody.sdf");

        let robots = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robots");
        let shipped = Model::load(robots.join("s50/robot.sdf").to_str().unwrap()).unwrap();
        assert!(shipped.station.is_some() && shipped.plate.is_some() && !shipped.images.is_empty());
        for bone in ["Bumper", "Scanner", "Left", "Right", "SideA", "Main"] {
            assert!(k10.parts.iter().any(|p| p.bone == bone), "no {bone}");
        }
    }

    fn shipped_model(dir: &str) -> Model {
        let file = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../robots")
            .join(dir)
            .join("robot.sdf");
        Model::load(file.to_str().unwrap()).unwrap()
    }

    #[test]
    fn every_view_holds_the_station_whole() {
        for robot in &ROBOTS {
            let model = shipped_model(robot.dir);
            if model.station.is_none() {
                continue;
            }
            for (subject, mode, aspect) in [1, 2]
                .iter()
                .flat_map(|&s| [0, 1, 2].map(move |m| (s, m)))
                .flat_map(|(s, m)| [1., 1.6, 2.2].map(move |a| (s, m, a)))
            {
                let mut camera = Camera {
                    subject,
                    ..Default::default()
                };
                camera.preset(mode);
                let frame = camera
                    .frame(&model, aspect, &Default::default(), false, [0.; 2], false)
                    .unwrap();
                for part in model
                    .parts
                    .iter()
                    .filter(|p| ["Dock", "Case"].contains(&p.bone.as_str()))
                {
                    let joint = BONES.iter().position(|b| *b == part.bone).unwrap();
                    let Some(link) = frame.links[joint] else {
                        continue;
                    };
                    let place = frame.camera * link;
                    let start = part.first_index * 4;
                    for index in model.indices[start..start + part.index_count * 4].chunks_exact(4)
                    {
                        let at = u32::from_le_bytes(index.try_into().unwrap()) as usize * 32;
                        let point = std::array::from_fn(|k| {
                            let from = at + 4 * k;
                            f32::from_le_bytes(model.vertices[from..from + 4].try_into().unwrap())
                        });
                        let seen = place.project_point3(Vec3::from_array(point));
                        assert!(
                            seen.x.abs() <= 1. && seen.y.abs() <= 1.,
                            "{}: subject {subject}, view {mode}, aspect {aspect}: {seen}",
                            robot.name
                        );
                    }
                }
            }
        }
    }

    /// A robot of the user's own: the S50's description beside a mesh of one
    /// triangle, `x` millimetres ahead.
    fn own_robot(name: &str, x: f32) -> PathBuf {
        let folder = std::env::temp_dir().join(format!("sweepersim-{name}-{}", std::process::id()));
        std::fs::create_dir_all(folder.join("robot")).unwrap();
        std::fs::write(folder.join("robot.sdf"), ROBOTS[0].sdf).unwrap();
        let manifest = r#"{"version": 1, "id": 1, "vertexCount": 3, "indexCount": 3,
            "parts": [{"bone": "Case", "material": 0, "firstIndex": 0, "indexCount": 3}],
            "materials": [{"color": [1, 1, 1, 1], "emission": [0, 0, 0], "metalness": 0, "roughness": 1, "texture": null}],
            "pivots": {"Case": [0, 0, 0]}}"#;
        std::fs::write(folder.join("robot/scene.json"), manifest).unwrap();
        triangle_file(&folder, x);
        folder.join("robot.sdf")
    }

    fn triangle_file(folder: &std::path::Path, x: f32) {
        let mut data = Vec::new();
        for at in [[x, 0., 0.], [x, 1., 0.], [x, 0., 1.]] {
            data.extend(
                at.into_iter()
                    .chain([1., 0., 0., 0., 0.])
                    .flat_map(f32::to_le_bytes),
            );
        }
        data.extend([0u32, 1, 2].into_iter().flat_map(u32::to_le_bytes));
        std::fs::write(folder.join("robot/mesh.bin"), data).unwrap();
    }

    fn until_read(value: &str) -> Result<Arc<Model>> {
        for _ in 0..1000 {
            if let Some(model) = shared(value) {
                return model;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        panic!("the model was not read");
    }

    #[test]
    fn a_broken_mesh_of_ones_own_leaves_the_robot_drawn_from_its_shapes() {
        let file = own_robot("broken", 100.);
        let folder = file.parent().unwrap();
        std::fs::write(folder.join("robot/mesh.bin"), b"short").unwrap();
        let model = Model::load(file.to_str().unwrap());
        std::fs::remove_dir_all(folder).unwrap();
        let model = model.unwrap_or_else(|why| panic!("no model: {why}"));
        assert!(reach(&model, "Bumper") > 170.);
    }

    #[test]
    fn a_changed_mesh_is_read_again_and_what_nothing_shows_is_let_go() {
        let file = own_robot("changed", 100.);
        let folder = file.parent().unwrap();
        let value = file.to_str().unwrap();
        let first = until_read(value).unwrap();
        assert!((reach(&first, "Case") - 100.).abs() < 0.01);
        let held = Arc::downgrade(&first);
        drop(first);
        assert!(
            held.upgrade().is_none(),
            "a model that nothing shows is kept"
        );
        triangle_file(folder, 200.);
        let second = until_read(value).unwrap();
        std::fs::remove_dir_all(folder).unwrap();
        assert!((reach(&second, "Case") - 200.).abs() < 0.01);
    }
}
