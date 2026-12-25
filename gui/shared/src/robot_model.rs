// SPDX-License-Identifier: Apache-2.0
//! A robot's 3D model: its joints' poses, the camera round it and the preview.
pub use crate::assets::*;
use crate::strings as s;
use crate::{background::Pending, err, root, Result};
pub use glam::{Mat4, Vec3};
use std::{
    collections::BTreeMap,
    path::PathBuf,
    sync::{Arc, Mutex},
};
use sweepersim_engine::{
    host::PhysicsRow,
    view::{rig_pose, robot_model, RobotMesh},
};

enum Slot {
    Reading(Pending<Result<Arc<Model>>>),
    Read(Result<Arc<Model>>),
}

/// The model of the robot that `--robot value` selects, read off the thread
/// that draws and kept: `None` until it is there. The first call starts the
/// reading.
pub fn shared(value: &str) -> Option<Result<Arc<Model>>> {
    static MODELS: Mutex<BTreeMap<String, Slot>> = Mutex::new(BTreeMap::new());
    let mut models = MODELS
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    let key = value.to_string();
    let slot = models
        .entry(key.clone())
        .or_insert_with(|| Slot::Reading(Pending::run(move || Model::load(&key).map(Arc::new))));
    if let Slot::Reading(reading) = slot {
        *slot = Slot::Read(reading.take()?);
    }
    match slot {
        Slot::Read(model) => Some(model.clone()),
        Slot::Reading(_) => None,
    }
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
        None => run.map_or(sweepersim_robots::default_robot().name, |s| {
            s.config.robot_value()
        }),
    }
}

impl Model {
    pub fn load(value: &str) -> Result<Self> {
        let description = description(value);
        let found = robot_model(&description)?;
        let folder = description.parent().unwrap_or(std::path::Path::new(""));
        let mut meshes = Vec::with_capacity(2);
        for mesh in &found.meshes {
            meshes.push(match mesh {
                RobotMesh::Files(half) => {
                    let manifest = std::fs::read(half.join("scene.json")).map_err(err)?;
                    let data = std::fs::read(half.join("mesh.bin")).map_err(err)?;
                    parse(&manifest, data, half)?
                }
                RobotMesh::Made { manifest, data } => {
                    parse(manifest.as_bytes(), data.clone(), folder)?
                }
            });
        }
        let figures = Figures {
            rpm: found.rpm,
            radius: found.radius as f32,
            height: found.height as f32,
        };
        let mut meshes = meshes.into_iter();
        let robot = meshes.next().ok_or(s::error_unknown_model())?;
        Ok(Self::new(found.profile, robot, meshes.next(), figures))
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
        if !model.station {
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
        let height = (w / aspect).max(h).max(140.) / c.zoom;
        let target = if c.plate { plate } else { Vec3::Z * z };
        let projection = if gl_depth {
            Mat4::perspective_rh_gl
        } else {
            Mat4::perspective_rh
        };
        let camera = projection(2. * (height / 2600.).atan(), aspect, 300., 3200.)
            * Mat4::look_at_rh(target + eye * 1300., target, eye.cross(right));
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
        let seconds = [s.motion.stats().brush_seconds; 2];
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
            [s.motion.stats().brush_seconds; 2]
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
        std::fs::remove_dir_all(&folder).unwrap();
        assert!(!own.station && own.plate.is_none());
        assert!((reach(&own, "Bumper") - 190.3).abs() < 1.);
        assert_eq!(name_of(file.to_str().unwrap()), "nobody.sdf");

        let robots = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robots");
        let shipped = Model::load(robots.join("s50/robot.sdf").to_str().unwrap()).unwrap();
        assert!(shipped.station && shipped.plate.is_some() && !shipped.images.is_empty());
        let k10 = robots.join("k10-plus/robot.sdf");
        let k10 = Model::load(k10.to_str().unwrap()).unwrap();
        for bone in ["Bumper", "Scanner", "Left", "Right", "SideA", "Main"] {
            assert!(k10.parts.iter().any(|p| p.bone == bone), "no {bone}");
        }
    }
}
