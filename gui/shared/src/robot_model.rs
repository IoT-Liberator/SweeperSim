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
    view::{rig_pose, robot_model, MAIN_BRUSH, SIDE_BRUSH},
};

/// The files a model is read from, with their sizes and times.
type Stamp = Vec<(PathBuf, u64, Option<SystemTime>)>;

fn stamp(description: &Path, station: Option<&Path>) -> Stamp {
    let folder = description.parent().unwrap_or(Path::new(""));
    let mut files = vec![description.to_path_buf()];
    files.extend(station.map(Path::to_path_buf));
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

/// A `--robot` value and the description of the station that stands in for one
/// it has no drawing of.
type Key = (String, Option<PathBuf>);

fn slots() -> MutexGuard<'static, BTreeMap<Key, Slot>> {
    static SLOTS: Mutex<BTreeMap<Key, Slot>> = Mutex::new(BTreeMap::new());
    SLOTS
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// Look at the files of every model again when it is next asked for: a session
/// starts.
pub fn read_again() {
    AGAIN.fetch_add(1, Ordering::Relaxed);
}

/// A model of `value` is being read and nobody has taken it yet: draw again.
pub fn reading(value: &str) -> bool {
    let slots = slots();
    let mut of_it = slots.iter().filter(|(key, _)| key.0 == value);
    of_it.any(|(_, slot)| slot.reading.is_some())
}

/// The model of the robot that `--robot value` selects, at the station that
/// `station` describes: `None` until it is there. Files are looked at and read
/// off the thread that draws; while a changed one is read, the model before it
/// is returned.
pub fn shared(value: &str, station: Option<&Path>) -> Option<Result<Arc<Model>>> {
    let mut slots = slots();
    let key: Key = (value.to_string(), station.map(Path::to_path_buf));
    let slot = slots.entry(key.clone()).or_default();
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
        let (before, kept) = (slot.stamp.clone(), held.clone());
        slot.reading = Some(Pending::run(move || {
            let (value, station) = key;
            let found = stamp(&description(&value), station.as_deref());
            let model = match kept {
                Some(kept) if found == before => kept,
                _ => Model::load(&value, station.as_deref()).map(Arc::new),
            };
            (found, model)
        }));
    }
    held
}

/// Why a mesh file of the robot that `--robot value` selects is not drawn, of
/// a model that is drawn now.
pub fn fault(value: &str) -> Option<String> {
    let slots = slots();
    let mut models = slots.iter().filter(|((of, _), _)| of == value);
    models.find_map(|(_, slot)| slot.held()?.ok()?.fault.clone())
}

/// The model id that the line `line` of a 3D Model picker stands for, where the
/// first line follows the run and the robots come after it; 0 is that first one.
pub fn picked(line: usize) -> u32 {
    let ids = std::iter::once(0).chain(ROBOTS.iter().map(|r| r.id));
    { ids }.nth(line).unwrap_or(0)
}

/// Whether the model of the station stands in the view of `s` in place of its
/// marker: in the isometric view, once it is read.
pub fn station_drawn(s: &crate::Session, iso: bool) -> bool {
    let Some((station, _)) = s.station().filter(|_| iso) else {
        return false;
    };
    let key = (s.config.robot_value().to_string(), Some(station));
    let held = slots().get(&key).and_then(Slot::held);
    held.is_some_and(|model| model.is_ok_and(|m| m.station.is_some()))
}

/// The built-in robot that `--robot value` names.
fn built_in(value: &str) -> Option<&'static Entry> {
    let name = crate::catalog::canonical(value);
    ROBOTS.iter().find(|r| r.name == name)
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
    pub fn load(value: &str, station: Option<&Path>) -> Result<Self> {
        let found = robot_model(&description(value), station).map_err(|e| e.to_string())?;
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
    ) -> Result<([Mat4; BONES.len()], bool)> {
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
    pub model: u32,
    pub plate: bool,
}
impl Default for Camera {
    fn default() -> Self {
        Self {
            yaw: -0.83,
            tilt: 0.59,
            zoom: 1.,
            model: 0,
            plate: false,
        }
    }
}
/// The views of the 3D Model that a button or a key goes to.
#[derive(Clone, Copy, PartialEq)]
pub enum Preset {
    /// The view the page opens with.
    Fit,
    Top,
    Under,
    /// The rating plate, up close.
    Label,
}

impl Camera {
    pub fn preset(&mut self, view: Preset) {
        self.plate = view == Preset::Label;
        (self.yaw, self.tilt) = match view {
            Preset::Fit => (-0.83, 0.59),
            Preset::Top => (-PI, PI / 2.),
            Preset::Under => (0., -PI / 2.),
            Preset::Label => (0., -PI / 2.),
        };
        self.zoom = if self.plate { 6. } else { 1. };
    }
    pub fn orbit(&mut self, x: f64, y: f64) {
        self.plate = false;
        self.yaw += x as f32 * 0.012;
        self.tilt = (self.tilt + y as f32 * 0.012).clamp(-PI / 2., PI / 2.);
    }
    /// The buttons' step: an eighth of a half turn to the right and up.
    pub fn turn(&mut self, right: i32, up: i32) {
        self.plate = false;
        self.yaw += right as f32 * PI / 8.;
        self.tilt = (self.tilt + up as f32 * PI / 8.).clamp(-PI / 2., PI / 2.);
    }
    pub fn scale(&mut self, f: f64) {
        self.zoom = crate::choices::model_zoom(f64::from(self.zoom) * f) as f32
    }
    /// The zoom as the screen says it.
    pub fn percent(self) -> String {
        s::view_zoom_value((f64::from(self.zoom) * 100.).round() as u64)
    }
}

// Places in the engine's list of bones, which is that of a model's joints.
const BEAM: usize = 4;
const STATION: usize = 12;
const INDICATOR: usize = 15;

pub struct Frame {
    pub camera: Mat4,
    pub eye: Vec3,
    pub links: [Option<Mat4>; BONES.len()],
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
        let plate = model
            .plate
            .map_or(Vec3::ZERO, |p| Vec3::from_array(p.center));
        let (poses, beam) = model.pose(p, live, time)?;
        let (s, k) = self.yaw.sin_cos();
        let right = Vec3::new(-s, k, 0.);
        let front = Vec3::new(k, s, 0.);
        let eye = front * self.tilt.cos() + Vec3::Z * self.tilt.sin();
        let (a, b) = (self.tilt.cos().abs(), self.tilt.sin().abs());
        let w = model.figures.radius * 2.7;
        let h = 138. * a + model.figures.radius * 2.46 * b;
        let height = (w / aspect).max(h).max(140.) / self.zoom;
        let target = if self.plate {
            plate
        } else {
            Vec3::Z * (model.figures.height / 2.)
        };
        let projection = if gl_depth {
            Mat4::perspective_rh_gl
        } else {
            Mat4::perspective_rh
        };
        let camera = projection(2. * (height / 2600.).atan(), aspect, 300., 3200.)
            * Mat4::look_at_rh(target + eye * 1300., target, eye.cross(right));
        // The station's parts are not the robot's.
        let links = std::array::from_fn(|j| {
            (j != STATION && (beam || !matches!(j, BEAM | INDICATOR))).then_some(poses[j])
        });
        Ok(Frame { camera, eye, links })
    }
}
impl Model {
    /// The joints of the robot where the run has it in its scene, and of the
    /// station in the isometric view: each from the model's millimetres to the
    /// scene's metres, none for what is not there.
    pub fn in_scene(&self, s: &crate::Session, iso: bool) -> Result<[Option<Mat4>; BONES.len()]> {
        let robot = Camera::default();
        let seconds = s.motion.stats().brush_seconds;
        let frame = robot.frame(self, 1., &s.motion.latest, s.running(), seconds, false)?;
        let [x, y, yaw] = s.live.pose.map(|v| v as f32);
        let placed = |x: f32, y: f32, yaw: f32| {
            Mat4::from_translation(Vec3::new(x, y, 0.))
                * Mat4::from_rotation_z(yaw)
                * Mat4::from_scale(Vec3::splat(0.001))
        };
        let world = placed(x, y, yaw);
        let mut links = frame.links.map(|link| link.map(|joint| world * joint));
        // A station's mesh is in the frame of its description.
        links[STATION] = s.station().filter(|_| iso).map(|(_, at)| {
            let [x, y, yaw] = at.map(|v| v as f32);
            placed(x, y, yaw)
        });
        Ok(links)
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
    /// The brushes turn by hand: the robot shown has no samples of its own to
    /// move by, another one than the run's or one that has not run.
    pub fn active(camera: Camera, s: &crate::Session) -> bool {
        let other = camera.model != 0 && camera.model != s.motion.latest.model;
        other || (!s.running() && s.motion.latest.sequence == 0)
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

/// What the 3D Model screen says of the robot it shows.
#[derive(Debug, PartialEq)]
pub struct Readout {
    pub status: String,
    /// The speeds of the scanner and of the brushes.
    pub figures: Vec<String>,
    /// Said while a run turns the brushes, whose motion is not measured.
    pub note: Option<String>,
}

/// `sample` is the shown robot's newest step, `run` a run that goes on, with
/// whether it is paused.
fn readout(rpm: [f64; 2], pair: bool, sample: Option<&PhysicsRow>, run: Option<bool>) -> Readout {
    let status = match (sample, run) {
        (None, Some(_)) => s::sensor_value_no_signal(),
        (None, None) => s::model_neutral(),
        (Some(_), None) => s::model_last(),
        (Some(_), Some(true)) => s::phase_paused(),
        (Some(_), Some(false)) => s::model_live(),
    };
    let turning = |bit| sample.is_none_or(|p| p.flags & bit != 0);
    let mut figures = Vec::new();
    let mut tell = |name: String, rpm: f64| {
        figures.push(format!("{name} {} rpm", crate::units::rpm(rpm)));
    };
    if let Some(p) = sample.filter(|p| p.flags & 1 != 0) {
        tell(s::sensor_lidar(), p.rpm);
    }
    let side = if pair {
        s::model_side_brushes()
    } else {
        s::model_side_brush()
    };
    for (name, rpm, bit) in [
        (s::model_main_brush(), rpm[0], MAIN_BRUSH),
        (side, rpm[1], SIDE_BRUSH),
    ] {
        if rpm > 0. {
            tell(name, if turning(bit) { rpm } else { 0. });
        }
    }
    let driven = sample.is_some_and(|p| p.flags & (MAIN_BRUSH | SIDE_BRUSH) != 0);
    Readout {
        status,
        figures,
        note: (driven && run == Some(false)).then(s::model_estimated_motion),
    }
}

impl Model {
    /// The words beside the model; `run` is the run of this robot, if any.
    pub fn readout(&self, run: Option<&crate::Session>) -> Readout {
        let sample = run
            .map(|s| &s.motion.latest)
            .filter(|p| p.sequence != 0 && p.model == self.id);
        let pair = self.parts.iter().any(|p| p.bone == "SideB");
        let going = run.filter(|s| s.running()).map(|s| s.paused);
        readout(self.figures.rpm, pair, sample, going)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_model_says_what_it_shows_and_how_fast_it_turns() {
        let row = PhysicsRow {
            flags: 1 | MAIN_BRUSH,
            rpm: 300.,
            ..PhysicsRow::default()
        };
        let live = readout([1200., 180.], false, Some(&row), Some(false));
        assert_eq!(live.status, "Live");
        assert_eq!(
            live.figures,
            ["LiDAR 300 rpm", "Main brush 1200 rpm", "Side brush 0 rpm"]
        );
        assert!(live.note.is_some());
        let paused = readout([1200., 180.], false, Some(&row), Some(true));
        assert_eq!((paused.status.as_str(), paused.note), ("Paused", None));
        assert_eq!(
            readout([1200., 180.], false, Some(&row), None).status,
            "Last pose"
        );
        let preview = readout([1200., 180.], true, None, None);
        assert_eq!(preview.status, "Neutral pose");
        assert_eq!(
            preview.figures,
            ["Main brush 1200 rpm", "Side brushes 180 rpm"]
        );
        assert_eq!(readout([0., 0.], false, None, Some(false)).figures.len(), 0);
    }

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
        let own = Model::load(file.to_str().unwrap(), None).unwrap();
        // A robot with one processor and no scanner cap of the S50's kind.
        let k10 = folder.join("k10.sdf");
        std::fs::write(
            &k10,
            ROBOTS.iter().find(|r| r.dir == "k10-plus").unwrap().sdf,
        )
        .unwrap();
        let k10 = Model::load(k10.to_str().unwrap(), None).unwrap();
        std::fs::remove_dir_all(&folder).unwrap();
        assert!(own.station.is_none() && own.plate.is_none());
        assert!((reach(&own, "Bumper") - 190.3).abs() < 1.);
        assert_eq!(name_of(file.to_str().unwrap()), "nobody.sdf");

        let robots = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robots");
        let shipped = Model::load(robots.join("s50/robot.sdf").to_str().unwrap(), None).unwrap();
        assert!(shipped.station.is_some() && shipped.plate.is_some() && !shipped.images.is_empty());
        for bone in ["Bumper", "Scanner", "Left", "Right", "SideA", "Main"] {
            assert!(k10.parts.iter().any(|p| p.bone == bone), "no {bone}");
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
            if let Some(model) = shared(value, None) {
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
        let model = Model::load(file.to_str().unwrap(), None);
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

    #[test]
    fn a_model_is_being_read_until_it_is_taken() {
        let value = "no-robot-of-this-name";
        assert!(!reading(value));
        assert!(shared(value, None).is_none() && reading(value));
        let taken = (0..6000).find_map(|_| {
            std::thread::sleep(std::time::Duration::from_millis(10));
            shared(value, None)
        });
        assert!(taken.expect("never read").is_err() && !reading(value));
    }
}
