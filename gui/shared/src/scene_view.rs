// SPDX-License-Identifier: Apache-2.0
//! The scene as a view shows it: its layers and the projection onto the screen.
use crate::Session;
use glam::{Mat4, Vec3};

// The map modes, in the order of `map_modes` in data/controls.json.
/// The scene, with the robot's map in a card beside it.
pub const MAP_BESIDE_SCENE: u32 = 0;
/// The robot's map by itself.
pub const MAP_ALONE: u32 = 1;
/// The robot's map laid over the scene.
pub const MAP_REGISTERED: u32 = 2;
/// The map mode that lies over the ideal scan of the scene, which has to be
/// asked for.
pub const MAP_OVER_REFERENCE: u32 = 3;

#[derive(Clone, Copy, PartialEq)]
pub struct SceneView {
    pub angle: f64,
    pub zoom: f64,
    pub pan: (f64, f64),
    pub iso: bool,
    pub follow: bool,
    pub trail: bool,
    pub rays: bool,
    /// Every point the scanner has seen since the start.
    pub cloud: bool,
    pub contacts: bool,
    /// The floor each brush has swept.
    pub main_brush: bool,
    pub side_brush: bool,
    pub segments: bool,
    pub map: u32,
    /// The card of the robot's map shows its title only.
    pub map_collapsed: bool,
    /// Lay the robot's walls and path over the scene.
    pub robot: bool,
    /// Write the figures of the robot's map into the drawing; off where the
    /// view has a line of its own for them.
    pub map_summary: bool,
    /// The renderer draws the trail, rays and robot itself, with depth.
    pub solid: bool,
}
impl Default for SceneView {
    fn default() -> Self {
        Self {
            angle: 0.,
            zoom: 1.,
            pan: (0., 0.),
            iso: false,
            follow: false,
            trail: true,
            rays: true,
            cloud: false,
            contacts: true,
            main_brush: false,
            side_brush: false,
            segments: true,
            map: 0,
            map_collapsed: false,
            robot: false,
            map_summary: true,
            solid: false,
        }
    }
}
pub struct Projection {
    origin: (f64, f64),
    pub z: f64,
    pub angle: f64,
    pub tilt: f64,
    pub rise: f64,
    w: f64,
    h: f64,
}
impl Projection {
    pub fn new(s: &Session, f: SceneView, w: f64, h: f64) -> Self {
        let (a, b) = s.scene.extent();
        // Turns belong to the isometric view.
        let angle = if f.iso { f.angle + 0.609 } else { 0. };
        let (sn, cs) = angle.sin_cos();
        let tilt = if f.iso { 0.64 } else { 1. };
        // Reserve the floating layer controls on large scene views only.
        let inset = if w > 535. && h > 175. && f.map != MAP_ALONE {
            56.
        } else {
            0.
        };
        let z = (((w - 26.) / (cs.abs() * a + sn.abs() * b))
            .min((h - 28. - inset) / (tilt * (sn.abs() * a + cs.abs() * b)))
            * f.zoom)
            .max(0.01);
        let (x, y) = if f.follow && s.live.sequence > 0 {
            (s.live.pose[0], s.live.pose[1])
        } else {
            (a / 2., b / 2.)
        };
        let origin = (
            w / 2. + f.pan.0 - z * (cs * x - sn * y),
            (h + inset) / 2. + f.pan.1 + z * tilt * (sn * x + cs * y),
        );
        Self {
            origin,
            z,
            angle,
            tilt,
            rise: if f.iso { 0.85 } else { 0. },
            w,
            h,
        }
    }
    pub fn at(&self, x: f64, y: f64, z: f64) -> (f64, f64) {
        let (sn, cs) = self.angle.sin_cos();
        (
            self.origin.0 + self.z * (cs * x - sn * y),
            self.origin.1 - self.z * (self.tilt * (sn * x + cs * y) + self.rise * z),
        )
    }
    pub fn matrix(&self) -> Mat4 {
        let (s, c) = self.angle.sin_cos();
        let u = 2. * self.z / self.w;
        let v = 2. * self.z / self.h;
        let a = Vec3::new((c * u) as f32, (-s * u) as f32, 0.);
        let b = Vec3::new(
            (s * v * self.tilt) as f32,
            (c * v * self.tilt) as f32,
            (v * self.rise) as f32,
        );
        let n = -a.cross(b).normalize_or_zero() / 2048.;
        Mat4::from_cols(
            a.extend((self.origin.0 * 2. / self.w - 1.) as f32),
            b.extend((1. - self.origin.1 * 2. / self.h) as f32),
            n.extend(0.),
            glam::Vec4::W,
        )
        .transpose()
    }
}

impl SceneView {
    /// The scene's mesh is drawn under this map mode.
    pub fn takes_mesh(&self) -> bool {
        matches!(self.map, MAP_BESIDE_SCENE | MAP_REGISTERED)
    }
    /// As the apps' windows open.
    pub fn opening() -> Self {
        Self {
            iso: true,
            ..Self::default()
        }
    }

    /// As the window of the robot's map draws it: the choice `choice` of its
    /// list, which is the map modes without the first, the main window's.
    pub fn of_map_window(choice: usize) -> Self {
        Self {
            map: choice as u32 + 1,
            rays: false,
            map_summary: false,
            ..Self::default()
        }
    }

    pub fn reset(&mut self) {
        self.zoom = 1.;
        self.pan = (0., 0.);
        self.angle = 0.;
    }
}
impl Projection {
    /// [`Self::matrix`] for a scene drawn with a depth buffer, in OpenGL's range.
    pub fn deep(&self) -> Mat4 {
        let mut matrix = self.matrix();
        // Eight times the shared depth scale still spans 256 m and resolves
        // the small parts of the robot drawn on the floor.
        matrix.z_axis.z *= 8.;
        matrix.x_axis.z *= 8.;
        matrix.y_axis.z *= 8.;
        matrix
    }
    /// [`Self::deep`] in Direct3D's depth range.
    pub fn direct3d(&self) -> Mat4 {
        let mut matrix = self.deep();
        matrix.w_axis.z = 0.5;
        matrix
    }
    /// The direction towards the viewer, in the scene's frame.
    pub fn eye(&self) -> Vec3 {
        let (sn, cs) = self.angle.sin_cos();
        let len = self.rise.hypot(self.tilt).max(1e-6);
        Vec3::new(
            (-sn * self.rise / len) as f32,
            (-cs * self.rise / len) as f32,
            (self.tilt / len) as f32,
        )
    }
}
