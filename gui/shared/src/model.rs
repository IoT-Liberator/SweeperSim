// SPDX-License-Identifier: Apache-2.0
//! Renderer-neutral scene assets and the runtime's articulated rig.
pub(crate) use crate::assets::FILES;
pub use crate::assets::*;
use crate::{err, ffi::*, root, Plan, Result};
pub use glam::{Mat4, Vec3};
use serde::Deserialize;
use std::{collections::BTreeMap, fs, path::Path};
impl Model {
    pub fn load(id: u32) -> Result<Self> {
        let name = FILES
            .get(id.wrapping_sub(1) as usize)
            .ok_or("Unsupported model")?;
        Self::read(&root().join("robots").join(name), id)
    }
    pub fn pose(
        &self,
        frame: &Physics,
        live: bool,
        seconds: [f64; 2],
    ) -> Result<([Mat4; 18], bool)> {
        let neutral = Physics {
            abi: 1,
            size: 232,
            model: self.id,
            ..Default::default()
        };
        let p = if frame.model == self.id && frame.sequence != 0 {
            frame
        } else {
            &neutral
        };
        let mut out = [[0f32; 16]; 18];
        let result = unsafe {
            view_rig(
                self.id,
                p,
                (live && p.sequence != 0) as u32,
                self.pivots.as_ptr().cast(),
                self.rpm[0],
                self.rpm[1],
                seconds[0],
                seconds[1],
                out.as_mut_ptr().cast(),
                18,
            )
        };
        if result < 0 {
            return Err("Joint transform failed".into());
        }
        Ok((out.map(|a| Mat4::from_cols_array(&a)), result == 1))
    }
}
#[derive(Deserialize)]
struct House {
    grid: String,
    groups: BTreeMap<String, Vec<f32>>,
}
pub fn house(scene: &Path, p: &Plan) -> Result<Vec<[f32; 9]>> {
    let Some(mesh) = &p.mesh else {
        return Ok(vec![]);
    };
    let view = scene
        .parent()
        .unwrap_or(Path::new("."))
        .join(p.view.clone().unwrap_or_else(|| format!("{mesh}.view")));
    if fs::metadata(&view).map_err(err)?.len() > 256 * 1024 * 1024 {
        return Err("Display mesh too large".into());
    }
    let m: House = serde_json::from_slice(&fs::read(view).map_err(err)?).map_err(err)?;
    if m.grid != p.grid || m.groups.values().map(Vec::len).sum::<usize>() > 9000000 {
        return Err("Inconsistent display geometry".into());
    }
    let mut data = vec![];
    for (name, vertices) in m.groups {
        let color = name.parse::<u32>().map_err(err)?;
        if color > 0xffffff || vertices.len() % 9 != 0 || vertices.iter().any(|v| !v.is_finite()) {
            return Err("Invalid display mesh".into());
        }
        let rgb = [16, 8, 0].map(|s| ((color >> s) & 255u32) as f32 / 255.);
        for tri in vertices.chunks_exact(9) {
            triangle(&mut data, tri, rgb);
        }
    }
    Ok(data)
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
#[derive(Clone, Copy)]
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
        p: &Physics,
        live: bool,
        time: [f64; 2],
        gl_depth: bool,
    ) -> Result<Frame> {
        let c = self;
        let id = model.id;
        let (poses, beam) = model.pose(p, live, time)?;
        let (s, k) = c.yaw.sin_cos();
        let right = Vec3::new(-s, k, 0.);
        let front = Vec3::new(k, s, 0.);
        let eye = front * c.tilt.cos() + Vec3::Z * c.tilt.sin();
        let tower = id == 3;
        let (a, b) = (c.tilt.cos().abs(), c.tilt.sin().abs());
        let (w, h, z) = match c.subject {
            1 if tower => (710., 364. * a + 352. * b, 146.),
            1 => (640., 209. * a + 460. * b, 45.),
            0 => (
                model.radius * 2.7,
                138. * a + model.radius * 2.46 * b,
                model.height / 2.,
            ),
            _ if tower => (387., 370. * a + 375. * b, 158.),
            _ => (244., 151. * a + 245. * b, 48.),
        };
        let height = (w / aspect).max(h).max(140.) / c.zoom;
        let target = if c.plate {
            Vec3::new(-84.5, 0., 14.5)
        } else {
            Vec3::Z * z
        };
        let projection = if gl_depth {
            Mat4::perspective_rh_gl
        } else {
            Mat4::perspective_rh
        };
        let camera = projection(2. * (height / 2600.).atan(), aspect, 300., 3200.)
            * Mat4::look_at_rh(target + eye * 1300., target, eye.cross(right));
        let stand = Mat4::from_translation(if c.subject == 1 {
            -right * if tower { 182. } else { 106. }
        } else {
            Vec3::ZERO
        });
        let dock = Mat4::from_translation(if c.subject == 1 {
            right * if tower { 170. } else { 196. } - front * if tower { 38. } else { 88. }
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
/// Local preview controls only advance the example model. Live joint time
/// always comes from the same runtime history as the physics inspector.
#[derive(Clone, Copy)]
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
        camera.model != 0 && camera.model != s.view.motion.model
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
            [s.view.stats.brush_seconds; 2]
        }
    }
}
