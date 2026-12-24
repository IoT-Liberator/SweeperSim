// SPDX-License-Identifier: Apache-2.0
//! WinUI rendering adapter. Geometry, camera framing and joint poses come from gui/shared.
use super::gpu::Renderer;
use naui_core::{Bitmap, Painter, Rect};
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::{
    robot_model::{Camera, Mat4, Model, Vec3, MAX_ID},
    Result, Session,
};

#[repr(C)]
#[derive(Default)]
pub(crate) struct Group {
    pub(crate) start: u32,
    pub(crate) count: u32,
    pub(crate) link: u32,
    pub(crate) texture: i32,
    pub(crate) color: [f32; 4],
    pub(crate) emission: [f32; 3],
    pub(crate) metal: f32,
    pub(crate) rough: f32,
    pub(crate) pad: [f32; 3],
}
#[repr(C)]
pub(crate) struct Uniforms {
    pub(crate) projection: [f32; 16],
    pub(crate) joints: [[f32; 16]; 32],
    pub(crate) eye: [f32; 4],
    pub(crate) background: [f32; 4],
}
const _: () =
    assert!(std::mem::size_of::<Group>() == 64 && std::mem::size_of::<Uniforms>() == 2144);
fn dx(e: windows_core::Error) -> String {
    s::error_graphics(&e.to_string())
}
#[derive(Default)]
pub struct Stage {
    gpu: Option<Renderer>,
    model: Option<Model>,
    pixels: Vec<u8>,
    pub camera: Camera,
    pub drawn: u32,
    pub frames: u64,
    pub variation: usize,
}
/// The model as the renderer takes it: vertices, draw ranges and images.
fn prepare(model: &Model) -> (Vec<u8>, Vec<Group>, Vec<std::path::PathBuf>) {
    let n = model.vertices.len() / 32;
    let mut bytes = Vec::with_capacity(n * 52);
    for v in model.vertices.chunks_exact(32) {
        bytes.extend_from_slice(&v[..24]);
        bytes.extend_from_slice(&[0; 20]);
        bytes.extend_from_slice(&v[24..]);
    }
    let mut files = Vec::new();
    let mut textures = vec![-1; model.materials.len()];
    for (i, &key) in model.images.keys().enumerate() {
        files.push(model.images[&key].path.clone());
        textures[key] = i as i32;
    }
    let groups: Vec<_> = model
        .parts
        .iter()
        .map(|p| {
            let mat = &model.materials[p.material];
            Group {
                start: p.first_index as u32,
                count: p.index_count as u32,
                link: p.joint as u32,
                texture: textures[p.material],
                color: mat.color,
                emission: mat.emission,
                metal: mat.metalness,
                rough: mat.roughness,
                pad: [0.; 3],
            }
        })
        .collect();
    (bytes, groups, files)
}
impl Stage {
    fn upload(&mut self, id: u32) -> Result<()> {
        self.model = None;
        let model = Model::load(id)?;
        if self.gpu.is_none() {
            self.gpu = Some(Renderer::new().map_err(dx)?);
        }
        let (bytes, groups, files) = prepare(&model);
        self.gpu
            .as_mut()
            .unwrap()
            .upload(&bytes, &model.indices, groups, &files)
            .map_err(dx)?;
        self.model = Some(model);
        Ok(())
    }
    pub fn render(
        &mut self,
        p: &mut Painter,
        s: &Session,
        preview: sweepersim_gui_shared::robot_model::Preview,
        dark: bool,
        density: f64,
    ) -> Result<()> {
        let width = p.width();
        let height = p.height();
        if width < 8. || height < 8. {
            return Ok(());
        }
        let scale = density.min(3200. / width).min(2100. / height);
        let (w, h) = (
            (width * scale).round() as u32,
            (height * scale).round() as u32,
        );
        let c = self.camera;
        let m = s.view.motion;
        let id = if c.model != 0 {
            c.model
        } else {
            m.model.clamp(1, MAX_ID)
        };
        if self.model.as_ref().is_none_or(|a| a.id != id) {
            self.upload(id)?;
        }
        let model = self.model.as_ref().unwrap();
        let seconds = preview.seconds(c, s);
        let frame = c.frame(model, w as f32 / h as f32, &m, s.running(), seconds, false)?;
        let mut world = Uniforms {
            projection: frame.camera.to_cols_array(),
            joints: [[0.; 16]; 32],
            eye: frame.eye.extend(0.).to_array(),
            background: if dark {
                [0.14, 0.15, 0.17, 1.]
            } else {
                [0.96, 0.97, 0.98, 1.]
            },
        };
        for (i, t) in frame.links.iter().enumerate() {
            if let Some(mat) = t {
                world.joints[i] = mat.to_cols_array();
            }
        }
        self.pixels.resize((w * h * 4) as usize, 0);
        self.gpu
            .as_mut()
            .unwrap()
            .draw(w, h, &world, &mut self.pixels)
            .map_err(dx)?;
        let bg = self.pixels[..3].to_vec();
        let mut count = 0;
        for px in self.pixels.chunks_exact_mut(4) {
            if px[..3] != bg {
                count += 1;
            }
            px.swap(0, 2);
            px[3] = 255;
        }
        self.variation = count;
        let image = Bitmap::from_pixels(w, h, &self.pixels).map_err(|e| e.to_string())?;
        p.draw_image(&image, Rect::new(0., 0., width, height));
        self.drawn = id;
        self.frames += 1;
        Ok(())
    }
}
/// The robot to stand in the scene: its pose on the floor, metres and radians.
pub struct Placed<'a> {
    pub physics: &'a sweepersim_gui_shared::Physics,
    pub live: bool,
    pub seconds: [f64; 2],
    pub at: (f64, f64, f64),
}
impl Stage {
    /// The robot's joints placed in the scene, loading its model on first use.
    fn robot(&mut self, placed: &Placed) -> Result<[[f32; 16]; 32]> {
        let id = placed.physics.model.clamp(1, MAX_ID);
        if self.model.as_ref().is_none_or(|m| m.id != id) {
            let model = Model::load(id)?;
            let (bytes, mut groups, files) = prepare(&model);
            // A negative alpha marks the preview's ground shadow, which is
            // painted in the background colour and would hide the floor.
            groups.retain(|g| g.color[3] >= -1.);
            self.gpu
                .as_mut()
                .unwrap()
                .upload_robot(&bytes, &model.indices, groups, &files)
                .map_err(dx)?;
            self.model = Some(model);
        }
        let camera = Camera {
            subject: 0,
            ..Default::default()
        };
        let frame = camera.frame(
            self.model.as_ref().unwrap(),
            1.,
            placed.physics,
            placed.live,
            placed.seconds,
            false,
        )?;
        let (x, y, yaw) = placed.at;
        let world = Mat4::from_translation(Vec3::new(x as f32, y as f32, 0.))
            * Mat4::from_rotation_z(yaw as f32)
            * Mat4::from_scale(Vec3::splat(0.001));
        let mut joints = [[0.; 16]; 32];
        for (i, link) in frame.links.iter().enumerate() {
            if let Some(mat) = link {
                joints[i] = (world * *mat).to_cols_array();
            }
        }
        Ok(joints)
    }
    #[allow(clippy::too_many_arguments)]
    pub fn scene(
        &mut self,
        geometry: &[[f32; 9]],
        camera: Mat4,
        eye: [f32; 4],
        w: u32,
        h: u32,
        dark: bool,
        placed: Option<&Placed>,
        overlay: &[u8],
    ) -> Result<Bitmap> {
        if self.gpu.is_none() {
            if geometry.is_empty() || geometry.len() > 5_100_000 {
                return Err(s::fault_invalid_floor_geometry());
            }
            let mut vertex = Vec::with_capacity(geometry.len() * 52);
            for v in geometry {
                for f in v.iter().copied().chain([-1., 0., 0., 0.]) {
                    vertex.extend_from_slice(&f.to_le_bytes());
                }
            }
            let mut renderer = Renderer::new().map_err(dx)?;
            renderer.upload(&vertex, &[], Vec::new(), &[]).map_err(dx)?;
            self.gpu = Some(renderer);
        }
        let mut world = Uniforms {
            projection: camera.to_cols_array(),
            joints: [Mat4::IDENTITY.to_cols_array(); 32],
            eye,
            background: if dark {
                [0.14, 0.15, 0.17, 1.]
            } else {
                [0.96, 0.97, 0.98, 1.]
            },
        };
        let robot = match placed {
            Some(placed) => Some(Uniforms {
                joints: self.robot(placed)?,
                projection: world.projection,
                eye: world.eye,
                background: world.background,
            }),
            None => None,
        };
        world.joints = [Mat4::IDENTITY.to_cols_array(); 32];
        self.pixels.resize((w * h * 4) as usize, 0);
        self.gpu
            .as_mut()
            .unwrap()
            .render(w, h, &world, robot.as_ref(), overlay, &mut self.pixels)
            .map_err(dx)?;
        for pixel in self.pixels.chunks_exact_mut(4) {
            pixel.swap(0, 2);
            pixel[3] = 255;
        }
        Bitmap::from_pixels(w, h, &self.pixels).map_err(|e| e.to_string())
    }
}
impl Stage {
    /// Check the scene pipeline, including row pitch, depth, channel order and resizing.
    pub fn check_scene() -> Result<()> {
        let mut stage = Self::default();
        let geometry = [
            [-0.8, -0.8, 0.5, 0., 0., 1., 1., 0., 0.],
            [0.8, -0.8, 0.5, 0., 0., 1., 1., 0., 0.],
            [0.0, 0.8, 0.5, 0., 0., 1., 1., 0., 0.],
        ];
        for (w, h) in [(97, 65), (132, 77)] {
            stage.scene(
                &geometry,
                Mat4::IDENTITY,
                [0., 0., 1., 0.],
                w,
                h,
                true,
                None,
                &[],
            )?;
            let mid = (((h / 2) * w + w / 2) * 4) as usize;
            if stage.pixels[mid..mid + 4] != [255, 0, 0, 255] || stage.pixels[0] > 64 {
                return Err("Direct3D floor probe did not reproduce the test triangle".into());
            }
        }
        Ok(())
    }
}
