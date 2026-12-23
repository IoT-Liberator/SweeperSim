// SPDX-License-Identifier: Apache-2.0
//! WinUI rendering adapter. Geometry, camera framing and joint poses come from Desktop.Shared.
use super::gpu::Renderer;
use naui_core::{Bitmap, Painter, Rect};
use sweepersim_desktop::{
    model::{Camera, Model},
    root, Result, Session,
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
pub(crate) struct Scene {
    pub(crate) projection: [f32; 16],
    pub(crate) joints: [[f32; 16]; 32],
    pub(crate) eye: [f32; 4],
    pub(crate) background: [f32; 4],
}
const _: () = assert!(std::mem::size_of::<Group>() == 64 && std::mem::size_of::<Scene>() == 2144);
fn dx(e: windows_core::Error) -> String {
    format!("Direct3D 11 · {e}")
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
impl Stage {
    fn upload(&mut self, id: u32) -> Result<()> {
        self.model = None;
        let model = Model::load(id)?;
        if self.gpu.is_none() {
            self.gpu = Some(Renderer::new().map_err(dx)?);
        }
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
            let name = model.materials[key].texture.as_ref().unwrap();
            let path = root().join("models/scene").join(id.to_string()).join(name);
            files.push(path);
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
        preview: sweepersim_desktop::model::Preview,
        dark: bool,
    ) -> Result<()> {
        let width = p.width();
        let height = p.height();
        if width < 8. || height < 8. {
            return Ok(());
        }
        let scale = (1600. / width).min(1050. / height).min(1.);
        let (w, h) = (
            (width * scale).round() as u32,
            (height * scale).round() as u32,
        );
        let c = self.camera;
        let m = s.view.motion;
        let id = if c.model != 0 {
            c.model
        } else {
            m.model.clamp(1, 4)
        };
        if self.model.as_ref().is_none_or(|a| a.id != id) {
            self.upload(id)?;
        }
        let model = self.model.as_ref().unwrap();
        let seconds = preview.seconds(c, s);
        let frame = c.frame(model, w as f32 / h as f32, &m, s.running(), seconds, false)?;
        let mut world = Scene {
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
impl Stage {
    pub fn room(
        &mut self,
        geometry: &[[f32; 9]],
        camera: sweepersim_desktop::model::Mat4,
        w: u32,
        h: u32,
        dark: bool,
    ) -> Result<Bitmap> {
        if self.gpu.is_none() {
            if geometry.is_empty() || geometry.len() > 5_100_000 {
                return Err("Invalid floor geometry".into());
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
        let world = Scene {
            projection: camera.to_cols_array(),
            joints: [sweepersim_desktop::model::Mat4::IDENTITY.to_cols_array(); 32],
            eye: [0., 0., 1., 0.],
            background: if dark {
                [0.14, 0.15, 0.17, 1.]
            } else {
                [0.96, 0.97, 0.98, 1.]
            },
        };
        self.pixels.resize((w * h * 4) as usize, 0);
        self.gpu
            .as_mut()
            .unwrap()
            .draw(w, h, &world, &mut self.pixels)
            .map_err(dx)?;
        for pixel in self.pixels.chunks_exact_mut(4) {
            pixel.swap(0, 2);
            pixel[3] = 255;
        }
        Bitmap::from_pixels(w, h, &self.pixels).map_err(|e| e.to_string())
    }
}
impl Stage {
    /// Check the room pipeline, including row pitch, depth, channel order and resizing.
    pub fn check_room() -> Result<()> {
        let mut room = Self::default();
        let geometry = [
            [-0.8, -0.8, 0.5, 0., 0., 1., 1., 0., 0.],
            [0.8, -0.8, 0.5, 0., 0., 1., 1., 0., 0.],
            [0.0, 0.8, 0.5, 0., 0., 1., 1., 0., 0.],
        ];
        for (w, h) in [(97, 65), (132, 77)] {
            room.room(
                &geometry,
                sweepersim_desktop::model::Mat4::IDENTITY,
                w,
                h,
                true,
            )?;
            let mid = (((h / 2) * w + w / 2) * 4) as usize;
            if room.pixels[mid..mid + 4] != [255, 0, 0, 255] || room.pixels[0] > 64 {
                return Err("Direct3D floor probe did not reproduce the test triangle".into());
            }
        }
        Ok(())
    }
}
