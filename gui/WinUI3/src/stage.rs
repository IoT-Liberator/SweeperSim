// SPDX-License-Identifier: Apache-2.0
//! WinUI rendering adapter. Geometry, camera framing and joint poses come from gui/shared.
use super::gpu::Renderer;
use naui_core::{Bitmap, Painter, Rect};
use std::path::Path;
use std::sync::Arc;
use sweepersim_gui_shared::robot_model::Image;
use sweepersim_gui_shared::scene::Display;
use sweepersim_gui_shared::scene_overlay::Vertex;
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::{
    robot_model::{self, Camera, Mat4, Model},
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
    /// 1 for a robot, whose dark parts a dark window lifts; 0 for a house,
    /// whose colours come out as they are.
    pub(crate) lift: f32,
    pub(crate) pad: [f32; 2],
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
    model: Option<Arc<Model>>,
    /// The `--robot` value of `model`.
    loaded: String,
    /// The scene last drawn lacks its robot, whose model is still being read.
    pub waiting: bool,
    /// Why the scene last drawn has no robot.
    pub problem: Option<String>,
    /// Which groups of the scene's drawing are solid and which are seen
    /// through; none for a scene of flat triangles.
    drawing: Option<[Vec<bool>; 2]>,
    pixels: Vec<u8>,
    pub camera: Camera,
    pub drawn: u32,
    pub frames: u64,
    pub variation: usize,
}
/// The model as the renderer takes it: vertices, draw ranges and images.
fn prepare(model: &Model, lift: f32) -> (Vec<u8>, Vec<Group>, Vec<&Image>) {
    let n = model.vertices.len() / 32;
    let mut bytes = Vec::with_capacity(n * 52);
    for v in model.vertices.chunks_exact(32) {
        bytes.extend_from_slice(&v[..24]);
        bytes.extend_from_slice(&[0; 20]);
        bytes.extend_from_slice(&v[24..]);
    }
    let mut images = Vec::new();
    let mut textures = vec![-1; model.materials.len()];
    for (i, (&key, image)) in model.images.iter().enumerate() {
        images.push(image.as_ref());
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
                lift,
                pad: [0.; 2],
            }
        })
        .collect();
    (bytes, groups, images)
}
/// Which of the groups [`prepare`] made are drawn with `fitted` on the robot.
fn shown(model: &Model, fitted: [bool; 3]) -> Vec<bool> {
    model.parts.iter().map(|p| p.drawn(fitted)).collect()
}
impl Stage {
    /// The model to draw `--robot value` from, and whether the buffers lack
    /// it; none while it is being read.
    fn wanted(&self, value: &str, station: Option<&Path>) -> Result<Option<(Arc<Model>, bool)>> {
        let held = self.model.as_ref().filter(|_| self.loaded == value);
        let Some(model) = robot_model::shared(value, station) else {
            return Ok(held.map(|held| (held.clone(), false)));
        };
        let model = model?;
        let lacks = !held.is_some_and(|held| Arc::ptr_eq(held, &model));
        Ok(Some((model, lacks)))
    }
    /// False while the model is still being read.
    fn upload(&mut self, value: &str) -> Result<bool> {
        let Some((model, lacks)) = self.wanted(value, None)? else {
            self.model = None;
            return Ok(false);
        };
        if !lacks {
            return Ok(true);
        }
        self.model = None;
        if self.gpu.is_none() {
            self.gpu = Some(Renderer::new().map_err(dx)?);
        }
        let (bytes, groups, images) = prepare(&model, 1.);
        self.gpu
            .as_mut()
            .unwrap()
            .upload(&bytes, &model.indices, groups, &images)
            .map_err(dx)?;
        self.model = Some(model);
        self.loaded = value.to_string();
        Ok(true)
    }
    /// The robot shown on the 3D Model page has a rating plate.
    pub fn has_plate(&self) -> bool {
        self.model.as_ref().is_some_and(|m| m.plate.is_some())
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
        let m = s.motion.latest;
        let value = robot_model::drawn(c, Some(s));
        if !self.upload(value)? {
            return Ok(());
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
        let fitted = model.fitted(robot_model::run_of_drawn(c, Some(s)));
        let shown = shown(model, fitted);
        self.pixels.resize((w * h * 4) as usize, 0);
        self.gpu
            .as_mut()
            .unwrap()
            .draw(w, h, &world, &shown, &mut self.pixels)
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
        self.drawn = model.id;
        self.frames += 1;
        Ok(())
    }
}
impl Stage {
    /// A renderer with the scene's mesh in it.
    fn house(&mut self, geometry: &Display) -> Result<Renderer> {
        let mut renderer = Renderer::new().map_err(dx)?;
        match geometry {
            Display::Flat(triangles) => {
                if triangles.is_empty() || triangles.len() > 5_100_000 {
                    return Err(s::fault_invalid_floor_geometry());
                }
                let vertices: Vec<_> = triangles
                    .iter()
                    .map(|v| {
                        let byte = |i: usize| (v[i] * 255.).round() as u8;
                        Vertex {
                            at: [v[0], v[1], v[2]],
                            colour: [byte(6), byte(7), byte(8), 255],
                        }
                    })
                    .collect();
                renderer.upload_flat(&vertices).map_err(dx)?;
            }
            Display::Drawing(model) => {
                let (bytes, groups, images) = prepare(model, 0.);
                renderer
                    .upload(&bytes, &model.indices, groups, &images)
                    .map_err(dx)?;
                self.drawing = Some([false, true].map(|through| {
                    let parts = model.parts.iter();
                    parts
                        .map(|p| model.materials[p.material].see_through() == through)
                        .collect()
                }));
            }
        }
        Ok(renderer)
    }
    /// The robot's joints in the scene and which of its groups are drawn,
    /// once its model is read.
    fn robot(&mut self, s: &Session, iso: bool) -> Result<Option<([[f32; 16]; 32], Vec<bool>)>> {
        let value = s.config.robot_value();
        let station = s.station().map(|(file, _)| file);
        let Some((model, lacks)) = self.wanted(value, station.as_deref())? else {
            return Ok(None);
        };
        if lacks {
            let (bytes, groups, images) = prepare(&model, 1.);
            self.gpu
                .as_mut()
                .unwrap()
                .upload_robot(&bytes, &model.indices, groups, &images)
                .map_err(dx)?;
            self.model = Some(model);
            self.loaded = value.to_string();
        }
        let model = self.model.as_ref().unwrap();
        let links = model.in_scene(s, iso)?;
        let mut joints = [[0.; 16]; 32];
        for (joint, link) in joints.iter_mut().zip(links) {
            if let Some(mat) = link {
                *joint = mat.to_cols_array();
            }
        }
        Ok(Some((joints, shown(model, model.fitted(Some(s))))))
    }
    #[allow(clippy::too_many_arguments)]
    pub fn scene(
        &mut self,
        geometry: &Display,
        camera: Mat4,
        eye: [f32; 4],
        w: u32,
        h: u32,
        dark: bool,
        run: Option<&Session>,
        iso: bool,
        dots: Option<f32>,
        floor: Option<f64>,
        brushes: [bool; 2],
        overlay: &[Vertex],
    ) -> Result<Bitmap> {
        if self.gpu.is_none() {
            self.gpu = Some(self.house(geometry)?);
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
        // A robot that cannot be drawn leaves the house as it is.
        let joints = match run.map(|run| self.robot(run, iso)) {
            Some(Ok(joints)) => joints,
            Some(Err(why)) => {
                self.problem = Some(why);
                None
            }
            None => None,
        };
        self.waiting = run.is_some() && joints.is_none() && self.problem.is_none();
        let robot = joints.map(|(joints, shown)| {
            let uniforms = Uniforms {
                joints,
                projection: world.projection,
                eye: world.eye,
                background: world.background,
            };
            (uniforms, shown)
        });
        world.joints = [Mat4::IDENTITY.to_cols_array(); 32];
        self.pixels.resize((w * h * 4) as usize, 0);
        let gpu = self.gpu.as_mut().unwrap();
        gpu.show_cloud(run.map(|run| &run.cloud).zip(dots))
            .map_err(dx)?;
        gpu.show_floor(run.map(|run| &run.motion.floor).zip(floor), dark, brushes)
            .map_err(dx)?;
        let (solid, glass) = match &self.drawing {
            Some([solid, glass]) => (solid.as_slice(), Some(glass.as_slice())),
            None => (&[][..], None),
        };
        self.gpu
            .as_mut()
            .unwrap()
            .render(
                w,
                h,
                &world,
                solid,
                glass,
                robot
                    .as_ref()
                    .map(|(uniforms, shown)| (uniforms, shown.as_slice())),
                overlay,
                &mut self.pixels,
            )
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
        let geometry = Display::Flat(geometry.to_vec());
        for (w, h) in [(97, 65), (132, 77)] {
            stage.scene(
                &geometry,
                Mat4::IDENTITY,
                [0., 0., 1., 0.],
                w,
                h,
                true,
                None,
                false,
                None,
                None,
                [false; 2],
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
