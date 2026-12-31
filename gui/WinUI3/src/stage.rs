// SPDX-License-Identifier: Apache-2.0
//! WinUI rendering adapter. Geometry, camera framing and joint poses come from gui/shared.
use super::constant_buffers::{PartConstants, SceneConstants};
use super::gpu::{Part, Renderer, MAX_VERTICES};
use naui_core::{Bitmap, Painter, Rect};
use std::path::Path;
use std::sync::Arc;
use sweepersim_gui_shared::choices;
use sweepersim_gui_shared::robot_model::Image;
use sweepersim_gui_shared::scene::Display;
use sweepersim_gui_shared::scene_overlay::Vertex;
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::{
    robot_model::{self, Camera, Mat4, Model},
    Result, Session,
};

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
    /// A self-test reads `variation`, the pixels of the last picture that are
    /// not background.
    pub counting: bool,
    pub variation: usize,
}
/// The model's draw ranges and images as the renderer takes them.
fn prepare(model: &Model, lift: f32) -> (Vec<Part>, Vec<&Image>) {
    let mut images = Vec::new();
    let mut textures = vec![-1; model.materials.len()];
    for (i, (&key, image)) in model.images.iter().enumerate() {
        images.push(image.as_ref());
        textures[key] = i as i32;
    }
    let parts: Vec<_> = model
        .parts
        .iter()
        .map(|p| {
            let mat = &model.materials[p.material];
            Part {
                first_index: p.first_index as u32,
                index_count: p.index_count as u32,
                constants: PartConstants {
                    paint: mat.color,
                    glow: mat.emission,
                    metalness: mat.metalness,
                    roughness: mat.roughness,
                    lift,
                    link: p.joint as u32,
                    image: textures[p.material],
                },
            }
        })
        .collect();
    (parts, images)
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
        let (parts, images) = prepare(&model, 1.);
        self.gpu
            .as_mut()
            .unwrap()
            .upload(&model.vertices, &model.indices, parts, &images)
            .map_err(dx)?;
        self.model = Some(model);
        self.loaded = value.to_string();
        Ok(true)
    }
    /// The robot shown on the 3D Model page has a rating plate.
    pub fn has_plate(&self) -> bool {
        self.model.as_ref().is_some_and(|m| m.plate.is_some())
    }
    /// Draw anew from nothing next time: the graphics device may be gone, as
    /// after a driver's update.
    fn lose_device(&mut self) {
        self.gpu = None;
        self.model = None;
        self.drawing = None;
    }
    pub fn render(
        &mut self,
        p: &mut Painter,
        s: &Session,
        preview: sweepersim_gui_shared::robot_model::Preview,
        dark: bool,
        density: f64,
    ) -> Result<()> {
        let drawn = self.draw_model(p, s, preview, dark, density);
        if drawn.is_err() {
            self.lose_device();
        }
        drawn
    }
    fn draw_model(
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
        let mut world = SceneConstants {
            projection: frame.camera.to_cols_array(),
            joints: [[0.; 16]; 32],
            eye: frame.eye.extend(0.).to_array(),
            background: choices::scene_backdrop(dark),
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
        if self.counting {
            let bg = &self.pixels[..3];
            let pixels = self.pixels.chunks_exact(4);
            self.variation = pixels.filter(|px| px[..3] != *bg).count();
        }
        for px in self.pixels.chunks_exact_mut(4) {
            px.swap(0, 2);
            px[3] = 255;
        }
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
                if triangles.is_empty() || triangles.len() > MAX_VERTICES {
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
                let (parts, images) = prepare(model, 0.);
                renderer
                    .upload(&model.vertices, &model.indices, parts, &images)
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
            let (parts, images) = prepare(&model, 1.);
            self.gpu
                .as_mut()
                .unwrap()
                .upload_robot(&model.vertices, &model.indices, parts, &images)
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
        let drawn = self.draw_scene(
            geometry, camera, eye, w, h, dark, run, iso, dots, floor, brushes, overlay,
        );
        if drawn.is_err() {
            self.lose_device();
        }
        drawn
    }
    #[allow(clippy::too_many_arguments)]
    fn draw_scene(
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
        let mut world = SceneConstants {
            projection: camera.to_cols_array(),
            joints: [Mat4::IDENTITY.to_cols_array(); 32],
            eye,
            background: choices::scene_backdrop(dark),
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
            let constants = SceneConstants {
                joints,
                projection: world.projection,
                eye: world.eye,
                background: world.background,
            };
            (constants, shown)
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
        gpu.render(
            w,
            h,
            &world,
            solid,
            glass,
            robot
                .as_ref()
                .map(|(constants, shown)| (constants, shown.as_slice())),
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
