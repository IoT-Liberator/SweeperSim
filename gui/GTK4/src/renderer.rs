// SPDX-License-Identifier: Apache-2.0
//! OpenGL presentation only. Joint transforms and scene validation live in the shared runtime.
use crate::{dots::Dots, floor::Floor, Shared};
use adw::prelude::*;
use gtk::glib;
use std::cell::RefCell;
use std::path::Path;
use std::rc::Rc;
use std::sync::Arc;
use std::{
    collections::HashMap,
    ffi::{c_void, CString},
    ptr,
};
use sweepersim_gui_shared::{
    choices, point_cloud,
    robot_model::{self, Mat4, Model, Part, Vec3},
    scene::Display,
    scene_overlay::{self, Vertex},
    scene_view::{Projection, SceneView},
    PhysicsRow, Result, Session,
};
#[link(name = "GL")]
unsafe extern "C" {
    fn glXGetProcAddress(name: *const u8) -> *const c_void;
}

pub use sweepersim_gui_shared::robot_model::Camera;
/// A scene's flat triangles and what lies over a mesh: in their own colours,
/// unlit, as the other apps draw them.
const SCENE_V: &str = r#"layout(location=0) in vec3 point;
// Opaque where a buffer gives three numbers.
layout(location=2) in vec4 color;
uniform mat4 vp;
out vec4 tint;
void main(){
 gl_Position=vp*vec4(point,1.);
 tint=color;
}"#;
const SCENE_F: &str = "in vec4 tint;out vec4 outColor;void main(){outColor=tint;}";
pub struct Renderer {
    program: u32,
    vao: u32,
    vbo: u32,
    ebo: u32,
    images: HashMap<usize, u32>,
    pub model: Option<Arc<Model>>,
    /// The `--robot` value of `model`.
    loaded: String,
    locations: HashMap<&'static str, i32>,
    mesh_version: u64,
    /// The point cloud's and the brushes' floor, in the renderer of a scene.
    dots: Option<Dots>,
    floor: Option<Floor>,
    /// What lies over a scene's mesh, made anew for each picture, and the
    /// vertex array and buffer that show it.
    loose: Vec<Vertex>,
    loose_vao: u32,
    loose_vbo: u32,
    pub frames: u64,
}
/// # Safety
/// A GL context is current, its functions loaded.
unsafe fn shader(kind: u32, src: &str) -> Result<u32> {
    let s = gl::CreateShader(kind);
    let data = CString::new(src).unwrap();
    gl::ShaderSource(s, 1, &data.as_ptr(), ptr::null());
    gl::CompileShader(s);
    let mut ok = 0;
    gl::GetShaderiv(s, gl::COMPILE_STATUS, &mut ok);
    if ok == 0 {
        let mut msg = [0u8; 1024];
        gl::GetShaderInfoLog(s, 1024, ptr::null_mut(), msg.as_mut_ptr().cast());
        gl::DeleteShader(s);
        return Err(String::from_utf8_lossy(&msg).trim_end_matches('\0').into());
    }
    Ok(s)
}
/// A program of the two shaders, each behind `prefix`.
///
/// # Safety
/// A GL context is current, its functions loaded.
pub(crate) unsafe fn link(prefix: &str, vertex: &str, fragment: &str) -> Result<u32> {
    let program = gl::CreateProgram();
    for (kind, text) in [(gl::VERTEX_SHADER, vertex), (gl::FRAGMENT_SHADER, fragment)] {
        let id = shader(kind, &format!("{prefix}{text}"))?;
        gl::AttachShader(program, id);
        gl::DeleteShader(id);
    }
    gl::LinkProgram(program);
    let mut ok = 0;
    gl::GetProgramiv(program, gl::LINK_STATUS, &mut ok);
    if ok == 0 {
        gl::DeleteProgram(program);
        return Err("GL program link error".into());
    }
    Ok(program)
}
impl Renderer {
    pub fn new(area: &gtk::GLArea, scene: bool) -> Result<Self> {
        // SAFETY: called from the area's render signal, so its context is current; pointers are to
        // live data.
        unsafe {
            gl::load_with(|s| glXGetProcAddress(CString::new(s).unwrap().as_ptr().cast()));
            let prefix = if area.api() == gtk::gdk::GLAPI::GLES {
                "#version 300 es\nprecision highp float;\n"
            } else {
                "#version 330 core\n"
            };
            let (vs, fs) = if scene {
                (SCENE_V, SCENE_F)
            } else {
                (include_str!("stage.vert"), include_str!("stage.frag"))
            };
            let program = link(prefix, vs, fs)?;
            let dots = scene
                .then(|| Dots::new(prefix, area.api() != gtk::gdk::GLAPI::GLES))
                .transpose()?;
            let floor = scene.then(|| Floor::new(prefix)).transpose()?;
            let (mut vao, mut vbo, mut ebo) = (0, 0, 0);
            let (mut loose_vao, mut loose_vbo) = (0, 0);
            gl::GenVertexArrays(1, &mut loose_vao);
            gl::GenBuffers(1, &mut loose_vbo);
            gl::GenVertexArrays(1, &mut vao);
            gl::GenBuffers(1, &mut vbo);
            gl::GenBuffers(1, &mut ebo);
            let locations =
                "vp camera transform eye paint emission metal rough textured decal lift ground"
                    .split_whitespace()
                    .map(|s| {
                        (
                            s,
                            gl::GetUniformLocation(program, CString::new(s).unwrap().as_ptr()),
                        )
                    })
                    .collect();
            Ok(Self {
                program,
                vao,
                vbo,
                ebo,
                locations,
                model: None,
                loaded: String::new(),
                images: Default::default(),
                frames: 0,
                mesh_version: 0,
                dots,
                floor,
                loose: Vec::new(),
                loose_vao,
                loose_vbo,
            })
        }
    }
    pub fn release(&mut self) {
        // SAFETY: the area's context, which made these names, was made current before `release`
        // (`gl_area`).
        unsafe {
            for (_, id) in self.images.drain() {
                gl::DeleteTextures(1, &id);
            }
            if let Some(mut dots) = self.dots.take() {
                dots.release();
            }
            if let Some(mut floor) = self.floor.take() {
                floor.release();
            }
            gl::DeleteBuffers(1, &self.loose_vbo);
            gl::DeleteVertexArrays(1, &self.loose_vao);
            gl::DeleteBuffers(1, &self.vbo);
            gl::DeleteBuffers(1, &self.ebo);
            gl::DeleteVertexArrays(1, &self.vao);
            gl::DeleteProgram(self.program);
        }
    }
    /// # Safety
    /// A GL context is current, its functions loaded.
    unsafe fn bind(&self) {
        gl::UseProgram(self.program);
        gl::BindVertexArray(self.vao);
    }
    /// # Safety
    /// A GL context is current, its functions loaded.
    unsafe fn begin(&self) {
        self.bind();
        gl::Enable(gl::DEPTH_TEST);
        gl::DepthFunc(gl::LEQUAL);
        gl::DepthMask(gl::TRUE);
        gl::Disable(gl::CULL_FACE);
        let [r, g, b, a] = choices::scene_backdrop(adw::StyleManager::default().is_dark());
        gl::ClearColor(r, g, b, a);
        gl::Clear(gl::COLOR_BUFFER_BIT | gl::DEPTH_BUFFER_BIT | gl::STENCIL_BUFFER_BIT);
    }
    /// # Safety
    /// A GL context is current, its functions loaded.
    unsafe fn end(&mut self) {
        gl::BindTexture(gl::TEXTURE_2D, 0);
        gl::Disable(gl::BLEND);
        gl::BindVertexArray(0);
        gl::UseProgram(0);
        self.frames += 1;
    }
    /// # Safety
    /// The GL context of `new` is current, and this renderer's buffers are its.
    unsafe fn matrix(&self, name: &'static str, m: Mat4) {
        gl::UniformMatrix4fv(
            self.locations[name],
            1,
            gl::FALSE,
            m.to_cols_array().as_ptr(),
        );
    }
    /// Position, normal and `last` numbers more: a colour, or a texture's place.
    ///
    /// # Safety
    /// The GL context of `new` is current, and this renderer's buffers are its.
    unsafe fn attributes(&self, last: i32) {
        for (i, d) in [3, 3, last].iter().enumerate() {
            gl::EnableVertexAttribArray(i as u32);
            gl::VertexAttribPointer(
                i as u32,
                *d,
                gl::FLOAT,
                gl::FALSE,
                (6 + last) * 4,
                (12 * i) as *const c_void,
            );
        }
    }
    /// The scene: its mesh, the run's robot standing in it, drawn with `robot`,
    /// and what lies and moves over the mesh, all sharing one depth buffer. A
    /// mesh that is a drawing is drawn with `house`. False while the robot's
    /// model is still being read.
    pub fn scene(
        &mut self,
        robot: &mut Renderer,
        house: &mut Renderer,
        run: &Session,
        version: u64,
        mesh: &Display,
        view: SceneView,
        (w, h): (f64, f64),
        scale: f64,
    ) -> Result<bool> {
        let projection = Projection::new(run, view, w, h);
        let camera = projection.deep();
        let dark = adw::StyleManager::default().is_dark();
        // SAFETY: drawn from the render signal, context current; the engine checked the mesh's
        // indices and images.
        unsafe {
            self.begin();
            self.matrix("vp", camera);
            match mesh {
                Display::Flat(vertices) => {
                    house.forget();
                    self.bind();
                    gl::BindBuffer(gl::ARRAY_BUFFER, self.vbo);
                    if self.mesh_version != version {
                        gl::BufferData(
                            gl::ARRAY_BUFFER,
                            size_of_val(vertices.as_slice()) as isize,
                            vertices.as_ptr().cast(),
                            gl::STATIC_DRAW,
                        );
                        self.mesh_version = version;
                    }
                    self.attributes(3);
                    gl::DrawArrays(gl::TRIANGLES, 0, vertices.len() as i32);
                }
                Display::Drawing(model) => house.drawing(model, camera, projection.eye(), false),
            }
            robot.bind();
            // A robot that cannot be drawn leaves the house as it is.
            let station = run.station().map(|(file, _)| file);
            let drawn = robot
                .load(run.config.robot_value(), station.as_deref())
                .and_then(|read| {
                    if let Some(model) = robot.model.as_ref().filter(|_| read) {
                        let fitted = model.fitted(Some(run));
                        let links = model.in_scene(run, view.iso)?;
                        robot.draw(camera, projection.eye(), &links, 1., |part| {
                            part.drawn(fitted)
                        });
                    }
                    Ok(read)
                });
            // After the model is read: the station's marker goes with it.
            scene_overlay::triangles(run, view, &projection, dark, &mut self.loose);
            let brushes = [view.main_brush, view.side_brush];
            if let Some(floor) = self.floor.as_mut().filter(|_| brushes.contains(&true)) {
                floor.draw(&run.motion.floor, camera, 1. / projection.z, dark, brushes);
            }
            self.bind();
            // The robot's rooms are tints; all else here is opaque.
            gl::Enable(gl::BLEND);
            gl::BlendFuncSeparate(
                gl::SRC_ALPHA,
                gl::ONE_MINUS_SRC_ALPHA,
                gl::ONE,
                gl::ONE_MINUS_SRC_ALPHA,
            );
            self.draw_loose();
            gl::Disable(gl::BLEND);
            if let Some(dots) = self.dots.as_mut().filter(|_| view.cloud) {
                dots.draw(&run.cloud, camera, point_cloud::DOT * scale);
                self.bind();
            }
            if let Display::Drawing(model) = mesh {
                house.drawing(model, camera, projection.eye(), true);
            }
            self.end();
            drawn
        }
    }
    /// Uploads what lies over the mesh and draws it.
    ///
    /// # Safety
    /// The GL context of `new` is current, and this renderer's buffers are its.
    unsafe fn draw_loose(&self) {
        gl::BindVertexArray(self.loose_vao);
        gl::BindBuffer(gl::ARRAY_BUFFER, self.loose_vbo);
        gl::BufferData(
            gl::ARRAY_BUFFER,
            size_of_val(self.loose.as_slice()) as isize,
            self.loose.as_ptr().cast(),
            gl::STREAM_DRAW,
        );
        let stride = size_of::<Vertex>() as i32;
        gl::EnableVertexAttribArray(0);
        gl::VertexAttribPointer(0, 3, gl::FLOAT, gl::FALSE, stride, ptr::null());
        gl::EnableVertexAttribArray(2);
        gl::VertexAttribPointer(2, 4, gl::UNSIGNED_BYTE, gl::TRUE, stride, 12 as *const _);
        gl::DrawArrays(gl::TRIANGLES, 0, self.loose.len() as i32);
        gl::BindVertexArray(self.vao);
    }
    /// False while the model is still being read. `run` is the drawn robot's
    /// own, where it has one.
    #[allow(clippy::too_many_arguments)]
    pub fn stage(
        &mut self,
        c: Camera,
        robot: &str,
        aspect: f32,
        p: &PhysicsRow,
        live: bool,
        time: [f64; 2],
        run: Option<&Session>,
    ) -> Result<bool> {
        // SAFETY: drawn from the render signal, with the context that made these buffers current.
        unsafe {
            self.begin();
            let read = self.load(robot, None)?;
            if let Some(model) = self.model.as_ref().filter(|_| read) {
                let frame = c.frame(model, aspect, p, live, time, true)?;
                let fitted = model.fitted(run);
                self.draw(frame.camera, frame.eye, &frame.links, 1., |part| {
                    part.drawn(fitted)
                });
            }
            self.end();
            Ok(read)
        }
    }
    /// Puts the robot of `--robot value` in this renderer's buffers, which must be bound, once
    /// its model is read.
    ///
    /// # Safety
    /// The GL context of `new` is current, and this renderer's buffers are its.
    unsafe fn load(&mut self, value: &str, station: Option<&Path>) -> Result<bool> {
        let Some(model) = robot_model::shared(value, station) else {
            return Ok(self.model.is_some() && self.loaded == value);
        };
        self.put(model?);
        self.loaded = value.to_string();
        Ok(true)
    }
    /// Draws a scene's drawing: its solid parts, or those seen through, which
    /// come last and leave the depth buffer as it is. Faces turned away are not
    /// drawn, so that a wall with one face does not hide the room behind it.
    ///
    /// # Safety
    /// The GL context of `new` is current, and this renderer's buffers are its.
    unsafe fn drawing(&mut self, model: &Arc<Model>, camera: Mat4, eye: Vec3, see_through: bool) {
        self.bind();
        self.put(model.clone());
        gl::Enable(gl::CULL_FACE);
        gl::DepthMask(u8::from(!see_through));
        self.draw(camera, eye, &[Some(Mat4::IDENTITY); 18], 0., |part| {
            model.materials[part.material].see_through() == see_through
        });
        gl::DepthMask(gl::TRUE);
        gl::Disable(gl::CULL_FACE);
    }
    /// Lets go of the model it holds, if it holds one.
    ///
    /// # Safety
    /// The GL context of `new` is current, and this renderer's buffers are its.
    unsafe fn forget(&mut self) {
        if self.model.take().is_none() {
            return;
        }
        self.bind();
        for (_, id) in self.images.drain() {
            gl::DeleteTextures(1, &id);
        }
        gl::BindBuffer(gl::ARRAY_BUFFER, self.vbo);
        gl::BufferData(gl::ARRAY_BUFFER, 0, ptr::null(), gl::STATIC_DRAW);
        gl::BindBuffer(gl::ELEMENT_ARRAY_BUFFER, self.ebo);
        gl::BufferData(gl::ELEMENT_ARRAY_BUFFER, 0, ptr::null(), gl::STATIC_DRAW);
    }
    /// Puts `model` in this renderer's buffers, which must be bound.
    ///
    /// # Safety
    /// The GL context of `new` is current, and this renderer's buffers are its.
    unsafe fn put(&mut self, model: Arc<Model>) {
        if self
            .model
            .as_ref()
            .is_some_and(|held| Arc::ptr_eq(held, &model))
        {
            return;
        }
        gl::ActiveTexture(gl::TEXTURE0);
        gl::BindBuffer(gl::ARRAY_BUFFER, self.vbo);
        gl::BufferData(
            gl::ARRAY_BUFFER,
            model.vertices.len() as isize,
            model.vertices.as_ptr().cast(),
            gl::STATIC_DRAW,
        );
        gl::BindBuffer(gl::ELEMENT_ARRAY_BUFFER, self.ebo);
        gl::BufferData(
            gl::ELEMENT_ARRAY_BUFFER,
            model.indices.len() as isize,
            model.indices.as_ptr().cast(),
            gl::STATIC_DRAW,
        );
        self.attributes(2);
        for (_, id) in self.images.drain() {
            gl::DeleteTextures(1, &id);
        }
        for (&i, img) in &model.images {
            let mut id = 0;
            gl::GenTextures(1, &mut id);
            self.images.insert(i, id);
            gl::BindTexture(gl::TEXTURE_2D, id);
            gl::TexImage2D(
                gl::TEXTURE_2D,
                0,
                gl::RGBA as i32,
                img.width as i32,
                img.height as i32,
                0,
                gl::RGBA,
                gl::UNSIGNED_BYTE,
                img.pixels.as_ptr().cast(),
            );
            for wrap in [gl::TEXTURE_WRAP_S, gl::TEXTURE_WRAP_T] {
                gl::TexParameteri(gl::TEXTURE_2D, wrap, gl::CLAMP_TO_EDGE as i32);
            }
            gl::GenerateMipmap(gl::TEXTURE_2D);
        }
        self.model = Some(model);
    }
    /// Draws the loaded model's parts that `shown` names where `links` puts its
    /// joints.
    ///
    /// # Safety
    /// The GL context of `new` is current, and this renderer's buffers are its.
    unsafe fn draw(
        &self,
        camera: Mat4,
        eye: Vec3,
        links: &[Option<Mat4>; 18],
        lift: f32,
        shown: impl Fn(&Part) -> bool,
    ) {
        let Some(model) = &self.model else { return };
        gl::ActiveTexture(gl::TEXTURE0);
        let u = &self.locations;
        gl::Enable(gl::BLEND);
        gl::BlendFuncSeparate(
            gl::SRC_ALPHA,
            gl::ONE_MINUS_SRC_ALPHA,
            gl::ONE,
            gl::ONE_MINUS_SRC_ALPHA,
        );
        self.matrix("camera", camera);
        gl::Uniform3fv(u["eye"], 1, eye.to_array().as_ptr());
        gl::Uniform1i(u["decal"], 0);
        gl::Uniform1f(u["lift"], lift);
        let dark = adw::StyleManager::default().is_dark();
        gl::Uniform1f(u["ground"], choices::scene_backdrop(dark)[1]);
        for part in model.parts.iter().filter(|part| shown(part)) {
            let j = part.joint;
            let Some(transform) = links[j] else {
                continue;
            };
            self.matrix("transform", transform);
            let m = &model.materials[part.material];
            gl::Uniform4fv(u["paint"], 1, m.color.as_ptr());
            gl::Uniform3fv(u["emission"], 1, m.emission.as_ptr());
            gl::Uniform1f(u["rough"], m.roughness);
            gl::Uniform1f(u["metal"], m.metalness);
            let tex = self.images.get(&part.material).copied().unwrap_or_default();
            gl::Uniform1i(u["textured"], (tex != 0) as i32);
            gl::BindTexture(gl::TEXTURE_2D, tex);
            gl::DrawElements(
                gl::TRIANGLES,
                part.index_count as i32,
                gl::UNSIGNED_INT,
                (part.first_index * 4) as *const c_void,
            );
        }
    }
}
pub(crate) fn gl_area(state: &Shared, scene: bool) -> gtk::GLArea {
    let a = gtk::GLArea::builder()
        .has_depth_buffer(true)
        .has_stencil_buffer(true)
        .hexpand(true)
        .vexpand(true)
        .auto_render(false)
        .build();
    // The view's renderer and, in the scene, those of the robot standing there
    // and of the scene's drawing.
    let renderer = Rc::new(RefCell::new(None::<(Renderer, Option<[Renderer; 2]>)>));
    let store = renderer.clone();
    a.connect_unrealize(move |a| {
        a.make_current();
        if let Some((mut view, standing)) = store.take() {
            if a.error().is_none() {
                view.release();
                for mut renderer in standing.into_iter().flatten() {
                    renderer.release();
                }
            }
        }
    });
    let s = state.clone();
    a.connect_render(move |a, _| {
        let mut st = s.borrow_mut();
        let mut storage = renderer.borrow_mut();
        if storage.is_none() {
            let stage = || Renderer::new(a, false);
            let standing = scene
                .then(|| Ok::<_, String>([stage()?, stage()?]))
                .transpose();
            match Renderer::new(a, scene).and_then(|view| Ok((view, standing?))) {
                Ok(r) => *storage = Some(r),
                Err(e) => {
                    st.host.problem = e;
                    return glib::Propagation::Stop;
                }
            }
        }
        let (renderer, standing) = storage.as_mut().unwrap();
        let w = a.width().max(1);
        let h = a.height().max(1);
        let mut read = true;
        if let Some([robot, house]) = standing {
            if let Some(run) = &st.run {
                let size = (w as f64, h as f64);
                let scale = f64::from(a.scale_factor());
                match renderer.scene(
                    robot, house, run, st.version, &st.mesh, st.view, size, scale,
                ) {
                    Ok(robot_read) => {
                        read = robot_read;
                        st.mesh_frames += 1;
                    }
                    Err(msg) => st.host.problem = msg,
                }
            }
        } else {
            let p = st.run.as_ref().map(|e| e.motion.latest).unwrap_or_default();
            let live = st.run.as_ref().is_some_and(|e| e.running());
            let seconds = st
                .run
                .as_ref()
                .map_or([0.; 2], |e| st.preview.seconds(st.camera, e));
            let value = robot_model::drawn(st.camera, st.run.as_ref()).to_string();
            let own = robot_model::run_of_drawn(st.camera, st.run.as_ref());
            let aspect = w as f32 / h as f32;
            match renderer.stage(st.camera, &value, aspect, &p, live, seconds, own) {
                Ok(true) => {
                    st.frames += 1;
                    let model = renderer.model.as_ref().unwrap();
                    (st.drawn, st.plate) = (model.id, model.plate.is_some());
                }
                Ok(false) => read = false,
                Err(msg) => st.host.problem = msg,
            }
        }
        // Again when the model that is being read may be there.
        if !read {
            let again = a.downgrade();
            glib::timeout_add_local_once(std::time::Duration::from_millis(30), move || {
                if let Some(a) = again.upgrade() {
                    a.queue_render();
                }
            });
        }
        glib::Propagation::Stop
    });
    a
}
