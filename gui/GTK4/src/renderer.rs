// SPDX-License-Identifier: Apache-2.0
//! OpenGL presentation only. Joint transforms and scene validation live in the shared runtime.
use crate::Shared;
use adw::prelude::*;
use gtk::glib;
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::Arc;
use std::{
    collections::HashMap,
    ffi::{c_void, CString},
    ptr,
};
use sweepersim_gui_shared::{
    robot_model::{self, Mat4, Model, Vec3},
    scene_overlay,
    scene_view::{Projection, SceneView},
    PhysicsRow, Result, Session,
};
#[link(name = "GL")]
unsafe extern "C" {
    fn glXGetProcAddress(name: *const u8) -> *const c_void;
}

pub use sweepersim_gui_shared::robot_model::Camera;
const SCENE_V: &str = r#"layout(location=0) in vec3 point;
layout(location=1) in vec3 normal;
layout(location=2) in vec3 color;
uniform mat4 vp;
out vec3 tint;
void main(){
 gl_Position=vp*vec4(point,1.);
 float light=.70+.32*abs(dot(normal,normalize(vec3(.33,-.53,.81))));
 // A zero normal marks what is drawn unlit.
 tint=color*(normal==vec3(0.)?1.:light);
}"#;
const SCENE_F: &str = "in vec3 tint;out vec4 outColor;void main(){outColor=vec4(tint,1.);}";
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
    pub frames: u64,
}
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
impl Renderer {
    pub fn new(area: &gtk::GLArea, scene: bool) -> Result<Self> {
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
            let program = gl::CreateProgram();
            for (kind, text) in [(gl::VERTEX_SHADER, vs), (gl::FRAGMENT_SHADER, fs)] {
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
            let (mut vao, mut vbo, mut ebo) = (0, 0, 0);
            gl::GenVertexArrays(1, &mut vao);
            gl::GenBuffers(1, &mut vbo);
            gl::GenBuffers(1, &mut ebo);
            let locations = "vp camera transform eye paint emission metal rough textured decal"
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
            })
        }
    }
    pub fn release(&mut self) {
        unsafe {
            for (_, id) in self.images.drain() {
                gl::DeleteTextures(1, &id);
            }
            gl::DeleteBuffers(1, &self.vbo);
            gl::DeleteBuffers(1, &self.ebo);
            gl::DeleteVertexArrays(1, &self.vao);
            gl::DeleteProgram(self.program);
        }
    }
    unsafe fn bind(&self) {
        gl::UseProgram(self.program);
        gl::BindVertexArray(self.vao);
    }
    unsafe fn begin(&self) {
        self.bind();
        gl::Enable(gl::DEPTH_TEST);
        gl::DepthFunc(gl::LEQUAL);
        gl::DepthMask(gl::TRUE);
        gl::Disable(gl::CULL_FACE);
        if adw::StyleManager::default().is_dark() {
            gl::ClearColor(0.104, 0.11, 0.13, 1.)
        } else {
            gl::ClearColor(0.966, 0.969, 0.976, 1.)
        }
        gl::Clear(gl::COLOR_BUFFER_BIT | gl::DEPTH_BUFFER_BIT);
    }
    unsafe fn end(&mut self) {
        gl::BindTexture(gl::TEXTURE_2D, 0);
        gl::Disable(gl::BLEND);
        gl::BindVertexArray(0);
        gl::UseProgram(0);
        self.frames += 1;
    }
    unsafe fn matrix(&self, name: &'static str, m: Mat4) {
        gl::UniformMatrix4fv(
            self.locations[name],
            1,
            gl::FALSE,
            m.to_cols_array().as_ptr(),
        );
    }
    unsafe fn attributes(&self, scene: bool) {
        for (i, d) in [3, 3, if scene { 3 } else { 2 }].iter().enumerate() {
            gl::EnableVertexAttribArray(i as u32);
            gl::VertexAttribPointer(
                i as u32,
                *d,
                gl::FLOAT,
                gl::FALSE,
                if scene { 36 } else { 32 },
                (12 * i) as *const c_void,
            );
        }
    }
    /// The scene: its mesh, the run's robot standing in it, drawn with `robot`,
    /// and what lies and moves over the mesh, all sharing one depth buffer.
    /// False while the robot's model is still being read.
    pub fn scene(
        &mut self,
        robot: &mut Renderer,
        run: &Session,
        version: u64,
        mesh: &[[f32; 9]],
        view: SceneView,
        (w, h): (f64, f64),
    ) -> Result<bool> {
        let projection = Projection::new(run, view, w, h);
        let camera = projection.deep();
        let dark = adw::StyleManager::default().is_dark();
        let over = scene_overlay::triangles(run, view, &projection, dark);
        unsafe {
            self.begin();
            self.matrix("vp", camera);
            gl::BindBuffer(gl::ARRAY_BUFFER, self.vbo);
            if self.mesh_version != version {
                gl::BufferData(
                    gl::ARRAY_BUFFER,
                    size_of_val(mesh) as isize,
                    mesh.as_ptr().cast(),
                    gl::STATIC_DRAW,
                );
                self.mesh_version = version;
            }
            self.attributes(true);
            gl::DrawArrays(gl::TRIANGLES, 0, mesh.len() as i32);
            robot.bind();
            // A robot that cannot be drawn leaves the house as it is.
            let drawn = robot.load(run.config.robot_value()).and_then(|read| {
                if let Some(model) = robot.model.as_ref().filter(|_| read) {
                    let fitted = model.fitted(Some(run));
                    robot.draw(camera, projection.eye(), &model.in_scene(run)?, fitted);
                }
                Ok(read)
            });
            self.bind();
            gl::Disable(gl::BLEND);
            gl::BindBuffer(gl::ARRAY_BUFFER, self.ebo);
            gl::BufferData(
                gl::ARRAY_BUFFER,
                size_of_val(over.as_slice()) as isize,
                over.as_ptr().cast(),
                gl::STREAM_DRAW,
            );
            self.attributes(true);
            gl::DrawArrays(gl::TRIANGLES, 0, over.len() as i32);
            self.end();
            drawn
        }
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
        unsafe {
            self.begin();
            let read = self.load(robot)?;
            if let Some(model) = self.model.as_ref().filter(|_| read) {
                let frame = c.frame(model, aspect, p, live, time, true)?;
                self.draw(frame.camera, frame.eye, &frame.links, model.fitted(run));
            }
            self.end();
            Ok(read)
        }
    }
    /// Puts the robot of `--robot value` in this renderer's buffers, which must be bound, once
    /// its model is read.
    unsafe fn load(&mut self, value: &str) -> Result<bool> {
        let Some(model) = robot_model::shared(value) else {
            return Ok(self.model.is_some() && self.loaded == value);
        };
        let model = model?;
        let held = self.model.as_ref().filter(|_| self.loaded == value);
        if held.is_some_and(|held| Arc::ptr_eq(held, &model)) {
            return Ok(true);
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
        self.attributes(false);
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
        self.loaded = value.to_string();
        Ok(true)
    }
    /// Draws the loaded robot's parts where `links` puts its joints, with
    /// the removable parts `fitted` on it.
    unsafe fn draw(&self, camera: Mat4, eye: Vec3, links: &[Option<Mat4>; 18], fitted: [bool; 3]) {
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
        for part in model.parts.iter().filter(|part| part.drawn(fitted)) {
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
        .hexpand(true)
        .vexpand(true)
        .auto_render(false)
        .build();
    // The view's renderer and, in the scene, the one of the robot standing there.
    let renderer = Rc::new(RefCell::new(None::<(Renderer, Option<Renderer>)>));
    let store = renderer.clone();
    a.connect_unrealize(move |a| {
        a.make_current();
        if let Some((mut view, robot)) = store.take() {
            if a.error().is_none() {
                view.release();
                if let Some(mut robot) = robot {
                    robot.release();
                }
            }
        }
    });
    let s = state.clone();
    a.connect_render(move |a, _| {
        let mut st = s.borrow_mut();
        let mut storage = renderer.borrow_mut();
        if storage.is_none() {
            let robot = scene.then(|| Renderer::new(a, false)).transpose();
            match Renderer::new(a, scene).and_then(|view| Ok((view, robot?))) {
                Ok(r) => *storage = Some(r),
                Err(e) => {
                    st.problem = e;
                    return glib::Propagation::Stop;
                }
            }
        }
        let (renderer, robot) = storage.as_mut().unwrap();
        let w = a.width().max(1);
        let h = a.height().max(1);
        let mut read = true;
        if let Some(robot) = robot {
            if let Some(run) = &st.run {
                let size = (w as f64, h as f64);
                match renderer.scene(robot, run, st.version, &st.mesh, st.view, size) {
                    Ok(robot_read) => {
                        read = robot_read;
                        st.mesh_frames += 1;
                    }
                    Err(msg) => st.problem = msg,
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
                Err(msg) => st.problem = msg,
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
