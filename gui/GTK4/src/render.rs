// SPDX-License-Identifier: Apache-2.0
//! OpenGL presentation only. Joint transforms and scene validation live in the shared runtime.
use gtk::prelude::*;
use std::{
    collections::HashMap,
    ffi::{c_void, CString},
    ptr,
};
use sweepersim_gui_shared::{
    robot_model::{triangle, Mat4, Model, MAX_ID},
    Physics, Result,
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
 tint=color*(.70+.32*abs(dot(normal,normalize(vec3(.33,-.53,.81)))));
}"#;
const SCENE_F: &str = "in vec3 tint;out vec4 outColor;void main(){outColor=vec4(tint,1.);}";
pub struct Renderer {
    program: u32,
    vao: u32,
    vbo: u32,
    ebo: u32,
    images: HashMap<usize, u32>,
    pub model: Option<Model>,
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
    unsafe fn begin(&self) {
        gl::UseProgram(self.program);
        gl::BindVertexArray(self.vao);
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
    pub fn scene(&mut self, version: u64, vertices: &[[f32; 9]], soft: &[[f32; 10]], camera: Mat4) {
        unsafe {
            self.begin();
            self.matrix("vp", camera);
            gl::BindBuffer(gl::ARRAY_BUFFER, self.vbo);
            if self.mesh_version != version {
                gl::BufferData(
                    gl::ARRAY_BUFFER,
                    size_of_val(vertices) as isize,
                    vertices.as_ptr().cast(),
                    gl::STATIC_DRAW,
                );
                self.mesh_version = version;
            }
            self.attributes(true);
            gl::DrawArrays(gl::TRIANGLES, 0, vertices.len() as i32);
            if !soft.is_empty() {
                let mut data = Vec::with_capacity(soft.len() * 3);
                for tri in soft {
                    triangle(
                        &mut data,
                        &tri[1..],
                        if tri[0] == 1. {
                            [0.64, 0.52, 0.37]
                        } else {
                            [0.56, 0.56, 0.58]
                        },
                    )
                }
                gl::BindBuffer(gl::ARRAY_BUFFER, self.ebo);
                gl::BufferData(
                    gl::ARRAY_BUFFER,
                    (data.len() * 36) as isize,
                    data.as_ptr().cast(),
                    gl::STREAM_DRAW,
                );
                self.attributes(true);
                gl::DrawArrays(gl::TRIANGLES, 0, data.len() as i32);
            }
            self.end();
        }
    }
    pub fn stage(
        &mut self,
        c: Camera,
        aspect: f32,
        p: &Physics,
        live: bool,
        time: [f64; 2],
    ) -> Result<()> {
        let id = if c.model != 0 {
            c.model
        } else {
            p.model.clamp(1, MAX_ID)
        };
        let updated = self.model.as_ref().is_none_or(|m| m.id != id);
        if updated {
            self.model = Some(Model::load(id)?);
        }
        let model = self.model.as_ref().unwrap();
        let frame = c.frame(model, aspect, p, live, time, true)?;
        unsafe {
            self.begin();
            gl::ActiveTexture(gl::TEXTURE0);
            if updated {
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
            }
            let u = &self.locations;
            gl::Enable(gl::BLEND);
            gl::BlendFuncSeparate(
                gl::SRC_ALPHA,
                gl::ONE_MINUS_SRC_ALPHA,
                gl::ONE,
                gl::ONE_MINUS_SRC_ALPHA,
            );
            self.matrix("camera", frame.camera);
            gl::Uniform3fv(u["eye"], 1, frame.eye.to_array().as_ptr());
            gl::Uniform1i(u["decal"], 0);
            for part in &model.parts {
                let j = part.joint;
                let Some(transform) = frame.links[j] else {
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
            self.end();
        }
        Ok(())
    }
}
