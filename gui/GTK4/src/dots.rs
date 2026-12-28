// SPDX-License-Identifier: Apache-2.0
//! The point cloud as dots in the scene's depth buffer: a vertex buffer for
//! each chunk of points, to which only what is new is added.
use crate::renderer::link;
use glam::Mat4;
use std::ffi::CString;
use sweepersim_gui_shared::{
    point_cloud::{self, PointCloud, CHUNK},
    Result,
};

const VERTEX: &str = "layout(location=0) in vec3 point;
layout(location=1) in uint kind;
uniform mat4 vp;
uniform float size,nearer;
uniform vec3 paint[2];
out vec3 tint;
void main(){
 gl_Position=vp*vec4(point,1.);
 gl_Position.z-=nearer;
 gl_PointSize=size;
 tint=paint[kind&1u];
}";
const FRAGMENT: &str = "in vec3 tint;out vec4 outColor;void main(){outColor=vec4(tint,1.);}";
const POINT: usize = 16;

pub struct Dots {
    program: u32,
    vao: u32,
    /// Each chunk's buffer and the points in it.
    buffers: Vec<(u32, usize)>,
    /// The cloud the buffers hold.
    began: u64,
}

impl Dots {
    /// # Safety
    /// A GL context is current, its functions loaded.
    pub unsafe fn new(prefix: &str, desktop: bool) -> Result<Self> {
        let program = link(prefix, VERTEX, FRAGMENT)?;
        let mut vao = 0;
        gl::GenVertexArrays(1, &mut vao);
        // An embedded profile always takes the size from the shader.
        if desktop {
            gl::Enable(gl::PROGRAM_POINT_SIZE);
        }
        Ok(Self {
            program,
            vao,
            buffers: Vec::new(),
            began: 0,
        })
    }

    /// # Safety
    /// The context of `new` is current.
    pub unsafe fn release(&mut self) {
        for (buffer, _) in self.buffers.drain(..) {
            gl::DeleteBuffers(1, &buffer);
        }
        gl::DeleteVertexArrays(1, &self.vao);
        gl::DeleteProgram(self.program);
    }

    /// Draws `cloud` in dots of `size` pixels; changes the program and the
    /// vertex array bound.
    ///
    /// # Safety
    /// The context of `new` is current.
    pub unsafe fn draw(&mut self, cloud: &PointCloud, vp: Mat4, size: f64) {
        gl::UseProgram(self.program);
        gl::BindVertexArray(self.vao);
        if self.began != cloud.began {
            self.buffers.iter_mut().for_each(|(_, held)| *held = 0);
            self.began = cloud.began;
        }
        let at = |name: &str| {
            let name = CString::new(name).expect("a name");
            gl::GetUniformLocation(self.program, name.as_ptr())
        };
        gl::UniformMatrix4fv(at("vp"), 1, gl::FALSE, vp.to_cols_array().as_ptr());
        gl::Uniform1f(at("size"), size as f32);
        gl::Uniform1f(at("nearer"), point_cloud::NEARER);
        gl::Uniform3fv(at("paint"), 2, point_cloud::colours().as_ptr().cast());
        for (i, chunk) in cloud.chunks.iter().enumerate() {
            if i == self.buffers.len() {
                let mut buffer = 0;
                gl::GenBuffers(1, &mut buffer);
                gl::BindBuffer(gl::ARRAY_BUFFER, buffer);
                let room = (CHUNK * POINT) as isize;
                gl::BufferData(gl::ARRAY_BUFFER, room, std::ptr::null(), gl::DYNAMIC_DRAW);
                self.buffers.push((buffer, 0));
            }
            let (buffer, held) = &mut self.buffers[i];
            gl::BindBuffer(gl::ARRAY_BUFFER, *buffer);
            if *held < chunk.len() {
                gl::BufferSubData(
                    gl::ARRAY_BUFFER,
                    (*held * POINT) as isize,
                    size_of_val(&chunk[*held..]) as isize,
                    chunk[*held..].as_ptr().cast(),
                );
                *held = chunk.len();
            }
            gl::EnableVertexAttribArray(0);
            gl::VertexAttribPointer(0, 3, gl::FLOAT, gl::FALSE, POINT as i32, std::ptr::null());
            gl::EnableVertexAttribArray(1);
            gl::VertexAttribIPointer(1, 1, gl::UNSIGNED_INT, POINT as i32, 12 as *const _);
            gl::DrawArrays(gl::POINTS, 0, chunk.len() as i32);
        }
    }
}
