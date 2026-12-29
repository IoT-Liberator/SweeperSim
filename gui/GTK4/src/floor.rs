// SPDX-License-Identifier: Apache-2.0
//! The floor the brushes have swept, in the scene's depth buffer.
use crate::{appended::Buffers, renderer::link};
use glam::Mat4;
use std::ffi::CString;
use sweepersim_gui_shared::{
    brush_floor::{BrushFloor, Corner},
    Result,
};

const VERTEX: &str = "layout(location=0) in vec3 point;
layout(location=1) in vec2 off;
uniform mat4 vp;
uniform vec4 paint;
uniform float grow,fade;
out vec4 tint;
void main(){
 gl_Position=vp*vec4(point+vec3(off*grow,0.),1.);
 tint=vec4(paint.rgb,paint.a*(1.-fade*dot(off,off)));
}";
const FRAGMENT: &str = "in vec4 tint;out vec4 outColor;void main(){outColor=tint;}";

pub struct Floor {
    program: u32,
    vao: u32,
    layers: [Buffers; 3],
}

impl Floor {
    /// # Safety
    /// A GL context is current, its functions loaded.
    pub unsafe fn new(prefix: &str) -> Result<Self> {
        let program = link(prefix, VERTEX, FRAGMENT)?;
        let mut vao = 0;
        gl::GenVertexArrays(1, &mut vao);
        Ok(Self {
            program,
            vao,
            layers: Default::default(),
        })
    }

    /// # Safety
    /// The context of `new` is current.
    pub unsafe fn release(&mut self) {
        self.layers.iter_mut().for_each(|layer| layer.release());
        gl::DeleteVertexArrays(1, &self.vao);
        gl::DeleteProgram(self.program);
    }

    /// Draws `floor`, `px` metres being one pixel; the see-through layers paint
    /// each pixel once, which the stencil buffer counts, and write no depth.
    /// Changes the program and the vertex array bound.
    ///
    /// # Safety
    /// The context of `new` is current.
    pub unsafe fn draw(
        &mut self,
        floor: &BrushFloor,
        vp: Mat4,
        px: f64,
        dark: bool,
        brushes: [bool; 2],
    ) {
        gl::UseProgram(self.program);
        gl::BindVertexArray(self.vao);
        let at = |name: &str| {
            let name = CString::new(name).expect("a name");
            gl::GetUniformLocation(self.program, name.as_ptr())
        };
        gl::UniformMatrix4fv(at("vp"), 1, gl::FALSE, vp.to_cols_array().as_ptr());
        gl::Enable(gl::BLEND);
        gl::BlendFuncSeparate(
            gl::SRC_ALPHA,
            gl::ONE_MINUS_SRC_ALPHA,
            gl::ONE,
            gl::ONE_MINUS_SRC_ALPHA,
        );
        gl::StencilFunc(gl::EQUAL, 0, 0xff);
        gl::StencilOp(gl::KEEP, gl::KEEP, gl::INCR);
        let stride = size_of::<Corner>() as i32;
        for (layer, buffers) in floor.layers(px, dark, brushes).iter().zip(&mut self.layers) {
            gl::DepthMask(u8::from(!layer.once));
            if layer.once {
                gl::Enable(gl::STENCIL_TEST);
            } else {
                gl::Disable(gl::STENCIL_TEST);
            }
            gl::Uniform4fv(at("paint"), 1, layer.colour.as_ptr());
            gl::Uniform1f(at("grow"), layer.grow);
            gl::Uniform1f(at("fade"), layer.fade);
            buffers.each(layer.corners, layer.shown, |count| {
                gl::EnableVertexAttribArray(0);
                gl::VertexAttribPointer(0, 3, gl::FLOAT, gl::FALSE, stride, std::ptr::null());
                gl::EnableVertexAttribArray(1);
                gl::VertexAttribPointer(1, 2, gl::FLOAT, gl::FALSE, stride, 12 as *const _);
                gl::DrawArrays(gl::TRIANGLES, 0, count);
            });
        }
        gl::Disable(gl::STENCIL_TEST);
        gl::Disable(gl::BLEND);
        gl::DepthMask(gl::TRUE);
    }
}
