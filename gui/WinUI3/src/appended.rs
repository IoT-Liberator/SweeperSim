// SPDX-License-Identifier: Apache-2.0
//! Vertex buffers that follow a list that only grows.
use crate::gpu::buffer;
use sweepersim_gui_shared::chunks::Chunks;
use windows::Win32::Graphics::Direct3D11::{
    ID3D11Buffer, ID3D11Device, ID3D11DeviceContext, D3D11_BIND_VERTEX_BUFFER, D3D11_BOX,
};
use windows_core::Result;

/// A vertex buffer for each chunk of a list that only grows, to which only what
/// is new is added.
#[derive(Default)]
pub(crate) struct Appended {
    /// Each chunk's buffer and the items in it.
    pub(crate) buffers: Vec<(ID3D11Buffer, usize)>,
    /// The list the buffers hold.
    began: u64,
}
impl Appended {
    pub(crate) fn take<T: Copy, const N: usize>(
        &mut self,
        device: &ID3D11Device,
        context: &ID3D11DeviceContext,
        list: &Chunks<T, N>,
    ) -> Result<()> {
        if self.began != list.began {
            self.buffers.iter_mut().for_each(|(_, held)| *held = 0);
            self.began = list.began;
        }
        let item = size_of::<T>();
        for (i, chunk) in list.parts.iter().enumerate() {
            if i == self.buffers.len() {
                let made = buffer(device, D3D11_BIND_VERTEX_BUFFER, N * item, None)?;
                self.buffers.push((made, 0));
            }
            let (buffer, held) = &mut self.buffers[i];
            if *held < chunk.len() {
                let part = D3D11_BOX {
                    left: (*held * item) as u32,
                    right: (chunk.len() * item) as u32,
                    bottom: 1,
                    back: 1,
                    ..Default::default()
                };
                let new = chunk[*held..].as_ptr().cast();
                // SAFETY: the box lies in the buffer of `N` items, and `new` holds the bytes it
                // names.
                unsafe { context.UpdateSubresource(&*buffer, 0, Some(&part), new, 0, 0) };
                *held = chunk.len();
            }
        }
        Ok(())
    }
}
