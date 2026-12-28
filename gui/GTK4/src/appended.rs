// SPDX-License-Identifier: Apache-2.0
//! A vertex buffer for each chunk of a list that only grows, to which only what
//! is new is added.
use sweepersim_gui_shared::chunks::Chunks;

#[derive(Default)]
pub struct Buffers {
    /// Each chunk's buffer and the items in it.
    buffers: Vec<(u32, usize)>,
    /// The list the buffers hold.
    began: u64,
}

impl Buffers {
    /// Calls `draw` with each chunk's buffer bound and filled, and the number of
    /// its items among the first `shown` of the list.
    ///
    /// # Safety
    /// A GL context is current, its functions loaded, and it is the one of the
    /// earlier calls.
    pub unsafe fn each<T: Copy, const N: usize>(
        &mut self,
        list: &Chunks<T, N>,
        shown: usize,
        mut draw: impl FnMut(i32),
    ) {
        if self.began != list.began {
            self.buffers.iter_mut().for_each(|(_, held)| *held = 0);
            self.began = list.began;
        }
        let item = size_of::<T>();
        for (i, chunk) in list.parts.iter().enumerate() {
            if i == self.buffers.len() {
                let mut buffer = 0;
                gl::GenBuffers(1, &mut buffer);
                gl::BindBuffer(gl::ARRAY_BUFFER, buffer);
                let room = (N * item) as isize;
                gl::BufferData(gl::ARRAY_BUFFER, room, std::ptr::null(), gl::DYNAMIC_DRAW);
                self.buffers.push((buffer, 0));
            }
            let (buffer, held) = &mut self.buffers[i];
            gl::BindBuffer(gl::ARRAY_BUFFER, *buffer);
            if *held < chunk.len() {
                gl::BufferSubData(
                    gl::ARRAY_BUFFER,
                    (*held * item) as isize,
                    size_of_val(&chunk[*held..]) as isize,
                    chunk[*held..].as_ptr().cast(),
                );
                *held = chunk.len();
            }
            let count = chunk.len().min(shown.saturating_sub(i * N));
            if count > 0 {
                draw(count as i32);
            }
        }
    }

    /// # Safety
    /// The context of `each` is current.
    pub unsafe fn release(&mut self) {
        for (buffer, _) in self.buffers.drain(..) {
            gl::DeleteBuffers(1, &buffer);
        }
    }
}
