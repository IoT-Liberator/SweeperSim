// SPDX-License-Identifier: Apache-2.0
//! What a firmware under software in the loop needs from the simulator:
//! the `repr(C)` structs of `sil.h` ([`Sensors`], [`io::Board`], the v2
//! [`v2::Config`], [`v2::Input`] and [`v2::Output`]), the reader of recordings
//! ([`tape`]) and a small helper for the processor link ([`link`]).
//! No dependencies. The contract is `docs/firmware-interface.md`.
//!
//! ```ignore
//! use sweepersim_sil::{v2, link};
//! use std::ffi::c_void;
//!
//! #[no_mangle]
//! pub unsafe extern "C" fn sweepersim_sil_v2_create(config: *const v2::Config) -> *mut c_void { .. }
//! #[no_mangle]
//! pub unsafe extern "C" fn sweepersim_sil_v2_step(ctx: *mut c_void, input: *const v2::Input, output: *mut v2::Output) -> i32 { .. }
//! #[no_mangle]
//! pub unsafe extern "C" fn sweepersim_sil_v2_destroy(ctx: *mut c_void) { .. }
//! ```
#![allow(clippy::all)]

// The engine compiles these same files, so the layouts cannot drift.
#[path = "../../sim-core/src/sil_contract.rs"]
mod contract;
pub use contract::*;

/// The reader (and writer) of recordings.
#[path = "../../sim-core/src/sil_tape.rs"]
pub mod tape;

/// The struct a recorded block holds, when it has that struct's size.
fn plain<T: Copy>(block: &tape::Block, kind: u8) -> Option<T> {
    (block.kind == kind && block.bytes.len() == core::mem::size_of::<T>())
        // SAFETY: the size matches, and the structs read this way hold only
        // integers and floats.
        .then(|| unsafe { core::ptr::read_unaligned(block.bytes.as_ptr().cast::<T>()) })
}

pub fn recorded_config(block: &tape::Block) -> Option<v2::Config> {
    plain(block, tape::CONFIG)
}

pub fn recorded_input(block: &tape::Block) -> Option<v2::Input> {
    plain(block, tape::INPUT)
}

pub fn recorded_output(block: &tape::Block) -> Option<v2::Output> {
    plain(block, tape::OUTPUT)
}

pub mod link {
    //! Frames of the processor link, on top of [`v2`](crate::v2).
    use super::v2::{Frame, Input, Output, FRAMES_PER_STEP, PAYLOAD_MAX};

    /// Numbers outgoing frames. The host never changes `seq`.
    #[derive(Clone, Copy, Debug, Default)]
    pub struct Sender {
        pub next: u32,
    }

    impl Sender {
        /// Append a frame to this step's output. False when the step is full,
        /// the wire has no room (`tx_free`) or the payload is too long.
        pub fn send(&mut self, input: &Input, output: &mut Output, payload: &[u8]) -> bool {
            let at = output.tx_count as usize;
            if at >= FRAMES_PER_STEP || at >= input.tx_free as usize || payload.len() > PAYLOAD_MAX {
                return false;
            }
            let mut frame = Frame::default();
            self.next = self.next.wrapping_add(1);
            frame.seq = self.next;
            frame.len = payload.len() as u16;
            frame.data[..payload.len()].copy_from_slice(payload);
            output.tx[at] = frame;
            output.tx_count += 1;
            true
        }
    }

    /// The frames that arrived for this step, oldest first.
    pub fn received(input: &Input) -> impl Iterator<Item = &Frame> {
        input.rx.iter().take(input.rx_count as usize)
    }

    impl Frame {
        pub fn payload(&self) -> &[u8] {
            &self.data[..(self.len as usize).min(PAYLOAD_MAX)]
        }
    }
}
