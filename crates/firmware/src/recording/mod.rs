// SPDX-License-Identifier: Apache-2.0
//! Input recordings (`.rec`): what each firmware library was given and what it
//! answered, step by step. A recording describes itself: it holds the robot's
//! lists as each processor got them, so it replays into any library of this
//! interface version, in the simulator or in a unit test:
//!
//! ```text
//! let recording = Recording::open("run.rec")?;
//! let replay = recording.replay_into::<MyFirmware>("mcu")?;
//! assert_eq!(replay.difference, None);
//! ```
//!
//! The file: `SWEEPREC`, the format version and the length of the text header
//! as 32-bit little-endian integers, the header (`key=value` lines), then
//! records: `1 step` (a new step), `2 processor kind length packed-length
//! packed` (a block), `0 steps truncated` (the end, with the number of `1`
//! records before it). Numbers outside blocks are LEB128. A block is packed as
//! the XOR with the processor's previous block of the same kind, written as
//! runs: how many are zero, how many follow, those bytes.
//!
//! What a block holds, little-endian, with the lengths of the header's lists:
//! - kind 1, the flash at the start: its bytes;
//! - kind 2, what a step was given: `u64` time in ns; an `f64` for each input;
//!   `u32` rays, each `u64` time, `u32` bin, `u32` scanner, `f64` metres,
//!   `f64` angle; `u32` changes, each `u64` time, `u32` input, `f64` value;
//!   for each port `u32` length, the bytes received, `u32` room to send;
//! - kind 3, what it answered: `i32` result; an `f64` for each output; for each
//!   port `u32` length and the bytes sent; `u32` length and the error sentence.

mod replay;
mod write;

pub use replay::{Difference, Recording, Replay, ReplayError};
pub use write::Writer;

use crate::c;
use std::io;

/// The first eight bytes of a recording.
pub const MAGIC: &[u8; 8] = b"SWEEPREC";
/// The format's version.
pub const VERSION: u32 = 1;

/// Kinds of block: a processor's flash at the start, what a step was given and
/// what it answered.
const STORAGE: u8 = 1;
const INPUT: u8 = 2;
const OUTPUT: u8 = 3;
/// Longest block and header.
const LONGEST: u64 = 4 << 20;
/// A block names its processor in one byte.
const PROCESSORS: usize = 256;

fn bad(what: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, what)
}

/// The lengths one processor's blocks have, from what `start` was given.
#[derive(Clone, Copy)]
struct Counts {
    inputs: usize,
    outputs: usize,
    ports: usize,
}

/// The bytes of an output block: the same when recording and when replaying.
///
/// # Safety
/// As [`Writer::output`].
unsafe fn answer(
    block: &mut Vec<u8>,
    counts: Counts,
    output: &c::StepOutput,
    code: i32,
    error: &[u8],
) {
    block.extend_from_slice(&code.to_le_bytes());
    // SAFETY: the caller's promise: the robot's lengths, and each port's bytes
    // within its capacity.
    unsafe {
        for value in list(output.values, counts.outputs) {
            block.extend_from_slice(&value.to_le_bytes());
        }
        for send in list(output.send, counts.ports) {
            put_bytes(
                block,
                list(send.bytes, send.count.min(send.capacity) as usize),
            );
        }
    }
    put_bytes(block, error.split(|b| *b == 0).next().unwrap_or_default());
}

/// # Safety
/// `items` points to `count` items, or `count` is 0.
unsafe fn list<'a, T>(items: *const T, count: usize) -> &'a [T] {
    if count == 0 {
        &[]
    } else {
        // SAFETY: not empty, so `count` items by the caller's promise.
        unsafe { std::slice::from_raw_parts(items, count) }
    }
}

fn put_number(out: &mut Vec<u8>, mut value: u64) {
    loop {
        let byte = (value & 0x7f) as u8;
        value >>= 7;
        out.push(byte | if value == 0 { 0 } else { 0x80 });
        if value == 0 {
            return;
        }
    }
}

fn put_bytes(block: &mut Vec<u8>, bytes: &[u8]) {
    block.extend_from_slice(&(bytes.len() as u32).to_le_bytes());
    block.extend_from_slice(bytes);
}
