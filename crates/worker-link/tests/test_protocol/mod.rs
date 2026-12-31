// SPDX-License-Identifier: MIT OR Apache-2.0
//! What `ipc-test-worker` answers and the two-process tests ask: the test
//! opcodes, their words and the profile's number.
#![allow(dead_code)] // Each side uses its part.

use sweepersim_worker_link::proto::Payload;

pub const ECHO: u32 = 0x7001;
pub const PRODUCE: u32 = 0x7002;
pub const CONSUME: u32 = 0x7003;
pub const DECIDE: u32 = 0x7004;
pub const RAM_PATTERN: u32 = 0x7005;
pub const HANG: u32 = 0x7006;
pub const DOUBLE_REPLY: u32 = 0x7007;
pub const BOGUS_REPLY: u32 = 0x7008;
pub const CORRUPT_TAIL: u32 = 0x7009;
pub const LIE_ABOUT_BACKLOG: u32 = 0x700a;
pub const BUSY: u32 = 0x700b;
pub const TEST_PROFILE: u32 = 0x7e57;

#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct Words {
    pub a: u64,
    pub b: u64,
}

// SAFETY: `repr(C)`, two `u64`: no padding, any bits are valid.
unsafe impl Payload for Words {
    const VERSION: u16 = 1;
}
