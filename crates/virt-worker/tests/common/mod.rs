// SPDX-License-Identifier: Apache-2.0
//! `examples/arm64-bare/guest.S`, assembled into the test binary.

#[cfg(target_vendor = "apple")]
macro_rules! label {
    ($name:literal) => {
        concat!("_", $name)
    };
}
#[cfg(not(target_vendor = "apple"))]
macro_rules! label {
    ($name:literal) => {
        $name
    };
}

std::arch::global_asm!(
    ".text",
    ".p2align 11",
    concat!(".globl ", label!("bare_guest_start")),
    concat!(label!("bare_guest_start"), ":"),
    include_str!("../../../../examples/arm64-bare/guest.S"),
    concat!(".globl ", label!("bare_guest_end")),
    concat!(label!("bare_guest_end"), ":"),
);

unsafe extern "C" {
    static bare_guest_start: u8;
    static bare_guest_end: u8;
}

pub fn image() -> &'static [u8] {
    // SAFETY: two labels around one block of the text section.
    unsafe {
        let start = std::ptr::addr_of!(bare_guest_start);
        let end = std::ptr::addr_of!(bare_guest_end);
        std::slice::from_raw_parts(start, end as usize - start as usize)
    }
}

