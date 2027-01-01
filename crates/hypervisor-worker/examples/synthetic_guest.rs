// SPDX-License-Identifier: MIT OR Apache-2.0
//! `synthetic_guest DIR` writes `Image` and `tree.dtb` into DIR: the smallest
//! guest an RK3308 starts, for a check that the worker runs one, without any
//! kernel. It says `ready` on the service console, UART2, and then waits for
//! interrupts for ever.

use std::{env, fs, path::PathBuf};
use sweepersim_hypervisor_worker::fdt;

/// The `Image` header a boot loader takes, then the code.
fn image() -> Vec<u8> {
    const UART2_HIGH: u32 = 0xff0c;
    // Branch over the header's 64 bytes.
    let mut words = vec![0x1400_0010];
    words.resize(14, 0);
    words.extend([u32::from_le_bytes(*b"ARM\x64"), 0]);
    // MOVZ X1, #UART2_HIGH, LSL #16.
    words.push(0xd2a0_0001 | UART2_HIGH << 5);
    for byte in b"ready\n" {
        // MOVZ W0, #byte, then STR W0, [X1].
        words.extend([0x5280_0000 | u32::from(*byte) << 5, 0xb900_0020]);
    }
    // WFI, then back to it.
    words.extend([0xd503_207f, 0x17ff_ffff]);
    let mut bytes: Vec<u8> = words.into_iter().flat_map(u32::to_le_bytes).collect();
    // The header's image size.
    let size = (bytes.len() as u64).to_le_bytes();
    bytes[16..24].copy_from_slice(&size);
    bytes
}

fn main() -> Result<(), String> {
    let folder = PathBuf::from(env::args_os().nth(1).ok_or("usage: synthetic_guest DIR")?);
    let write = |name: &str, bytes: &[u8]| {
        fs::write(folder.join(name), bytes).map_err(|e| format!("{name}: {e}"))
    };
    fs::create_dir_all(&folder).map_err(|e| e.to_string())?;
    write("Image", &image())?;
    write("tree.dtb", &fdt::build(256 << 20, 4, "", None))
}
