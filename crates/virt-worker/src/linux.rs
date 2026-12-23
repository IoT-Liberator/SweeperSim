// SPDX-License-Identifier: Apache-2.0
//! Loading an AArch64 Linux `Image` as its boot protocol asks: the device tree
//! address in X0, MMU off, interrupts masked, EL1.

use crate::fdt;
use crate::machine::{Machine, RAM_BASE};
use cpu_backend::vcpu::{Reg, Vcpu};

/// EL1h with D, A, I and F masked.
pub const PSTATE_EL1: u64 = 0x3c5;
const ARM64_MAGIC: &[u8] = b"ARM\x64";

/// Guest addresses the loader chose.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Placed {
    pub entry: u64,
    pub dtb: u64,
}

pub fn load<V: Vcpu>(
    machine: &mut Machine<V>,
    image: &[u8],
    initrd: Option<&[u8]>,
    bootargs: &str,
) -> Result<Placed, String> {
    if image.get(56..60) != Some(ARM64_MAGIC) {
        return Err("not an uncompressed AArch64 Linux Image (no ARM\\x64 magic)".into());
    }
    let field = |at: usize| u64::from_le_bytes(image[at..at + 8].try_into().unwrap_or_default());
    let (text_offset, image_size) = (field(8), field(16).max(image.len() as u64));
    let entry = RAM_BASE + text_offset;
    let ram_size = machine.ram().len() as u64;
    // The device tree and then the RAM disk, 2 MiB aligned, past the kernel's
    // own claim (its bss included).
    let align = |v: u64| v.next_multiple_of(2 << 20);
    let dtb = align(entry + image_size);
    let initrd_at = dtb + (2 << 20);
    let end = initrd_at + initrd.map_or(0, |i| i.len() as u64);
    if end > RAM_BASE + ram_size {
        return Err(format!(
            "kernel and RAM disk need {} MiB of RAM",
            (end - RAM_BASE) >> 20
        ));
    }
    let tree = fdt::build(ram_size, bootargs, initrd.map(|_| (initrd_at, end)));
    machine.load(entry, image)?;
    machine.load(dtb, &tree)?;
    if let Some(initrd) = initrd {
        machine.load(initrd_at, initrd)?;
    }
    start(machine, entry, dtb)?;
    Ok(Placed { entry, dtb })
}

/// The registers of a freshly booted CPU.
pub fn start<V: Vcpu>(machine: &mut Machine<V>, entry: u64, x0: u64) -> Result<(), String> {
    for n in 1..4 {
        machine.cpu.set_reg(Reg::X(n), 0)?;
    }
    machine.cpu.set_reg(Reg::X(0), x0)?;
    machine.cpu.set_reg(Reg::Pstate, PSTATE_EL1)?;
    machine.cpu.set_reg(Reg::Pc, entry)
}

/// The same for a 32-bit ARM kernel on an AArch32 vCPU (KVM only): R0 = 0,
/// R1 = no machine number, R2 = the device tree, SVC mode, interrupts masked.
pub fn start_aarch32<V: Vcpu>(
    machine: &mut Machine<V>,
    entry: u64,
    dtb: u64,
) -> Result<(), String> {
    machine.cpu.set_reg(Reg::X(0), 0)?;
    machine.cpu.set_reg(Reg::X(1), 0xffff_ffff)?;
    machine.cpu.set_reg(Reg::X(2), dtb)?;
    machine.cpu.set_reg(Reg::Pstate, 0x1d3)?;
    machine.cpu.set_reg(Reg::Pc, entry)
}

/// A `newc` cpio archive with `/dev/console` and `init` as `/init`.
pub fn initramfs(init: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut inode = 0u32;
    let mut member = |name: &str, mode: u32, major: u32, minor: u32, content: &[u8]| {
        inode += 1;
        let fields = [
            inode,
            mode,
            0,
            0,
            1,
            0,
            content.len() as u32,
            0,
            0,
            major,
            minor,
            name.len() as u32 + 1,
            0,
        ];
        out.extend_from_slice(b"070701");
        for field in fields {
            out.extend_from_slice(format!("{field:08X}").as_bytes());
        }
        out.extend_from_slice(name.as_bytes());
        out.push(0);
        out.resize(out.len().next_multiple_of(4), 0);
        out.extend_from_slice(content);
        out.resize(out.len().next_multiple_of(4), 0);
    };
    member("dev", 0o040755, 0, 0, &[]);
    member("dev/console", 0o020600, 5, 1, &[]);
    member("init", 0o100755, 0, 0, init);
    member("TRAILER!!!", 0, 0, 0, &[]);
    out
}
