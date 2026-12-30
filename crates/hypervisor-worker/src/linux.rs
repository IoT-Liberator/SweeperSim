// SPDX-License-Identifier: Apache-2.0
//! Loading an AArch64 Linux `Image` as its boot protocol asks: the device tree
//! address in X0, MMU off, interrupts masked, EL1.

use crate::fdt;
use crate::machine::{Machine, RAM_BASE};
use std::ops::Range;
use sweepersim_cpu::vcpu::{Reg, Vcpu};
use sweepersim_error::Error;

/// EL1h with D, A, I and F masked.
pub const PSTATE_EL1: u64 = 0x3c5;
const ARM64_MAGIC: &[u8] = b"ARM\x64";

/// Guest addresses the loader chose.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Placed {
    pub entry: u64,
    pub dtb: u64,
}

/// Load an `Image` onto the simulator's own board, with the tree of
/// [`fdt::build`].
pub fn load<V: Vcpu>(
    machine: &mut Machine<V>,
    image: &[u8],
    initrd: Option<&[u8]>,
    bootargs: &str,
) -> Result<Placed, Error> {
    let size = machine.ram().len() as u64;
    let cpus = machine.cpus() as u32;
    place(machine, RAM_BASE..RAM_BASE + size, image, initrd, |range| {
        Ok(fdt::build(size, cpus, bootargs, range))
    })
}

/// Load an `Image` with the caller's device tree, changing in it only what a
/// boot loader does: the command line, the RAM disk and the `memory` node,
/// which become `bootargs`, `initrd` and `memory`.
pub fn load_with_tree<V: Vcpu>(
    machine: &mut Machine<V>,
    memory: Range<u64>,
    image: &[u8],
    tree: &[u8],
    initrd: Option<&[u8]>,
    bootargs: &str,
) -> Result<Placed, Error> {
    let mut tree = fdt::Tree::parse(tree)?;
    place(machine, memory.clone(), image, initrd, |range| {
        // Two address and two size cells, as every 64-bit tree has at the root.
        for name in ["#address-cells", "#size-cells"] {
            if tree.root.get(name) != Some(&2u32.to_be_bytes()) {
                return Err(Error::fault(format!("the tree's root {name} is not 2")));
            }
        }
        let pair = |v: u64| [(v >> 32) as u32, v as u32];
        let chosen = tree.root.child("chosen");
        chosen.text("bootargs", &[bootargs]);
        if let Some((start, end)) = range {
            chosen
                .cells("linux,initrd-start", &pair(start))
                .cells("linux,initrd-end", &pair(end));
        }
        let is_memory = |n: &fdt::Node| n.get("device_type") == Some(b"memory\0");
        let name = match tree.root.children.iter().find(|n| is_memory(n)) {
            Some(node) => node.name.clone(),
            None => format!("memory@{:x}", memory.start),
        };
        let size = memory.end - memory.start;
        tree.root
            .child(&name)
            .text("device_type", &["memory"])
            .cells("reg", &[pair(memory.start), pair(size)].concat());
        Ok(tree.to_bytes())
    })
}

/// The kernel at its offset in `memory`, then the device tree and the RAM disk.
fn place<V: Vcpu>(
    machine: &mut Machine<V>,
    memory: Range<u64>,
    image: &[u8],
    initrd: Option<&[u8]>,
    tree: impl FnOnce(Option<(u64, u64)>) -> Result<Vec<u8>, Error>,
) -> Result<Placed, Error> {
    if image.get(56..60) != Some(ARM64_MAGIC) {
        return Err(Error::fault(
            "not an uncompressed AArch64 Linux Image (no ARM\\x64 magic)",
        ));
    }
    let field = |at: usize| u64::from_le_bytes(image[at..at + 8].try_into().unwrap_or_default());
    let (text_offset, image_size) = (field(8), field(16).max(image.len() as u64));
    let entry = memory.start + text_offset;
    // The device tree and then the RAM disk, 2 MiB aligned, past the kernel's
    // own claim (its bss included).
    let align = |v: u64| v.next_multiple_of(2 << 20);
    let dtb = align(entry + image_size);
    let initrd_at = dtb + (2 << 20);
    let end = initrd_at + initrd.map_or(0, |i| i.len() as u64);
    if end > memory.end {
        return Err(Error::fault(format!(
            "kernel and RAM disk need {} MiB of RAM",
            (end - memory.start) >> 20
        )));
    }
    let tree = tree(initrd.map(|_| (initrd_at, end)))?;
    if tree.len() as u64 > 2 << 20 {
        return Err(Error::fault("the device tree is over 2 MiB"));
    }
    machine.load(entry, image)?;
    machine.load(dtb, &tree)?;
    if let Some(initrd) = initrd {
        machine.load(initrd_at, initrd)?;
    }
    start(&mut machine.cpu, entry, dtb)?;
    Ok(Placed { entry, dtb })
}

/// The registers of a freshly booted CPU.
pub fn start<V: Vcpu>(cpu: &mut V, entry: u64, x0: u64) -> Result<(), Error> {
    for n in 1..4 {
        cpu.set_reg(Reg::X(n), 0)?;
    }
    cpu.set_reg(Reg::X(0), x0)?;
    cpu.set_reg(Reg::Pstate, PSTATE_EL1)?;
    cpu.set_reg(Reg::Pc, entry)
}

/// The same for a 32-bit ARM kernel on an AArch32 vCPU (KVM only): R0 = 0,
/// R1 = no machine number, R2 = the device tree, SVC mode, interrupts masked.
pub fn start_aarch32<V: Vcpu>(machine: &mut Machine<V>, entry: u64, dtb: u64) -> Result<(), Error> {
    machine.cpu.set_reg(Reg::X(0), 0)?;
    machine.cpu.set_reg(Reg::X(1), 0xffff_ffff)?;
    machine.cpu.set_reg(Reg::X(2), dtb)?;
    machine.cpu.set_reg(Reg::Pstate, 0x1d3)?;
    machine.cpu.set_reg(Reg::Pc, entry)
}

/// A `newc` cpio archive with `/dev/console`, `init` as `/init` and `files` in
/// the root.
pub fn initramfs(init: &[u8], files: &[(&str, &[u8])]) -> Vec<u8> {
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
    for (name, content) in files {
        member(name, 0o100644, 0, 0, content);
    }
    member("TRAILER!!!", 0, 0, 0, &[]);
    out
}
