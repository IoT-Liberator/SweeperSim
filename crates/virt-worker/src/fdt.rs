// SPDX-License-Identifier: Apache-2.0
//! The device tree of the machine, written as a flattened blob so that no
//! `dtc` is needed and the tree cannot drift from the address map.

use crate::machine::{GIC_BASE, RAM_BASE, UART_BASE, UART_SPI};

const BEGIN: u32 = 1;
const END_NODE: u32 = 2;
const PROP: u32 = 3;
const END: u32 = 9;

#[derive(Default)]
struct Writer {
    body: Vec<u8>,
    strings: Vec<u8>,
}

impl Writer {
    fn word(&mut self, value: u32) {
        self.body.extend_from_slice(&value.to_be_bytes());
    }

    fn pad(&mut self) {
        while self.body.len() % 4 != 0 {
            self.body.push(0);
        }
    }

    fn begin(&mut self, name: &str) {
        self.word(BEGIN);
        self.body.extend_from_slice(name.as_bytes());
        self.body.push(0);
        self.pad();
    }

    fn end(&mut self) {
        self.word(END_NODE);
    }

    fn name_offset(&mut self, name: &str) -> u32 {
        let mut at = 0;
        for existing in self.strings.split(|&b| b == 0) {
            if existing == name.as_bytes() {
                return at as u32;
            }
            at += existing.len() + 1;
        }
        let at = self.strings.len() as u32;
        self.strings.extend_from_slice(name.as_bytes());
        self.strings.push(0);
        at
    }

    fn raw(&mut self, name: &str, value: &[u8]) {
        let offset = self.name_offset(name);
        self.word(PROP);
        self.word(value.len() as u32);
        self.word(offset);
        self.body.extend_from_slice(value);
        self.pad();
    }

    fn cells(&mut self, name: &str, cells: &[u32]) {
        let bytes: Vec<u8> = cells.iter().flat_map(|c| c.to_be_bytes()).collect();
        self.raw(name, &bytes);
    }

    fn text(&mut self, name: &str, values: &[&str]) {
        let bytes: Vec<u8> = values.iter().flat_map(|v| v.bytes().chain([0])).collect();
        self.raw(name, &bytes);
    }

    fn finish(mut self) -> Vec<u8> {
        self.word(END);
        const HEADER: u32 = 40;
        // One empty entry ends the memory reservation map.
        const RESERVE: u32 = 16;
        let structure = HEADER + RESERVE;
        let strings = structure + self.body.len() as u32;
        let total = strings + self.strings.len() as u32;
        let header = [
            0xd00d_feed,
            total,
            structure,
            strings,
            HEADER,
            17,
            16,
            0,
            self.strings.len() as u32,
            self.body.len() as u32,
        ];
        let mut blob: Vec<u8> = header.iter().flat_map(|w| w.to_be_bytes()).collect();
        blob.resize(structure as usize, 0);
        blob.extend_from_slice(&self.body);
        blob.extend_from_slice(&self.strings);
        blob
    }
}

/// `initrd` is the guest physical range of the initial RAM disk.
pub fn build(ram_size: u64, bootargs: &str, initrd: Option<(u64, u64)>) -> Vec<u8> {
    let pair = |v: u64| [(v >> 32) as u32, v as u32];
    let reg = |ranges: &[(u64, u64)]| -> Vec<u32> {
        ranges
            .iter()
            .flat_map(|&(a, s)| pair(a).into_iter().chain(pair(s)))
            .collect()
    };
    const GIC: u32 = 1;
    const CLOCK: u32 = 2;
    let mut t = Writer::default();
    t.begin("");
    t.text("compatible", &["sweepersim,virt-a64"]);
    t.text("model", &["SweeperSim virtualised ARM64 board"]);
    t.cells("#address-cells", &[2]);
    t.cells("#size-cells", &[2]);
    t.cells("interrupt-parent", &[GIC]);

    t.begin("chosen");
    t.text("bootargs", &[bootargs]);
    t.text("stdout-path", &[&format!("/serial@{UART_BASE:x}")]);
    if let Some((start, end)) = initrd {
        t.cells("linux,initrd-start", &pair(start));
        t.cells("linux,initrd-end", &pair(end));
    }
    t.end();

    t.begin(&format!("memory@{RAM_BASE:x}"));
    t.text("device_type", &["memory"]);
    t.cells("reg", &reg(&[(RAM_BASE, ram_size)]));
    t.end();

    t.begin("cpus");
    t.cells("#address-cells", &[1]);
    t.cells("#size-cells", &[0]);
    t.begin("cpu@0");
    t.text("device_type", &["cpu"]);
    t.text("compatible", &["arm,armv8"]);
    t.cells("reg", &[0]);
    t.text("enable-method", &["psci"]);
    t.end();
    t.end();

    t.begin("psci");
    t.text("compatible", &["arm,psci-1.0", "arm,psci-0.2"]);
    t.text("method", &["hvc"]);
    t.end();

    t.begin("timer");
    t.text("compatible", &["arm,armv8-timer"]);
    // Secure physical, physical, virtual, hypervisor PPIs; level, low.
    t.cells(
        "interrupts",
        &[1, 13, 0x108, 1, 14, 0x108, 1, 11, 0x108, 1, 10, 0x108],
    );
    t.end();

    t.begin("clock-24m");
    t.text("compatible", &["fixed-clock"]);
    t.cells("#clock-cells", &[0]);
    t.cells("clock-frequency", &[24_000_000]);
    t.cells("phandle", &[CLOCK]);
    t.end();

    t.begin(&format!("interrupt-controller@{GIC_BASE:x}"));
    t.text("compatible", &["arm,cortex-a15-gic"]);
    t.cells("interrupt-controller", &[]);
    t.cells("#interrupt-cells", &[3]);
    t.cells(
        "reg",
        &reg(&[(GIC_BASE, 0x1000), (GIC_BASE + 0x1000, 0x2000)]),
    );
    t.cells("phandle", &[GIC]);
    t.end();

    t.begin(&format!("serial@{UART_BASE:x}"));
    t.text("compatible", &["arm,pl011", "arm,primecell"]);
    t.cells("reg", &reg(&[(UART_BASE, 0x1000)]));
    t.cells("interrupts", &[0, UART_SPI, 4]);
    t.cells("clocks", &[CLOCK, CLOCK]);
    t.text("clock-names", &["uartclk", "apb_pclk"]);
    t.end();

    t.end();
    t.finish()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_header_describes_the_blob() {
        let blob = build(
            64 << 20,
            "console=ttyAMA0",
            Some((0x4800_0000, 0x4810_0000)),
        );
        let word = |at: usize| u32::from_be_bytes(blob[at..at + 4].try_into().unwrap()) as usize;
        assert_eq!(word(0), 0xd00d_feed);
        assert_eq!(word(4), blob.len());
        assert_eq!(word(8) % 8, 0);
        assert_eq!(word(8) + word(36), word(12));
        assert_eq!(word(12) + word(32), blob.len());
        assert_eq!(word(word(8) + word(36) - 4), END as usize);
    }
}
