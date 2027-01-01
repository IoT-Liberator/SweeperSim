// SPDX-License-Identifier: MIT OR Apache-2.0
//! The device tree of the machine, written as a flattened blob so that no
//! `dtc` is needed and the tree cannot drift from the address map.

use crate::machine::{GIC_BASE, RAM_BASE, UART_BASE, UART_SPI};
use sweepersim_error::Error;

const BEGIN: u32 = 1;
const END_NODE: u32 = 2;
const PROP: u32 = 3;
const NOP: u32 = 4;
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

    fn finish(mut self, reserve: &[(u64, u64)]) -> Vec<u8> {
        self.word(END);
        const HEADER: u32 = 40;
        // An empty entry ends the memory reservation map.
        let map: Vec<u8> = reserve
            .iter()
            .chain(&[(0, 0)])
            .flat_map(|&(at, size)| [at.to_be_bytes(), size.to_be_bytes()].concat())
            .collect();
        let structure = HEADER + map.len() as u32;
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
        blob.extend_from_slice(&map);
        blob.extend_from_slice(&self.body);
        blob.extend_from_slice(&self.strings);
        blob
    }
}

/// A tree someone else built, to be changed and written out again.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Tree {
    /// Memory reservations, address and size.
    pub reserve: Vec<(u64, u64)>,
    pub root: Node,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Node {
    pub name: String,
    pub properties: Vec<(String, Vec<u8>)>,
    pub children: Vec<Node>,
}

impl Node {
    pub fn get(&self, name: &str) -> Option<&[u8]> {
        let found = self.properties.iter().find(|p| p.0 == name);
        found.map(|p| p.1.as_slice())
    }

    /// Add or replace a property.
    pub fn set(&mut self, name: &str, value: Vec<u8>) -> &mut Self {
        match self.properties.iter_mut().find(|p| p.0 == name) {
            Some(property) => property.1 = value,
            None => self.properties.push((name.into(), value)),
        }
        self
    }

    pub fn cells(&mut self, name: &str, cells: &[u32]) -> &mut Self {
        self.set(name, cells.iter().flat_map(|c| c.to_be_bytes()).collect())
    }

    pub fn text(&mut self, name: &str, values: &[&str]) -> &mut Self {
        let bytes = values.iter().flat_map(|v| v.bytes().chain([0]));
        self.set(name, bytes.collect())
    }

    /// The child of that name, made if there is none.
    pub fn child(&mut self, name: &str) -> &mut Node {
        let at = match self.children.iter().position(|c| c.name == name) {
            Some(at) => at,
            None => {
                self.children.push(Node {
                    name: name.into(),
                    ..Node::default()
                });
                self.children.len() - 1
            }
        };
        &mut self.children[at]
    }

    fn write(&self, to: &mut Writer) {
        to.begin(&self.name);
        for (name, value) in &self.properties {
            to.raw(name, value);
        }
        self.children.iter().for_each(|child| child.write(to));
        to.end();
    }
}

impl Tree {
    /// Read a flattened device tree.
    pub fn parse(blob: &[u8]) -> Result<Self, Error> {
        let short = || Error::damaged("the device tree is cut short");
        let word = |at: usize| -> Result<u32, Error> {
            let bytes = blob.get(at..at + 4).ok_or_else(short)?;
            Ok(u32::from_be_bytes(bytes.try_into().map_err(|_| short())?))
        };
        if word(0)? != 0xd00d_feed || word(4)? as usize > blob.len() {
            return Err(Error::fault("not a whole flattened device tree"));
        }
        let text = |at: usize| -> Result<(String, usize), Error> {
            let rest = blob.get(at..).ok_or_else(short)?;
            let length = rest.iter().position(|&b| b == 0).ok_or_else(short)?;
            let text = String::from_utf8_lossy(&rest[..length]).into_owned();
            Ok((text, length + 1))
        };
        let (mut at, strings) = (word(8)? as usize, word(12)? as usize);
        let mut reserve = Vec::new();
        let mut entry = word(16)? as usize;
        loop {
            let pair =
                |at: usize| Ok::<_, Error>(u64::from(word(at)?) << 32 | u64::from(word(at + 4)?));
            let range = (pair(entry)?, pair(entry + 8)?);
            if range == (0, 0) {
                break;
            }
            reserve.push(range);
            entry += 16;
        }
        // The nodes still open, outermost first.
        let mut open: Vec<Node> = Vec::new();
        let mut root = None;
        loop {
            let token = word(at)?;
            at += 4;
            match token {
                BEGIN => {
                    let (name, length) = text(at)?;
                    at = (at + length).next_multiple_of(4);
                    open.push(Node {
                        name,
                        ..Node::default()
                    });
                }
                PROP => {
                    let (length, name) = (word(at)? as usize, word(at + 4)? as usize);
                    let value = blob.get(at + 8..at + 8 + length).ok_or_else(short)?;
                    let (name, _) = text(strings + name)?;
                    let node = open
                        .last_mut()
                        .ok_or_else(|| Error::fault("a property outside any node"))?;
                    node.properties.push((name, value.to_vec()));
                    at = (at + 8 + length).next_multiple_of(4);
                }
                END_NODE => {
                    let node = open
                        .pop()
                        .ok_or_else(|| Error::fault("a node ends that never began"))?;
                    match open.last_mut() {
                        Some(parent) => parent.children.push(node),
                        None => root = Some(node),
                    }
                }
                NOP => {}
                END => break,
                _ => {
                    return Err(Error::fault(format!(
                        "unknown device tree token {token:#x}"
                    )))
                }
            }
        }
        match root {
            Some(root) if open.is_empty() => Ok(Self { reserve, root }),
            _ => Err(Error::fault("the device tree has no complete root")),
        }
    }

    pub fn to_bytes(&self) -> Vec<u8> {
        let mut writer = Writer::default();
        self.root.write(&mut writer);
        writer.finish(&self.reserve)
    }
}

/// `initrd` is the guest physical range of the initial RAM disk.
pub fn build(ram_size: u64, cpus: u32, bootargs: &str, initrd: Option<(u64, u64)>) -> Vec<u8> {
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
    for cpu in 0..cpus {
        t.begin(&format!("cpu@{cpu}"));
        t.text("device_type", &["cpu"]);
        t.text("compatible", &["arm,armv8"]);
        t.cells("reg", &[cpu]);
        t.text("enable-method", &["psci"]);
        t.end();
    }
    t.end();

    t.begin("psci");
    t.text("compatible", &["arm,psci-1.0", "arm,psci-0.2"]);
    t.text("method", &["hvc"]);
    t.end();

    t.begin("timer");
    t.text("compatible", &["arm,armv8-timer"]);
    // Secure physical, physical, virtual, hypervisor PPIs; level, low.
    let level_low = ((1 << cpus) - 1) << 8 | 8;
    t.cells(
        "interrupts",
        &[13, 14, 11, 10].map(|ppi| [1, ppi, level_low]).concat(),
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
    t.finish(&[])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_header_describes_the_blob() {
        let blob = build(
            64 << 20,
            1,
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

    #[test]
    fn a_tree_reads_back_what_it_wrote() {
        let blob = build(64 << 20, 1, "console=ttyAMA0", None);
        let mut tree = Tree::parse(&blob).unwrap();
        assert_eq!(tree.to_bytes(), blob);

        tree.reserve.push((0x1000, 0x2000));
        tree.root
            .child("chosen")
            .text("bootargs", &["a much longer command line than before"])
            .cells("linux,initrd-start", &[1, 2]);
        let again = Tree::parse(&tree.to_bytes()).unwrap();
        assert_eq!(again, tree);
        assert!(Tree::parse(&blob[..blob.len() - 1]).is_err());
        assert!(Tree::parse(b"not a device tree").is_err());
    }
}
