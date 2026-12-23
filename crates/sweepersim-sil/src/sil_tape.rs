// SPDX-License-Identifier: Apache-2.0
//! Recording of the exact bytes each library received and returned, format
//! version 1 (docs/firmware-interface.md, "Replay"). This file needs only the
//! standard library: copy it into a unit test and feed the same bytes to your
//! core.
//!
//! ```text
//! "RSIMTAPE"  u32 version  u32 header_length  header ("key=value\n" lines)
//! 0x01 STEP   varint step                 (step N began at N ms)
//! 0x02 CALL   u8 slot  u8 kind  varint length  varint encoded  bytes
//! 0x00 END    varint steps  u8 truncated
//! ```
//! Integers are little-endian; a varint is LEB128. A block is the C struct of
//! `sil.h`, little-endian, padding zero, stored as the XOR with the previous
//! block of the same kind (all zero at first), then as pairs of
//! `varint zeros, varint n, n bytes` until `length` bytes are covered. The
//! previous block is the one of the same kind and slot.
use std::io::{self, Read, Write};

pub const MAGIC: &[u8; 8] = b"RSIMTAPE";
pub const VERSION: u32 = 1;

/// What a block is. `CONFIG` (the v2 config of the slot) and `STORAGE` (the
/// initial persistent storage, only of a library that takes it) come before
/// the first step; then per step and slot an `INPUT` (`sil.h`
/// `SweeperSimSilInput`, whatever interface the library uses) and, unless the
/// library failed in that call, its `OUTPUT` (`SweeperSimSilOutput`).
pub const CONFIG: u8 = 1;
pub const STORAGE: u8 = 2;
pub const INPUT: u8 = 3;
pub const OUTPUT: u8 = 4;
const KINDS: usize = 5;
/// Longest block: the persistent storage.
const LONGEST: u64 = 1 << 16;

/// One block of one step, `slot` 0 for the application processor and 1 for
/// the microcontroller, in the order the calls happened.
#[derive(Clone, Debug, PartialEq)]
pub struct Block {
    pub step: u64,
    pub slot: u8,
    pub kind: u8,
    pub bytes: Vec<u8>,
}

/// FNV-1a 64, the identity of files named in a header. Not a security hash.
pub fn fnv1a64(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325u64, |h, b| {
        (h ^ u64::from(*b)).wrapping_mul(0x100_0000_01b3)
    })
}

fn put_varint(out: &mut Vec<u8>, mut value: u64) {
    loop {
        let byte = (value & 0x7f) as u8;
        value >>= 7;
        out.push(byte | if value == 0 { 0 } else { 0x80 });
        if value == 0 {
            return;
        }
    }
}

fn bad(what: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, what.to_owned())
}

pub struct Writer<W: Write> {
    out: W,
    previous: [Vec<u8>; 2 * KINDS],
    scratch: Vec<u8>,
    step: Option<u64>,
    steps: u64,
    pub written: u64,
}

impl<W: Write> Writer<W> {
    pub fn new(mut out: W, header: &[(&str, String)]) -> io::Result<Self> {
        let text: String = header
            .iter()
            .map(|(k, v)| format!("{k}={}\n", v.replace(['\n', '\r'], " ")))
            .collect();
        let mut start = MAGIC.to_vec();
        start.extend_from_slice(&VERSION.to_le_bytes());
        start.extend_from_slice(&(text.len() as u32).to_le_bytes());
        start.extend_from_slice(text.as_bytes());
        out.write_all(&start)?;
        Ok(Self {
            out,
            previous: std::array::from_fn(|_| Vec::new()),
            scratch: Vec::new(),
            step: None,
            steps: 0,
            written: start.len() as u64,
        })
    }

    /// Append one block; the step marker is written when the step changes.
    pub fn block(&mut self, step: u64, slot: u8, kind: u8, bytes: &[u8]) -> io::Result<()> {
        self.scratch.clear();
        if self.step != Some(step) {
            self.step = Some(step);
            self.steps += 1;
            self.scratch.push(1);
            put_varint(&mut self.scratch, step);
        }
        let previous = &mut self.previous[usize::from(kind) * 2 + usize::from(slot & 1)];
        previous.resize(bytes.len(), 0);
        for (p, b) in previous.iter_mut().zip(bytes) {
            *p ^= b;
        }
        let mut encoded = Vec::with_capacity(32);
        let mut at = 0;
        while at < previous.len() {
            let zeros = previous[at..].iter().take_while(|b| **b == 0).count();
            at += zeros;
            // A run of literals ends at two zeros in a row.
            let mut end = at;
            while end < previous.len()
                && !(previous[end] == 0 && previous.get(end + 1).is_none_or(|b| *b == 0))
            {
                end += 1;
            }
            put_varint(&mut encoded, zeros as u64);
            put_varint(&mut encoded, (end - at) as u64);
            encoded.extend_from_slice(&previous[at..end]);
            at = end;
        }
        previous.copy_from_slice(bytes);
        self.scratch.extend_from_slice(&[2, slot, kind]);
        put_varint(&mut self.scratch, bytes.len() as u64);
        put_varint(&mut self.scratch, encoded.len() as u64);
        self.scratch.extend_from_slice(&encoded);
        self.out.write_all(&self.scratch)?;
        self.written += self.scratch.len() as u64;
        Ok(())
    }

    pub fn finish(&mut self, truncated: bool) -> io::Result<()> {
        let mut end = vec![0];
        put_varint(&mut end, self.steps);
        end.push(truncated.into());
        self.out.write_all(&end)?;
        self.out.flush()
    }
}

pub struct Reader<R: Read> {
    input: R,
    pub header: Vec<(String, String)>,
    previous: [Vec<u8>; 2 * KINDS],
    step: u64,
    /// Set once the end record has been read: whether the size limit cut the
    /// recording short. A file without one stopped with its process.
    pub ended: Option<bool>,
}

impl<R: Read> Reader<R> {
    pub fn new(mut input: R) -> io::Result<Self> {
        let mut start = [0; 16];
        input.read_exact(&mut start)?;
        if &start[..8] != MAGIC {
            return Err(bad("not a SweeperSim recording"));
        }
        if start[8..12] != VERSION.to_le_bytes() {
            return Err(bad("unsupported recording version"));
        }
        let length = u32::from_le_bytes(start[12..16].try_into().expect("four bytes")) as usize;
        if length > 1 << 16 {
            return Err(bad("header too long"));
        }
        let mut text = vec![0; length];
        input.read_exact(&mut text)?;
        let header = String::from_utf8(text)
            .map_err(|_| bad("header is not text"))?
            .lines()
            .filter_map(|l| l.split_once('=').map(|(k, v)| (k.to_owned(), v.to_owned())))
            .collect();
        Ok(Self {
            input,
            header,
            previous: std::array::from_fn(|_| Vec::new()),
            step: 0,
            ended: None,
        })
    }

    pub fn get(&self, key: &str) -> Option<&str> {
        self.header
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.as_str())
    }

    fn byte(&mut self) -> io::Result<Option<u8>> {
        let mut b = [0];
        loop {
            match self.input.read(&mut b) {
                Ok(0) => return Ok(None),
                Ok(_) => return Ok(Some(b[0])),
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => return Err(e),
            }
        }
    }

    fn varint(&mut self) -> io::Result<u64> {
        let mut value = 0;
        for shift in (0..64).step_by(7) {
            let b = self.byte()?.ok_or_else(|| bad("recording cut off"))?;
            value |= u64::from(b & 0x7f) << shift;
            if b < 0x80 {
                return Ok(value);
            }
        }
        Err(bad("number too long"))
    }

    /// The next block, or none at the end of the file.
    #[allow(clippy::should_implement_trait)]
    pub fn next(&mut self) -> io::Result<Option<Block>> {
        loop {
            match self.byte()? {
                None => return Ok(None),
                Some(0) => {
                    self.varint()?;
                    self.ended = Some(self.byte()?.ok_or_else(|| bad("recording cut off"))? != 0);
                    return Ok(None);
                }
                Some(1) => self.step = self.varint()?,
                Some(2) => {
                    let slot = self.byte()?.ok_or_else(|| bad("recording cut off"))?;
                    let kind = self.byte()?.ok_or_else(|| bad("recording cut off"))?;
                    let (length, encoded) = (self.varint()?, self.varint()?);
                    if usize::from(kind) >= KINDS
                        || slot > 1
                        || length > LONGEST
                        || encoded > 2 * LONGEST
                    {
                        return Err(bad("invalid block"));
                    }
                    let mut packed = vec![0; encoded as usize];
                    self.input.read_exact(&mut packed)?;
                    let mut rest = Reader {
                        input: packed.as_slice(),
                        header: Vec::new(),
                        previous: std::array::from_fn(|_| Vec::new()),
                        step: 0,
                        ended: None,
                    };
                    let block = &mut self.previous[usize::from(kind) * 2 + usize::from(slot)];
                    block.resize(length as usize, 0);
                    let mut at = 0usize;
                    while at < block.len() {
                        let zeros = rest.varint()? as usize;
                        let count = rest.varint()? as usize;
                        at = at.checked_add(zeros).ok_or_else(|| bad("invalid block"))?;
                        let end = at
                            .checked_add(count)
                            .filter(|e| *e <= block.len())
                            .ok_or_else(|| bad("invalid block"))?;
                        for b in &mut block[at..end] {
                            *b ^= rest.byte()?.ok_or_else(|| bad("recording cut off"))?;
                        }
                        at = end;
                    }
                    return Ok(Some(Block {
                        step: self.step,
                        slot,
                        kind,
                        bytes: block.clone(),
                    }));
                }
                Some(_) => return Err(bad("unknown record")),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn blocks_come_back_byte_for_byte() {
        let mut file = Vec::new();
        let blocks: Vec<Vec<u8>> = (0..50u32)
            .map(|i| {
                (0..400u32)
                    .map(|j| if j % 37 < i % 7 { (i * j) as u8 } else { 0 })
                    .collect()
            })
            .collect();
        let mut writer = Writer::new(&mut file, &[("seed", "4".into())]).unwrap();
        for (i, bytes) in blocks.iter().enumerate() {
            // Lengths may change from block to block.
            writer
                .block(i as u64 / 2, 1, INPUT, &bytes[..bytes.len() - i])
                .unwrap();
        }
        writer.finish(true).unwrap();
        let mut reader = Reader::new(file.as_slice()).unwrap();
        assert_eq!(reader.get("seed"), Some("4"));
        for (i, bytes) in blocks.iter().enumerate() {
            let block = reader.next().unwrap().unwrap();
            assert_eq!(
                (block.step, block.slot, block.kind),
                (i as u64 / 2, 1, INPUT)
            );
            assert_eq!(block.bytes, &bytes[..bytes.len() - i]);
        }
        assert_eq!(reader.next().unwrap(), None);
        assert_eq!(reader.ended, Some(true));
        assert!(Reader::new(&b"something else, long enough"[..]).is_err());
        let cut = &file[..file.len() / 2];
        let mut reader = Reader::new(cut).unwrap();
        while let Ok(Some(_)) = reader.next() {}
        assert_eq!(reader.ended, None);
    }
}
