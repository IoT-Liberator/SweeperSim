// SPDX-License-Identifier: Apache-2.0
//! Incremental TLM2 reader. The platform supplies bytes from the local recording.
//! Incomplete records remain buffered until the producer flushes the next batch.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Compass {
    pub tick: u64,
    pub ap: u64,
    pub gain: f64,
    pub x: i16,
    pub y: i16,
    pub z: i16,
    pub addr: u8,
    pub meta: u8,
}
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Electrical {
    abi: u32,
    pub(super) size: u32,
    pub epoch: u32,
    pub flags: u32,
    pub count: u32,
    pub available: u32,
    pub tick: u64,
    pub values: [f32; 18],
    pub compass: [Compass; 2],
}
#[derive(Default)]
pub(super) struct Stream {
    pending: Vec<u8>,
    header: bool,
    invalid: bool,
    latest: Electrical,
}
impl Stream {
    pub fn latest(&self) -> Electrical {
        Electrical {
            abi: 1,
            size: std::mem::size_of::<Electrical>() as u32,
            ..self.latest
        }
    }
    pub fn feed(&mut self, bytes: &[u8]) -> Option<()> {
        if self.invalid {
            return None;
        }
        if self.latest.available & 8 != 0 {
            return Some(());
        }
        self.pending.extend_from_slice(bytes);
        let mut i = 0;
        if !self.header {
            if self.pending.len() < 16 {
                return Some(());
            }
            if &self.pending[..8] != b"RSimTLM2"
                || self.pending[8..12] != 72000000u32.to_le_bytes()
                || self.pending[12..16] != 60u32.to_le_bytes()
            {
                self.invalid = true;
                return None;
            }
            self.header = true;
            i = 16;
        }
        while self.pending.len() - i >= 16 {
            let record = &self.pending[i..];
            let kind = u16::from_le_bytes(record[..2].try_into().ok()?);
            let len = u16::from_le_bytes(record[2..4].try_into().ok()?) as usize;
            if record.len() < 16 + len {
                break;
            }
            let e = &mut self.latest;
            if kind == 255 {
                e.available |= 8;
                i = self.pending.len();
                break;
            }
            let epoch = u32::from_le_bytes(record[4..8].try_into().ok()?);
            let tick = u64::from_le_bytes(record[8..16].try_into().ok()?);
            let data = &record[16..16 + len];
            if epoch != e.epoch {
                *e = Electrical {
                    epoch,
                    ..Default::default()
                }
            }
            match (kind, len) {
                (5, 76) => {
                    e.flags = u32::from_le_bytes(data[..4].try_into().ok()?);
                    e.tick = tick;
                    e.available |= 1;
                    e.count = e.count.saturating_add(1);
                    for (dst, word) in e.values.iter_mut().zip(data[4..].chunks_exact(4)) {
                        *dst = f32::from_le_bytes(word.try_into().ok()?);
                    }
                }
                (6 | 7, 24) => {
                    let addr = data[14];
                    let meta = data[15];
                    let gain = f64::from_le_bytes(data[16..].try_into().ok()?);
                    if addr == 0 || addr >= 128 || meta >= 96 || !gain.is_finite() || gain <= 0. {
                        self.invalid = true;
                        return None;
                    }
                    let ap = u64::from_le_bytes(data[..8].try_into().ok()?);
                    let axis = |i: usize| i16::from_le_bytes([data[i], data[i + 1]]);
                    e.compass[(kind - 6) as usize] = Compass {
                        tick,
                        ap,
                        gain,
                        x: axis(8),
                        y: axis(10),
                        z: axis(12),
                        addr,
                        meta,
                    };
                    e.available |= 1 << (kind - 5);
                }
                _ => {}
            }
            i += 16 + len;
        }
        self.pending.drain(..i);
        Some(())
    }
}
