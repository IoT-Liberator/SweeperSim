// SPDX-License-Identifier: Apache-2.0
//! The protocol between the two processors, as a byte stream so that the same
//! code would run over a UART:
//!
//! ```text
//! A5 5A  len  type  seq:u16  ack:u16  body[len]  crc16:u16
//! ```
//!
//! Integers are little-endian; the CRC (CCITT) covers `len` to the end of the
//! body. `seq` numbers the sender's messages and `ack` is the last `seq` it
//! accepted from the other side. Both messages are sent every 10 ms and only
//! carry state (counters, not events), so a lost one needs no retransmission:
//! the next one says everything again. Each side stops when the other has been
//! silent for too long.

/// Longest encoded message.
pub const MAX_FRAME: usize = 64;
const HEADER: usize = 8;
const STATUS: u8 = 1;
const COMMAND: u8 = 2;

/// An encoded message.
#[derive(Clone, Copy)]
pub struct Frame {
    bytes: [u8; MAX_FRAME],
    len: usize,
}

impl Frame {
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}

/// Faults the motor controller latches until the navigation half clears them.
pub mod fault {
    /// Left, then right: driven, no current: open winding.
    pub const OPEN: [u8; 2] = [1, 2];
    /// Left, then right: driven, current but no pulses: clamped wheel or lost encoder.
    pub const NO_PULSES: [u8; 2] = [4, 8];
}

/// Bits of [`Status::flags`].
pub mod flag {
    pub const DROP_LEFT: u8 = 1;
    pub const DROP_RIGHT: u8 = 2;
    pub const DOCK_PRESENT: u8 = 4;
    pub const CHARGING: u8 = 8;
    pub const BIN_REMOVED: u8 = 16;
    pub const CAP_PRESSED: u8 = 32;
}

/// Motor controller to navigation. Everything that changes is cumulative.
#[derive(Clone, Copy, Default, PartialEq, Debug)]
pub struct Status {
    /// Encoder pulses with the direction applied, wrapping.
    pub pulses: [i32; 2],
    /// Integral of the gyro's yaw rate, microradians, wrapping.
    pub yaw_urad: i32,
    /// Yaw rate now, mrad/s.
    pub gyro_mrad: i16,
    /// Signed wheel speed, mm/s.
    pub wheel_mm_s: [i16; 2],
    /// Acceleration on x and y, mm/s²: shows a tilted body.
    pub accel_mm_s2: [i16; 2],
    pub bumper: u8,
    pub cliff: u8,
    pub flags: u8,
    /// See [`fault`].
    pub faults: u8,
    /// Presses of Start, Dock and Spot so far, wrapping.
    pub keys: [u8; 3],
    pub current_ma: [u16; 2],
    /// Receivers that lately heard the dock's left, right, far left, far right.
    pub ir: [u8; 4],
    pub battery_mv: u16,
}

/// Navigation to motor controller.
#[derive(Clone, Copy, Default, PartialEq, Debug)]
pub struct Command {
    pub linear_mm_s: i16,
    pub angular_mrad_s: i16,
    /// Brushes and fan on.
    pub clean: bool,
    /// Change it to clear the latched faults.
    pub clear: u8,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Body {
    Status(Status),
    Command(Command),
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Message {
    pub seq: u16,
    pub ack: u16,
    pub body: Body,
}

fn crc16(bytes: &[u8]) -> u16 {
    let mut crc = 0xffffu16;
    for &b in bytes {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 { crc << 1 ^ 0x1021 } else { crc << 1 };
        }
    }
    crc
}

struct Writer<'a>(&'a mut [u8], usize);

impl Writer<'_> {
    fn put(&mut self, v: &[u8]) {
        self.0[self.1..self.1 + v.len()].copy_from_slice(v);
        self.1 += v.len();
    }
}

struct Cursor<'a>(&'a [u8]);

impl Cursor<'_> {
    fn take<const N: usize>(&mut self) -> Option<[u8; N]> {
        let head = self.0.get(..N)?.try_into().ok()?;
        self.0 = &self.0[N..];
        Some(head)
    }
    fn u8(&mut self) -> Option<u8> {
        self.take::<1>().map(|b| b[0])
    }
    fn u16(&mut self) -> Option<u16> {
        self.take().map(u16::from_le_bytes)
    }
    fn i16(&mut self) -> Option<i16> {
        self.take().map(i16::from_le_bytes)
    }
    fn i32(&mut self) -> Option<i32> {
        self.take().map(i32::from_le_bytes)
    }
}

pub fn encode(m: &Message) -> Frame {
    let mut f = Frame { bytes: [0; MAX_FRAME], len: 0 };
    let mut w = Writer(&mut f.bytes, HEADER);
    let kind = match &m.body {
        Body::Status(s) => {
            s.pulses.iter().for_each(|v| w.put(&v.to_le_bytes()));
            w.put(&s.yaw_urad.to_le_bytes());
            w.put(&s.gyro_mrad.to_le_bytes());
            s.wheel_mm_s.iter().chain(&s.accel_mm_s2).for_each(|v| w.put(&v.to_le_bytes()));
            w.put(&[s.bumper, s.cliff, s.flags, s.faults]);
            w.put(&s.keys);
            s.current_ma.iter().for_each(|v| w.put(&v.to_le_bytes()));
            w.put(&s.ir);
            w.put(&s.battery_mv.to_le_bytes());
            STATUS
        }
        Body::Command(c) => {
            w.put(&c.linear_mm_s.to_le_bytes());
            w.put(&c.angular_mrad_s.to_le_bytes());
            w.put(&[c.clean as u8, c.clear]);
            COMMAND
        }
    };
    let end = w.1;
    f.bytes[..4].copy_from_slice(&[0xa5, 0x5a, (end - HEADER) as u8, kind]);
    f.bytes[4..6].copy_from_slice(&m.seq.to_le_bytes());
    f.bytes[6..8].copy_from_slice(&m.ack.to_le_bytes());
    let crc = crc16(&f.bytes[2..end]);
    f.bytes[end..end + 2].copy_from_slice(&crc.to_le_bytes());
    f.len = end + 2;
    f
}

fn parse(bytes: &[u8]) -> Option<Message> {
    let mut c = Cursor(&bytes[3..]);
    let kind = c.u8()?;
    let (seq, ack) = (c.u16()?, c.u16()?);
    let body = match kind {
        STATUS => Body::Status(Status {
            pulses: [c.i32()?, c.i32()?],
            yaw_urad: c.i32()?,
            gyro_mrad: c.i16()?,
            wheel_mm_s: [c.i16()?, c.i16()?],
            accel_mm_s2: [c.i16()?, c.i16()?],
            bumper: c.u8()?,
            cliff: c.u8()?,
            flags: c.u8()?,
            faults: c.u8()?,
            keys: c.take()?,
            current_ma: [c.u16()?, c.u16()?],
            ir: c.take()?,
            battery_mv: c.u16()?,
        }),
        COMMAND => Body::Command(Command {
            linear_mm_s: c.i16()?,
            angular_mrad_s: c.i16()?,
            clean: c.u8()? != 0,
            clear: c.u8()?,
        }),
        _ => return None,
    };
    Some(Message { seq, ack, body })
}

/// Finds messages in a byte stream; drops what fails the checksum.
pub struct Decoder {
    buf: [u8; MAX_FRAME],
    len: usize,
    /// Messages rejected by the checksum.
    pub bad: u32,
}

impl Default for Decoder {
    fn default() -> Self {
        Self::new()
    }
}

impl Decoder {
    pub const fn new() -> Self {
        Decoder { buf: [0; MAX_FRAME], len: 0, bad: 0 }
    }

    pub fn push(&mut self, byte: u8) -> Option<Message> {
        if self.len == 0 && byte != 0xa5 || self.len == 1 && byte != 0x5a {
            self.len = usize::from(byte == 0xa5);
            return None;
        }
        self.buf[self.len] = byte;
        self.len += 1;
        if self.len < 3 {
            return None;
        }
        let total = HEADER + self.buf[2] as usize + 2;
        if total > MAX_FRAME {
            self.len = 0;
        } else if self.len == total {
            self.len = 0;
            let crc = u16::from_le_bytes([self.buf[total - 2], self.buf[total - 1]]);
            if crc == crc16(&self.buf[2..total - 2]) {
                return parse(&self.buf[..total - 2]);
            }
            self.bad += 1;
        }
        None
    }
}

/// True when `seq` follows `last` (serial number arithmetic).
pub fn newer(seq: u16, last: u16) -> bool {
    (seq.wrapping_sub(last) as i16) > 0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn decode(d: &mut Decoder, bytes: &[u8]) -> Option<Message> {
        bytes.iter().filter_map(|&b| d.push(b)).last()
    }

    fn status() -> Message {
        let body =
            Status { pulses: [-5, 70_000], yaw_urad: -1, keys: [1, 2, 3], battery_mv: 14_400, ..Status::default() };
        Message { seq: 65535, ack: 7, body: Body::Status(body) }
    }

    #[test]
    fn messages_survive_the_round_trip_and_noise_between_them() {
        let mut d = Decoder::new();
        assert_eq!(decode(&mut d, &[0, 0xa5, 0xa5]), None);
        assert_eq!(decode(&mut d, encode(&status()).bytes()), Some(status()));
        let cmd = Message {
            seq: 1,
            ack: 0,
            body: Body::Command(Command { linear_mm_s: -90, clean: true, ..Command::default() }),
        };
        assert_eq!(decode(&mut d, encode(&cmd).bytes()), Some(cmd));
    }

    #[test]
    fn any_flipped_bit_is_rejected_and_the_next_message_is_read() {
        let good = encode(&status());
        for bit in 0..good.len * 8 {
            let mut bad = good;
            bad.bytes[bit / 8] ^= 1 << (bit % 8);
            let mut d = Decoder::new();
            assert_eq!(decode(&mut d, bad.bytes()), None, "bit {bit}");
            // A damaged length may swallow one following message, not two.
            let mut got = None;
            for _ in 0..3 {
                got = got.or(decode(&mut d, good.bytes()));
            }
            assert_eq!(got, Some(status()), "bit {bit}");
        }
    }

    #[test]
    fn sequence_numbers_wrap() {
        assert!(newer(0, 65535) && newer(10, 9) && !newer(9, 10) && !newer(5, 5));
    }
}
