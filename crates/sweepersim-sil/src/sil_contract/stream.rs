// SPDX-License-Identifier: Apache-2.0
//! Fixed little-endian wire representation. The word at sensor offset 140
//! belongs to this protocol. The C structure's padding is never transmitted.
use super::{Actuation, Sensors, ABI};

pub const COMMAND_BYTES: usize = 48;
pub const SENSOR_BYTES: usize = 400;
pub const FRAME_BYTES: usize = SENSOR_BYTES + COMMAND_BYTES;

struct Reader<'a>(&'a [u8]);
impl Reader<'_> {
    fn take<const N: usize>(&mut self) -> [u8; N] {
        let (word, rest) = self.0.split_at(N);
        self.0 = rest;
        word.try_into().unwrap()
    }
    fn u32(&mut self) -> u32 {
        u32::from_le_bytes(self.take())
    }
    fn u64(&mut self) -> u64 {
        u64::from_le_bytes(self.take())
    }
    fn doubles<const N: usize>(&mut self) -> [f64; N] {
        core::array::from_fn(|_| f64::from_le_bytes(self.take()))
    }
    fn signed(&mut self) -> [i16; 3] {
        core::array::from_fn(|_| i16::from_le_bytes(self.take()))
    }
    fn command(&mut self) -> Actuation {
        let (abi, size, flags, reserved) = (self.u32(), self.u32(), self.u32(), self.u32());
        let duty = self.doubles();
        let [linear, angular] = self.doubles();
        Actuation {
            abi,
            size,
            flags,
            reserved,
            duty,
            linear,
            angular,
        }
    }
}
/// Decode one complete input. No framing based on an untrusted size word.
pub fn decode(frame: &[u8; FRAME_BYTES]) -> Option<(Sensors, Actuation)> {
    let mut r = Reader(frame);
    let mut s = Sensors {
        abi: r.u32(),
        size: r.u32(),
        tick: r.u64(),
        dt: r.doubles::<1>()[0],
        pulses: [r.u64(), r.u64()],
        wheels: r.doubles(),
        accel: r.doubles(),
        gyro: r.doubles(),
        raw_gyro: r.signed(),
        raw_accel: r.signed(),
        bumper: r.u32(),
        cliff: r.u32(),
        keys: r.u32(),
        lds_bumper: r.u32(),
        ray_count: r.u32(),
        reserved: r.u32(),
        ..Default::default()
    };
    if s.abi != ABI || s.size != SENSOR_BYTES as u32 || s.ray_count > 8 || r.u32() != 0 {
        return None;
    }
    for ray in &mut s.rays {
        ray.tick = r.u64();
        ray.bin = r.u32();
        ray.reserved = r.u32();
        [ray.metres, ray.angle] = r.doubles();
    }
    let request = r.command();
    request.valid().then_some((s, request))
}
pub fn encode(a: &Actuation) -> [u8; COMMAND_BYTES] {
    let mut out = [0u8; COMMAND_BYTES];
    for (dst, n) in out[..16]
        .chunks_exact_mut(4)
        .zip([ABI, COMMAND_BYTES as u32, a.flags, 0])
    {
        dst.copy_from_slice(&n.to_le_bytes());
    }
    for (dst, n) in out[16..]
        .chunks_exact_mut(8)
        .zip([a.duty[0], a.duty[1], a.linear, a.angular])
    {
        dst.copy_from_slice(&n.to_le_bytes());
    }
    out
}
pub fn decode_command(bytes: &[u8; COMMAND_BYTES]) -> Option<Actuation> {
    let a = Reader(bytes).command();
    a.valid().then_some(a)
}

/// 400 bytes of measurements followed by the 48-byte input request.
/// Emit each field explicitly, including a zero extension word at offset 140.
pub fn encode_frame(s: &Sensors, request: &Actuation) -> [u8; FRAME_BYTES] {
    let mut bytes = [0u8; FRAME_BYTES];
    let mut dst = &mut bytes[..];
    macro_rules! put {
        ($v:expr) => {{
            let word = ($v).to_le_bytes();
            dst[..word.len()].copy_from_slice(&word);
            dst = &mut dst[word.len()..];
        }};
    }
    put!(ABI);
    put!(SENSOR_BYTES as u32);
    put!(s.tick);
    put!(s.dt);
    for n in s.pulses {
        put!(n)
    }
    for n in s.wheels.into_iter().chain(s.accel).chain(s.gyro) {
        put!(n)
    }
    for n in s.raw_gyro.into_iter().chain(s.raw_accel) {
        put!(n)
    }
    for n in [s.bumper, s.cliff, s.keys, s.lds_bumper, s.ray_count, 0, 0] {
        put!(n)
    }
    for ray in s.rays {
        put!(ray.tick);
        put!(ray.bin);
        put!(0u32);
        put!(ray.metres);
        put!(ray.angle);
    }
    dst.copy_from_slice(&encode(request));
    bytes
}
