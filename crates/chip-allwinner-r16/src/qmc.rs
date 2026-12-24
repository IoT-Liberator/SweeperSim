// SPDX-License-Identifier: MIT OR Apache-2.0
//! QMCX983-family, I²C target. Times are R16 counter ticks (24 MHz).
//!
//! References: QST QMC6983 Advanced Information, pp. 4, 12–13, 16–18
//! (https://datasheet4u.com/pdf-down/Q/M/C/QMC6983-QST.pdf), QST QMC7983
//! comparison, pp. 2, 4 (https://assets.ebee.com/datasheet/1912111437_QST-QMC7983_C310612.pdf).
//! The latter also gives 0.04 µT/count at ±8 G. The exact silicon revision
//! is unknown. We use the former's family characteristics as estimates.
//! The indirect OTP layout and one-shot completion follow the host interface.

use sweepersim_worker_link::circuit::Circuit;

const TICKS_PER_SEC: u64 = 24_000_000;
const READY: u8 = 1;
const OVERFLOW: u8 = 2;
const SKIPPED: u8 = 4;
const STATUS: usize = 6;
const CONTROL: usize = 9;
const CONTROL2: usize = 10;
const OTP_SELECTOR: usize = 0x2e;

/// Per-unit characteristics supplied by the robot description. The gains
/// follow CONTROL's four range codes. Noise is in sensor axes, at every range.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Characteristics {
    pub noise_rms_ut: [f64; 3],
    pub offset_limit_ut: f64,
    pub counts_per_ut: [f64; 4],
    pub self_test_ut: [f64; 3],
    pub trim_step: f64,
    pub self_test_us: u32,
    pub min_mv: u32,
}

/// A compass as a circuit of the board: `name qmc TWIn 0xNN`, the supply that
/// powers it, its seed and factory trim, and its characteristics.
#[derive(Clone, Debug, PartialEq)]
pub struct Compass {
    pub bus: u8,
    pub address: u8,
    /// The regulator output that powers it, 1 to 4 for `DLDO1` to `DLDO4`.
    pub supply: u8,
    pub seed: u64,
    pub trim: [i8; 3],
    pub part: Characteristics,
}

/// The number that follows `prefix`, if it is one of `range`.
fn numbered(word: &str, prefix: &str, range: std::ops::Range<u8>) -> Option<u8> {
    word.strip_prefix(prefix)?.parse().ok().filter(|n| range.contains(n))
}

impl Compass {
    pub fn read(c: &Circuit) -> Result<Self, String> {
        let bad = |what: &str| format!("{}: {what}", c.name);
        if c.part != "qmc" {
            return Err(bad(&format!("there is no part called {} on the R16's buses", c.part)));
        }
        let bus = numbered(c.place(0)?, "TWI", 0..crate::BUSES).ok_or_else(|| bad("expected a bus, TWI0 to TWI2"))?;
        let address = c.place(1)?.strip_prefix("0x").and_then(|hex| u8::from_str_radix(hex, 16).ok());
        let address = address.filter(|a| (1..128).contains(a)).ok_or_else(|| bad("expected an address, 0x01 to 0x7f"))?;
        let supply = numbered(c.option("supply")?, "DLDO", 1..5).ok_or_else(|| bad("expected a supply, DLDO1 to DLDO4"))?;
        Ok(Self {
            bus,
            address,
            supply,
            seed: c.number("seed")?,
            trim: c.numbers("trim")?,
            part: Characteristics {
                noise_rms_ut: c.numbers("noise_ut")?,
                offset_limit_ut: c.number("offset_ut")?,
                counts_per_ut: c.numbers("counts_per_ut")?,
                self_test_ut: c.numbers("self_test_ut")?,
                trim_step: c.number("trim_step")?,
                self_test_us: c.number("self_test_us")?,
                min_mv: c.number("min_mv")?,
            },
        })
    }
}

pub struct Qmc {
    characteristics: Characteristics,
    seed: u64,
    trim: [i8; 3],
    bias_ut: [f64; 3],
    field_ut: [f64; 3],
    powered: bool,
    registers: [u8; 0x30],
    pointer: u8,
    expect_pointer: bool,
    locked: bool,
    next_sample: Option<u64>,
    output_mode: u8,
    trace: ReadTrace,
}

/// Passive TWI observer. Only bytes consumed by a guest DATA read count.
/// A pointer change, STOP, incomplete burst or power cycle discards the prefix.
#[derive(Default)]
struct ReadTrace {
    pending: Option<u8>,
    next: usize,
    meta: u8,
    xyz: [u8; 6],
}

impl Qmc {
    /// Each part has its own seed and immutable factory cross-axis trim.
    /// The board supplies its mounting by resolving the field in sensor axes.
    pub fn new(seed: u64, trim: [i8; 3], characteristics: Characteristics) -> Self {
        Self {
            characteristics,
            seed,
            trim,
            bias_ut: std::array::from_fn(|i| {
                characteristics.offset_limit_ut * (2.0 * uniform(seed, 2, 0, i, 0) - 1.0)
            }),
            field_ut: [0.0; 3],
            powered: false,
            registers: [0; 0x30],
            pointer: 0,
            expect_pointer: true,
            locked: false,
            next_sample: None,
            output_mode: 0,
            trace: ReadTrace::default(),
        }
    }

    pub fn min_mv(&self) -> u32 {
        self.characteristics.min_mv
    }

    pub fn power(&mut self, enabled: bool) {
        if self.powered != enabled {
            self.powered = enabled;
            self.reset();
        }
    }

    fn reset(&mut self) {
        self.registers.fill(0);
        self.pointer = 0;
        self.expect_pointer = true;
        self.locked = false;
        self.next_sample = None;
        self.output_mode = 0;
        self.trace = ReadTrace::default();
    }

    /// The preceding field is held until the new virtual instant. A conversion
    /// exactly at this instant sees the new field. Polling does not draw noise.
    pub fn set_field(&mut self, now: u64, sensor_ut: [f64; 3]) {
        if self.next_sample.is_some_and(|t| t < now) {
            self.advance(now - 1);
        }
        self.field_ut = sensor_ut;
        self.advance(now);
    }

    /// A repeated START for reading keeps the pointer written just before it.
    pub fn start(&mut self, read: bool) {
        self.trace = ReadTrace::default();
        self.expect_pointer = !read;
    }

    pub fn stop(&mut self) {
        self.trace = ReadTrace::default();
        self.expect_pointer = true;
    }

    pub fn write(&mut self, byte: u8, now: u64) {
        if !self.powered {
            return;
        }
        if self.expect_pointer {
            self.pointer = byte;
            self.expect_pointer = false;
            return;
        }
        self.advance(now);
        let reg = usize::from(self.pointer);
        self.pointer = self.pointer.wrapping_add(1);
        match reg {
            CONTROL => {
                self.registers[CONTROL] = byte;
                self.registers[STATUS] = 0;
                self.locked = false;
                self.next_sample = match byte & 3 {
                    1 => now.checked_add(self.period()),
                    2 => now.checked_add(
                        u64::from(self.characteristics.self_test_us) * (TICKS_PER_SEC / 1_000_000),
                    ),
                    _ => None,
                };
            }
            CONTROL2 if byte & 0x80 != 0 => self.reset(),
            CONTROL2 => self.registers[reg] = byte & 0x41,
            // Set/reset period and analogue tuning registers are retained.
            // There is no separate model of the analogue front-end or INT pin.
            0x0b | 0x1b | 0x20 | 0x21 | 0x29 | OTP_SELECTOR => self.registers[reg] = byte,
            _ => {}
        }
    }

    pub fn read(&mut self, now: u64) -> u8 {
        if !self.powered {
            return 0xff;
        }
        self.advance(now);
        let reg = usize::from(self.pointer);
        self.pointer = if reg == STATUS && self.registers[CONTROL2] & 0x40 != 0 {
            0
        } else {
            self.pointer.wrapping_add(1)
        };
        let value = match reg {
            0x0d => 0x32,
            0x2f => self.otp(),
            _ => self.registers.get(reg).copied().unwrap_or(0),
        };
        if reg == 0 {
            // Snapshot status before the first byte clears READY/SKIPPED.
            self.trace.next = 0;
            self.trace.meta = self.registers[STATUS] | self.output_mode;
        }
        self.trace.pending = (reg < STATUS && reg == self.trace.next).then_some(value);
        if reg < STATUS {
            // Lock a ready conversion through Z MSB. A dummy read before
            // the first conversion has no new sample to lock.
            self.locked = reg != 5 && (self.locked || self.registers[STATUS] & READY != 0);
            self.registers[STATUS] &= !(READY | SKIPPED);
        } else if reg == STATUS {
            self.registers[STATUS] &= !SKIPPED;
        }
        value
    }

    pub(crate) fn observed_byte(&mut self, value: u8) -> Option<(u8, [u8; 6])> {
        let trace = &mut self.trace;
        if trace.pending.take()? != value {
            return None;
        }
        trace.xyz[trace.next] = value;
        trace.next += 1;
        (trace.next == 6).then_some((trace.meta, trace.xyz))
    }

    fn otp(&self) -> u8 {
        // This revision has two signed, six-bit trim coefficients. The
        // third component of the logged tuple spans two OTP locations.
        let [_, xz, yz] = self.trim;
        match self.registers[OTP_SELECTOR] {
            0x01 => 0,
            0x0a => xz as u8 & 0x3f,
            0x0d => (yz as u8 & 0x3c) << 2,
            0x0f => (yz as u8 & 3) << 6 | (3 << 2),
            _ => 0,
        }
    }

    fn period(&self) -> u64 {
        let rate = [10, 50, 100, 200][usize::from((self.registers[CONTROL] >> 2) & 3)];
        TICKS_PER_SEC / rate
    }

    /// There is one output latch, no FIFO. Jump directly to the last
    /// completed sample even when the CPU spent a long interval asleep.
    fn advance(&mut self, now: u64) {
        let Some(first) = self.next_sample else {
            return;
        };
        if first > now {
            return;
        }
        let self_test = self.registers[CONTROL] & 3 == 2;
        let tick = if self_test {
            self.registers[CONTROL] &= !3;
            self.next_sample = None;
            first
        } else {
            let period = self.period();
            let latest = now - (now - first) % period;
            self.next_sample = latest.checked_add(period);
            latest
        };
        if self.locked {
            self.registers[STATUS] |= SKIPPED;
            return;
        }
        let skipped = first != tick || self.registers[STATUS] & READY != 0;
        let mut status = READY | if skipped { SKIPPED } else { 0 };
        let sample = self.convert(tick, self_test);
        // The output latch outlives CONTROL changes, in particular the
        // automatic return to standby at the end of self-test.
        self.output_mode = ((self.registers[CONTROL] & 0x30) >> 1)
            | if self_test { 2 << 5 } else { 1 << 5 };
        for (i, counts) in sample.into_iter().enumerate() {
            if counts < i16::MIN as f64 || counts > i16::MAX as f64 {
                status |= OVERFLOW;
            }
            // Rust's float -> i16 cast saturates at the ADC endpoints.
            self.registers[2 * i..2 * i + 2].copy_from_slice(&(counts as i16).to_le_bytes());
        }
        self.registers[STATUS] = status;
    }

    fn convert(&self, tick: u64, self_test: bool) -> [f64; 3] {
        let range = usize::from((self.registers[CONTROL] >> 4) & 3);
        let c = self.characteristics;
        // The internal excitation is isolated from the ambient field.
        let field = if self_test {
            c.self_test_ut
        } else {
            self.field_ut
        };
        let mut raw: [f64; 3] = std::array::from_fn(|i| {
            let u = uniform(self.seed, 0, tick, i, 0);
            let v = uniform(self.seed, 0, tick, i, 1);
            let noise = (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos();
            ((field[i] + self.bias_ut[i] + c.noise_rms_ut[i] * noise) * c.counts_per_ut[range])
                .round()
        });
        // Signed OTP coefficients describe X/Y leakage into raw Z.
        raw[2] += ((raw[0] * f64::from(self.trim[1]) + raw[1] * f64::from(self.trim[2]))
            * c.trim_step)
            .round();
        raw
    }
}

// Same counter-indexed SplitMix64 and Box-Muller construction as the
// engine IMU, local to the dependency-free SoC crate.
fn uniform(seed: u64, stream: u64, tick: u64, axis: usize, draw: u64) -> f64 {
    fn mix(mut x: u64) -> u64 {
        x = x.wrapping_add(0x9e37_79b9_7f4a_7c15);
        x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        x ^ (x >> 31)
    }
    let mut z = mix(seed);
    for part in [stream, tick, (axis as u64) << 1 | draw] {
        z = mix(z ^ part);
    }
    ((z >> 11) as f64 + 0.5) / (1u64 << 53) as f64
}

#[cfg(test)]
pub(crate) const TEST_PART: Characteristics = Characteristics {
    noise_rms_ut: [0.2, 0.2, 2.0],
    offset_limit_ut: 1.0,
    counts_per_ut: [100.0, 25.0, 16.66, 10.0],
    self_test_ut: [104.0, 104.0, -260.0],
    trim_step: 0.02,
    self_test_us: 3000,
    min_mv: 2400,
};

#[cfg(test)]
mod tests {
    use super::*;

    const PERIOD: u64 = TICKS_PER_SEC / 200;
    const MEASURE: u8 = 0xdd; // 64× oversampling, ±8 G, 200 Hz, continuous

    fn part(seed: u64, trim: [i8; 3]) -> Qmc {
        let mut chip = Qmc::new(seed, trim, TEST_PART);
        chip.power(true);
        chip
    }

    fn put(chip: &mut Qmc, now: u64, addr: u8, value: u8) {
        chip.start(false);
        chip.write(addr, now);
        chip.write(value, now);
        chip.stop();
    }

    fn select(chip: &mut Qmc, now: u64, addr: u8) {
        chip.start(false);
        chip.write(addr, now);
        chip.start(true);
    }

    fn get(chip: &mut Qmc, now: u64, addr: u8) -> u8 {
        select(chip, now, addr);
        let value = chip.read(now);
        chip.stop();
        value
    }

    fn sample(chip: &mut Qmc, now: u64) -> [i16; 3] {
        select(chip, now, 0);
        let xyz = std::array::from_fn(|_| i16::from_le_bytes([chip.read(now), chip.read(now)]));
        chip.stop();
        xyz
    }

    fn otp(chip: &mut Qmc, loc: u8) -> u8 {
        put(chip, 0, 0x2e, loc);
        get(chip, 0, 0x2f)
    }

    #[test]
    fn a_compass_is_read_from_its_circuit() {
        let line = "compass qmc TWI2 0x2d supply=DLDO4 seed=18446744073709551615 trim=0,-3,15 \
                    noise_ut=0.30000000000000004,-0,2 offset_ut=1 counts_per_ut=100,25,16.66,10 \
                    self_test_ut=104,104,-260 trim_step=0.02 self_test_us=3000 min_mv=2400";
        let read = Compass::read(&line.parse().unwrap()).unwrap();
        let part = Characteristics { noise_rms_ut: [0.1 + 0.2, -0.0, 2.0], ..TEST_PART };
        assert_eq!(read, Compass { bus: 2, address: 0x2d, supply: 4, seed: u64::MAX, trim: [0, -3, 15], part });
        assert_eq!(read.part.noise_rms_ut.map(f64::to_bits), part.noise_rms_ut.map(f64::to_bits));
        for bad in ["x imu TWI1 0x2c", "x qmc I2C1 0x2c", "x qmc TWI3 0x2c", "x qmc TWI1 0x00", "x qmc TWI1 0x2c"] {
            assert!(Compass::read(&bad.parse().unwrap()).is_err(), "{bad}");
        }
    }

    #[test]
    fn qmc_trace_preserves_output_mode_even_after_standby_and_overflow() {
        let mut tracing = part(37, [0; 3]);
        let mut plain = part(37, [0; 3]);
        for (t, mode, expected) in [(0, 0xde, 0x49), (PERIOD, MEASURE, 0x2b)] {
            for q in [&mut tracing, &mut plain] {
                q.set_field(t, [5000.; 3]);
                put(q, t, 9, mode);
                select(q, t + PERIOD, 0);
            }
            let reference = sample(&mut plain, t + PERIOD);
            for i in 0..6 {
                let wire = tracing.read(t + PERIOD);
                let result = tracing.observed_byte(wire);
                if i == 5 {
                    let (meta, data) = result.unwrap();
                    assert_eq!(meta, expected);
                    assert_eq!(data.as_slice(), reference.map(i16::to_le_bytes).concat());
                } else {
                    assert_eq!(result, None);
                }
            }
            tracing.stop();
            assert_eq!(tracing.registers, plain.registers);
            assert_eq!(tracing.locked, plain.locked);
            assert_eq!(tracing.next_sample, plain.next_sample);
        }
    }

    #[test]
    fn variant_and_signed_factory_trim_survive_reset() {
        for xz in -32..=31 {
            let yz = -1 - xz;
            let mut q = part(37, [0, xz, yz]);
            put(&mut q, 0, 0x0d, 0); // ID is read-only
            for _ in 0..2 {
                assert_eq!(get(&mut q, 0, 0x0d), 0x32);
                assert_eq!(otp(&mut q, 1) & 4, 0);
                let revision = otp(&mut q, 0x0f);
                assert_eq!(revision >> 2 & 15, 3);
                let sign_extend = |n: u8| (n << 2) as i8 >> 2;
                assert_eq!(sign_extend(otp(&mut q, 0x0a)), xz);
                assert_eq!(
                    sign_extend((otp(&mut q, 0x0d) >> 4) << 2 | revision >> 6),
                    yz
                );
                put(&mut q, 0, 9, MEASURE);
                put(&mut q, 0, 0x0a, 0x80);
                assert_eq!(get(&mut q, 0, 9), 0);
            }
            assert_eq!(get(&mut q, PERIOD, 6), 0);
        }
    }

    #[test]
    fn fifty_self_tests_return_to_standby_then_measure_ambient() {
        let mut q = part(21, [0, -4, 2]);
        q.set_field(0, [20.0, -10.0, -40.0]);
        for i in 0..50 {
            let start = i * 4 * PERIOD;
            let done = start + 72_000;
            put(&mut q, start, 9, 0xde);
            assert_eq!(get(&mut q, done - 1, 9), 0xde);
            assert_eq!(get(&mut q, done - 1, 6), 0);
            assert_eq!(get(&mut q, done, 9), 0xdc);
            assert_eq!(get(&mut q, done, 6), READY);
            let [x, y, z] = sample(&mut q, done);
            assert!(x > 1000 && y > 1000 && z < -5000);
            put(&mut q, done, 9, 0);
            put(&mut q, done, 9, MEASURE);
            let _dummy = get(&mut q, done + PERIOD / 10, 0);
            assert_eq!(get(&mut q, done + PERIOD - 1, 6), 0);
            assert_eq!(get(&mut q, done + PERIOD, 6), READY);
            let [x, y, z] = sample(&mut q, done + PERIOD);
            assert!((450..550).contains(&x) && (-300..-200).contains(&y) && z < -750);
        }
    }

    #[test]
    fn custom_characteristics_set_gain_offset_noise_trim_and_self_test() {
        let custom = Characteristics {
            noise_rms_ut: [0.4, 0.6, 8.0],
            offset_limit_ut: 2.5,
            counts_per_ut: [10., 50., 70., 90.],
            self_test_ut: [15., 30., -75.],
            trim_step: 0.1,
            self_test_us: 1750,
            ..TEST_PART
        };
        let mut q = Qmc::new(73, [0, 1, 0], custom);
        let reference = part(73, [0; 3]);
        assert_eq!(q.bias_ut, reference.bias_ut.map(|v| v * 2.5));
        q.power(true);
        q.set_field(0, [500.; 3]);
        put(&mut q, 5, 9, 0xde);
        let ready = 5 + 42_000;
        assert_eq!(get(&mut q, ready - 1, 6), 0);
        assert_eq!(get(&mut q, ready, 6), READY);
        let [x, y, z] = sample(&mut q, ready);
        // Same seed and tick give identical standard-normal draws. Derive
        // expectations from a sibling with known gain and no cross coupling.
        let mut sibling = reference;
        sibling.bias_ut = [0.; 3];
        let noise = sibling.convert(ready, false);
        let expected = [0, 1, 2].map(|i| {
            let ratio = [2., 3., 4.][i];
            ((custom.self_test_ut[i] + q.bias_ut[i] + noise[i] * ratio / 100.) * 50.).round() as i16
        });
        assert!((x - expected[0]).abs() <= 1);
        assert!((y - expected[1]).abs() <= 1);
        assert!((z - expected[2] - (f64::from(x) * 0.1).round() as i16).abs() <= 1);
    }

    #[test]
    fn programmed_rates_and_power_cycle() {
        for (code, hz) in [10, 50, 100, 200].into_iter().enumerate() {
            let mut q = part(1, [0; 3]);
            let deadline = TICKS_PER_SEC / hz;
            put(&mut q, 0, 9, 1 | (code as u8) << 2);
            assert_eq!(get(&mut q, deadline - 1, 6), 0);
            assert_eq!(get(&mut q, deadline, 6), READY);
            assert_eq!(get(&mut q, 2 * deadline, 6), READY | SKIPPED);
            sample(&mut q, 2 * deadline);
            assert_eq!(get(&mut q, 3 * deadline - 1, 6), 0);
            q.power(false);
            assert_eq!(get(&mut q, 3 * deadline, 0x0d), 0xff);
            q.power(true);
            assert_eq!(get(&mut q, 4 * deadline, 9), 0);
            assert_eq!(get(&mut q, 4 * deadline, 6), 0);
            assert_eq!(sample(&mut q, 4 * deadline), [0; 3]);
        }
    }

    #[test]
    fn locked_xyz_cannot_tear_across_changes_and_saturation_recovers() {
        let mut q = part(82, [0; 3]);
        put(&mut q, 0, 9, MEASURE);
        q.set_field(0, [-24.0, 15.0, -30.0]);
        select(&mut q, PERIOD, 0);
        let lo = q.read(PERIOD);
        q.set_field(PERIOD + 1, [3000.0, -3000.0, 0.0]);
        assert_eq!(get(&mut q, 2 * PERIOD, 6), SKIPPED);
        select(&mut q, 2 * PERIOD, 1);
        let x = i16::from_le_bytes([lo, q.read(2 * PERIOD)]);
        let y = i16::from_le_bytes([q.read(2 * PERIOD), q.read(2 * PERIOD)]);
        assert!((-650..-550).contains(&x) && (325..425).contains(&y));
        assert_eq!(get(&mut q, 2 * PERIOD, 6), 0);
        get(&mut q, 2 * PERIOD, 5);
        assert_eq!(get(&mut q, 3 * PERIOD, 6), READY | OVERFLOW);
        let [x, y, _] = sample(&mut q, 3 * PERIOD);
        assert_eq!([x, y], [i16::MAX, i16::MIN]);
        q.set_field(4 * PERIOD, [1.0; 3]);
        assert_eq!(get(&mut q, 4 * PERIOD, 6), READY);
    }

    #[test]
    fn noise_tracks_conversion_tick_not_poll_count_or_quantum_size() {
        let mut a = part(42, [0; 3]);
        let mut b = part(42, [0; 3]);
        let mut c = part(43, [0; 3]);
        for q in [&mut a, &mut b, &mut c] {
            put(q, 0, 9, MEASURE);
        }
        let mut sums = [0.0; 3];
        let mut squares = [0.0; 3];
        const N: u64 = 4096;
        for i in 1..=N {
            let now = PERIOD * 4 * i;
            for step in (0..4).rev() {
                a.set_field(now - step * PERIOD, [0.0; 3]);
                get(&mut a, now - step * PERIOD, 6);
            }
            let val = sample(&mut a, now);
            assert_eq!(val, sample(&mut b, now));
            if i == 1 {
                assert_ne!(val, sample(&mut c, now));
            }
            for j in 0..3 {
                let ut = f64::from(val[j]) / 25.0;
                sums[j] += ut;
                squares[j] += ut * ut;
            }
        }
        for j in 0..3 {
            let mean = sums[j] / N as f64;
            let sigma = (squares[j] / N as f64 - mean * mean).sqrt();
            assert!((mean - a.bias_ut[j]).abs() < 0.1);
            assert!((sigma / [0.2, 0.2, 2.0][j] - 1.0).abs() < 0.06);
        }
    }

    #[test]
    fn changing_field_only_affects_future_conversions_at_the_selected_gain() {
        for (code, gain) in [100.0, 25.0, 16.66, 10.0].into_iter().enumerate() {
            let mut moving = part(8, [0; 3]);
            let mut still = part(8, [0; 3]);
            for q in [&mut moving, &mut still] {
                q.set_field(0, [25.0, 0.0, -40.0]);
                put(q, 0, 9, 0x0d | (code as u8) << 4);
            }
            // Update after an idle jump past the first conversion.
            moving.set_field(PERIOD + 1, [0.0, -25.0, -40.0]);
            assert_eq!(
                sample(&mut moving, PERIOD + 1),
                sample(&mut still, PERIOD + 1)
            );
            let a = sample(&mut moving, 2 * PERIOD);
            let b = sample(&mut still, 2 * PERIOD);
            // Equal seeds let subtraction cancel the unobserved offset/noise.
            for i in [0, 1] {
                assert!((f64::from(b[i] - a[i]) - 25.0 * gain).abs() <= 1.0);
            }
            assert_eq!(a[2], b[2]);
        }
    }

    #[test]
    fn trim_adds_the_corresponding_raw_z_cross_axis_term() {
        let mut flat = part(3, [0; 3]);
        let mut skew = part(3, [0, -4, 9]);
        for q in [&mut flat, &mut skew] {
            q.set_field(0, [-18.0, 20.0, -43.0]);
            put(q, 0, 9, MEASURE);
        }
        let [x, y, z] = sample(&mut flat, PERIOD);
        let [x2, y2, z2] = sample(&mut skew, PERIOD);
        assert_eq!([x, y], [x2, y2]);
        assert!((z2 - z - ((-4 * x + 9 * y) / 50)).abs() <= 1);
    }
}
