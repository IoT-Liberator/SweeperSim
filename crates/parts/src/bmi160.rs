// SPDX-License-Identifier: MIT
//! Bosch BMI160, a six axis IMU on SPI, as far as the S50's firmware uses it:
//! its registers, power modes, sample clock and data-ready line. The motion is
//! the caller's to give; no fusion or calibration is inferred.
//!
//! Each sample goes through the low-pass filter that ACC_CONF and GYR_CONF
//! set, with the -3 dB points of BST-BMI160-DS000-09 (§2.4). The sheet does
//! not give the filter's order: it is taken to be the first. The motion
//! counts as standing from one sample to the next, so at the S50's setting a
//! sample is late by about 1 ms ([`Bmi160::latency`]), less than the 4 ms of
//! an analog filter with the same -3 dB point. The accelerometer's low power
//! mode averages instead and passes unfiltered.
//!
//! Times are in ticks of the clock named to [`Bmi160::new`]. Two count: the
//! board's, which paces the samples, and the one since the part was powered,
//! which times its commands (`since`). A board that reboots its chip powers
//! the part anew.
//!
//! Taken from CortexSim's F103 model.

use std::f64::consts::TAU;

const GRAVITY: f64 = 9.806_65;
/// What a count of the accelerometer stands for at ±2 g, m/s^2.
pub const ACCEL_PER_COUNT: f64 = GRAVITY / 16_384.0;
/// What a count of the gyroscope stands for at ±2000 deg/s, rad/s. With a
/// stationary start the S50 firmware reports 1.0914927721 rad/s for 1024 raw
/// counts; that observed gain is used, leaving bias estimation and
/// orientation fusion to the firmware.
pub const GYRO_PER_COUNT: f64 = 0.001_065_910_91;

/// One sample in the converter's counts, gyroscope first. `accel` is specific
/// force, with +g along Z at rest, in m/s^2; `gyro` is in rad/s.
pub fn counts(accel: [f64; 3], gyro: [f64; 3]) -> ([i16; 3], [i16; 3]) {
    // Float to integer casts saturate at the signed register limits.
    (
        gyro.map(|value| (value / GYRO_PER_COUNT).round() as i16),
        accel.map(|value| (value / ACCEL_PER_COUNT).round() as i16),
    )
}

const GYR: u8 = 0x40;
const ACC: u8 = 0x80;
const STATUS: usize = 0x1b;
const INT_STATUS: usize = 0x1d;
const DRDY: u8 = 0x10;
/// -3 dB points in Hz in normal mode, by the output data rate's code: the
/// gyroscope's from 25 Hz (code 6) on, the accelerometer's from 12.5 Hz (5).
/// OSR2 halves them and OSR4 quarters them.
const GYR_HZ: [f64; 8] = [10.7, 20.8, 39.9, 74.6, 136.6, 254.6, 523.9, 890.0];
const ACC_HZ: [f64; 8] = [5.06, 10.12, 20.25, 40.5, 80.0, 162.0, 324.0, 684.0];

/// GYR first, ACC second. A zero period is a suspended or invalid ODR.
/// The S50 supplies both sensor channels on the same board time grid.
#[derive(Clone, Copy, Default)]
struct Stream {
    periods: [u64; 2],
    starting: bool,
    period: Option<u64>,
    /// The level of the interrupt output when it is active, if enabled.
    irq_high: Option<bool>,
    asserted: bool,
    nominal_ranges: bool,
}

impl Stream {
    fn due(self, n: u64) -> u8 {
        if self.starting {
            return 0;
        }
        let Some(fastest) = self.period else {
            return 0;
        };
        let mut due = 0;
        for (i, p) in self.periods.into_iter().enumerate() {
            if p != 0 && n % (p / fastest) == 0 {
                due |= [GYR, ACC][i];
            }
        }
        due
    }
}

pub struct Bmi160 {
    hz: u64,
    selected: bool,
    command: Option<u8>,
    regs: [u8; 128],
    miso: u8,
    /// Single register reads in 0x0c..=0x17, not samples.
    data_bytes: u64,
    epoch: u64,
    modes: [u8; 2],
    ready_at: [u64; 2],
    sample_id: [u64; 2],
    shadow_id: [u64; 2],
    shadow: [u8; 15],
    /// Specific force and angular rate that the part feels.
    motion: ([f64; 3], [f64; 3]),
    /// What each filter last gave, gyroscope first.
    held: [Option<[f64; 3]>; 2],
    /// How much too fast the part's own clock runs, as a share.
    clock_error: f64,
    next: Option<u64>,
    /// The level it holds its interrupt line at.
    line: bool,
    samples: u64,
    latched: Option<([i16; 3], [i16; 3])>,
}

impl Bmi160 {
    /// Powered now, and suspended.
    pub fn new(ticks_per_second: u64) -> Self {
        let mut part = Self {
            hz: ticks_per_second,
            selected: false,
            command: None,
            regs: [0; 128],
            miso: 0,
            data_bytes: 0,
            epoch: 0,
            modes: [0; 2],
            ready_at: [0; 2],
            sample_id: [0; 2],
            shadow_id: [0; 2],
            shadow: [0; 15],
            motion: ([0.0, 0.0, GRAVITY], [0.0; 3]),
            held: [None; 2],
            clock_error: 0.0,
            next: None,
            line: false,
            samples: 0,
            latched: None,
        };
        part.reset(0);
        part
    }

    /// Power the part anew: its registers and clock start over.
    pub fn power_up(&mut self, since: u64) {
        // What the part feels and how its oscillator was made stay.
        let (motion, clock_error) = (self.motion, self.clock_error);
        *self = Self::new(self.hz);
        (self.motion, self.clock_error) = (motion, clock_error);
        self.reset(since);
    }

    /// The chip select line.
    pub fn select(&mut self, selected: bool) {
        self.selected = selected;
        if !selected {
            self.command = None;
        }
    }

    pub fn selected(&self) -> bool {
        self.selected
    }

    /// Clock a byte in; [`Bmi160::miso`] is the byte clocked out with it.
    pub fn write(&mut self, byte: u8, since: u64) {
        self.miso = self.shift(byte, since);
    }

    pub fn miso(&self) -> u8 {
        self.miso
    }

    /// Data registers read one by one since the part was powered.
    pub fn data_bytes(&self) -> u64 {
        self.data_bytes
    }

    /// Specific force in m/s^2 (+g upward at rest) and angular rate in rad/s,
    /// from now on. A sample that is due takes it in [`Bmi160::advance`].
    pub fn set_accel(&mut self, accel: [f64; 3]) {
        self.motion.0 = accel;
    }

    pub fn set_gyro(&mut self, gyro: [f64; 3]) {
        self.motion.1 = gyro;
    }

    /// The share by which the part's own clock runs fast against the
    /// board's: its samples and its sensor time come that much sooner. The
    /// data sheet allows 0.01 either way.
    pub fn set_clock_error(&mut self, share: f64) {
        self.clock_error = share;
    }

    /// The -3 dB point in Hz and the output data rate of sensor `i`,
    /// gyroscope first; none where it does not filter.
    fn filter(&self, i: usize) -> Option<(f64, f64)> {
        let conf = self.regs[[0x42, 0x40][i]];
        let (code, mode) = (usize::from(conf & 15), conf >> 4);
        // ACC_CONF's top bit is the low power mode, which has no filter.
        let (table, first) = [(&GYR_HZ, 6), (&ACC_HZ, 5)][i];
        let share = match mode {
            0 => 0.25,
            1 => 0.5,
            2 => 1.0,
            _ => return None,
        };
        let hz = table.get(code.checked_sub(first)?)?;
        Some((hz * share, 100.0 * 2_f64.powi(code as i32 - 8)))
    }

    /// How late the filters make the samples at the present setting: their
    /// group delay in seconds, gyroscope then accelerometer.
    pub fn latency(&self) -> [f64; 2] {
        [0, 1].map(|i| {
            self.filter(i).map_or(0.0, |(hz, rate)| {
                let left = (-TAU * hz / rate).exp();
                left / (1.0 - left) / rate
            })
        })
    }

    /// The motion as the filters give it to the sample whose channels are
    /// `due`: specific force and angular rate.
    fn low_pass(&mut self, due: u8, periods: [u64; 2]) -> ([f64; 3], [f64; 3]) {
        let mut out = [self.motion.1, self.motion.0];
        for (i, value) in out.iter_mut().enumerate() {
            if periods[i] == 0 {
                self.held[i] = None;
            }
            if due & [GYR, ACC][i] == 0 {
                continue;
            }
            if let (Some(held), Some((hz, rate))) = (self.held[i], self.filter(i)) {
                let left = (-TAU * hz / rate).exp();
                *value = std::array::from_fn(|k| value[k] + (held[k] - value[k]) * left);
            }
            self.held[i] = Some(*value);
        }
        (out[1], out[0])
    }

    fn stream(&mut self, since: u64) -> Stream {
        self.settle(since);
        self.configured()
    }

    /// When the next sample is due.
    pub fn due(&self) -> Option<u64> {
        self.next
    }

    /// Samples taken since the part last started.
    pub fn samples(&self) -> u64 {
        self.samples
    }

    /// The words of the latest sample, gyroscope and accelerometer.
    pub fn latched(&self) -> Option<([i16; 3], [i16; 3])> {
        self.latched
    }

    /// Whether the due sample takes a new reading.
    pub fn latches(&mut self, since: u64) -> bool {
        let stream = self.stream(since);
        stream.period.is_some() && !stream.starting && self.samples % 2 == 0
    }

    /// Samples a second, when it takes any.
    pub fn rate(&mut self, since: u64) -> Option<u64> {
        let stream = self.stream(since);
        let period = stream.period.filter(|_| !stream.starting)?;
        Some((self.hz + period / 2) / period)
    }

    /// Whether the firmware has enabled the interrupt output.
    pub fn interrupting(&mut self, since: u64) -> bool {
        self.stream(since).irq_high.is_some()
    }

    /// Whether the full scales are the ones the sample words assume.
    pub fn nominal_ranges(&mut self, since: u64) -> bool {
        self.stream(since).nominal_ranges
    }

    /// The INT1 line.
    pub fn line(&self) -> bool {
        self.line
    }

    /// After the firmware talked to the part. Reading DATA clears the pulse;
    /// changing power, output enable, polarity or the interrupt map also
    /// affects the line.
    pub fn transaction(&mut self, now: u64, since: u64) {
        let stream = self.stream(since);
        let Some(period) = stream.period else {
            self.line = false;
            (self.next, self.samples, self.latched) = (None, 0, None);
            self.held = [None; 2];
            return;
        };
        if !stream.asserted || stream.irq_high.is_none() {
            self.line = stream.irq_high == Some(false);
        }
        if self.next.is_none() {
            self.next = Some(now + period);
        }
    }

    /// Take the sample that is due by `now`. The PMU and ODR registers control
    /// which clock edges produce an actual one.
    pub fn advance(&mut self, now: u64, since: u64) {
        if self.next.is_none_or(|at| at > now) {
            return;
        }
        let stream = self.stream(since);
        let Some(period) = stream.period else {
            self.next = None;
            self.transaction(now, since);
            return;
        };
        if stream.starting {
            self.line = false;
            self.next = Some(now + period);
            return;
        }
        let rising = self.samples % 2 == 0;
        if rising {
            let due = stream.due(self.samples / 2);
            let (accel, gyro) = self.low_pass(due, stream.periods);
            let (gyro, accel) = counts(accel, gyro);
            if let Some(pair) = self.measure(since, self.samples / 2, gyro, accel) {
                self.latched = Some(pair);
            }
        }
        self.line = stream.irq_high.is_some_and(|active| active == rising);
        self.samples += 1;
        // An unserviced line must still deassert before the next conversion.
        // Without a DATA read it falls after half a period.
        let delta = if rising {
            period / 2
        } else {
            period - period / 2
        };
        self.next = Some(now + delta);
    }

    /// Unscaled words straight into the data registers, for tests of the bus
    /// and the line.
    pub fn load(&mut self, gyro: [i16; 3], accel: [i16; 3]) {
        self.latch(GYR | ACC, gyro, accel);
    }

    /// Update only the channels due at this sample. Retain the last words of
    /// slower channels. The S50's sensor uses ±2000 deg/s and ±2 g.
    fn measure(
        &mut self,
        since: u64,
        index: u64,
        mut g: [i16; 3],
        mut a: [i16; 3],
    ) -> Option<([i16; 3], [i16; 3])> {
        let due = self.stream(since).due(index);
        if due == 0 {
            return None;
        }
        let r = &self.regs;
        for i in 0..3 {
            if r[0x77] & 0x80 != 0 {
                let hi = (r[0x77] >> (2 * i)) & 3;
                let bits = i16::from_le_bytes([r[0x74 + i], hi]);
                g[i] = g[i].saturating_add((bits << 6) >> 6); // signed ten-bit, 0.061 °/s
            }
            if r[0x77] & 0x40 != 0 {
                let bias = r[0x71 + i] as i8;
                a[i] = a[i].saturating_add(i16::from(bias) * 64); // 1/256 g
            }
        }
        self.latch(due, g, a);
        let words = |base: usize| {
            std::array::from_fn(|i| {
                let p = base + 2 * i;
                i16::from_le_bytes([self.regs[p], self.regs[p + 1]])
            })
        };
        Some((words(0x0c), words(0x12)))
    }

    fn reset(&mut self, now: u64) {
        self.epoch = now;
        self.regs.fill(0);
        self.regs[0] = 0xd1; // BMI160 chip ID
        self.regs[0x40..=0x43].copy_from_slice(&[0x28, 3, 0x28, 0]);
        self.modes = [0; 2];
        self.ready_at = [0; 2];
        self.held = [None; 2];
    }

    fn settle(&mut self, now: u64) {
        for (i, shift) in [2, 4].into_iter().enumerate() {
            if now >= self.ready_at[i] {
                self.regs[3] = (self.regs[3] & !(3 << shift)) | (self.modes[i] << shift);
            }
        }
    }

    // BST-BMI160-DS000-09 §2.11, Table 24. Nominal PMU times, not measurements.
    fn command(&mut self, cmd: u8, now: u64) {
        let hz = self.hz;
        let (i, mode, us) = match cmd {
            0x10 => (1, 0, 0),
            0x11 => (1, 1, 3200),
            0x12 if self.regs[0x40] & 0x80 != 0 => (1, 2, 3200),
            0x14 => (0, 0, 0),
            0x15 => (0, 1, 55_000),
            0x17 => (0, 3, 55_000),
            0xb6 => return self.reset(now),
            _ => return,
        };
        if mode == self.modes[i] {
            return;
        }
        self.modes[i] = mode;
        let boot = self.epoch + (hz * 300).div_ceil(1_000_000);
        self.ready_at[i] = if mode == 0 {
            now
        } else {
            now.max(boot) + (hz * us).div_ceil(1_000_000)
        };
        self.regs[STATUS] &= ![GYR, ACC][i];
        if self.regs[STATUS] & (ACC | GYR) == 0 {
            self.regs[INT_STATUS] &= !DRDY;
        }
        self.settle(now);
    }

    fn configured(&self) -> Stream {
        let hz = self.hz;
        let r = &self.regs;
        let mut periods = [0; 2];
        let mut starting = false;
        for (i, reg) in [0x42, 0x40].into_iter().enumerate() {
            let code = r[reg] & 15;
            let valid = if i == 0 {
                (6..=13).contains(&code)
            } else {
                (1..=12).contains(&code)
            };
            if !valid || !matches!(self.modes[i], 1 | 2) {
                continue;
            }
            let nominal = (hz * 256).div_ceil(100u64 << code);
            periods[i] = (nominal as f64 / (1.0 + self.clock_error)).round() as u64;
            starting |= (r[3] >> (2 + 2 * i)) & 3 != self.modes[i];
        }
        // Both outputs have the same DRDY polarity and mapping on the S50.
        // INT1 is assumed to be the wired one. INT_LATCH excludes new-data
        // events.
        let enabled = r[0x51] & DRDY != 0 && r[0x53] & 8 != 0 && r[0x56] & 0x80 != 0;
        Stream {
            period: periods.into_iter().filter(|p| *p > 0).min(),
            periods,
            starting,
            irq_high: enabled.then_some(r[0x53] & 2 != 0),
            asserted: r[INT_STATUS] & DRDY != 0,
            nominal_ranges: r[0x41] & 15 == 3 && r[0x43] & 7 == 0,
        }
    }

    fn latch(&mut self, due: u8, g: [i16; 3], a: [i16; 3]) {
        for (i, axes) in [g, a].into_iter().enumerate() {
            if due & [GYR, ACC][i] == 0 {
                continue;
            }
            self.sample_id[i] = self.sample_id[i].wrapping_add(1);
            let start = 0x0c + 6 * i;
            for (dst, axis) in self.regs[start..start + 6].chunks_exact_mut(2).zip(axes) {
                dst.copy_from_slice(&axis.to_le_bytes());
            }
        }
        self.regs[STATUS] |= due;
        if self.regs[0x51] & DRDY != 0 {
            self.regs[INT_STATUS] |= DRDY;
        }
    }

    /// One byte on the bus at `now`; the answer is clocked out with the next.
    fn shift(&mut self, byte: u8, now: u64) -> u8 {
        self.settle(now);
        let Some(command) = self.command else {
            self.command = Some(byte);
            if byte & 0x80 != 0 {
                // Capture data and the 25.6 kHz counter together for a burst.
                let elapsed = u128::from(now.saturating_sub(self.epoch));
                let nominal = (elapsed * 25_600 / u128::from(self.hz)) as f64;
                let st = (nominal * (1.0 + self.clock_error)) as u64 as u32;
                self.shadow[..12].copy_from_slice(&self.regs[0x0c..0x18]);
                self.shadow[12..].copy_from_slice(&st.to_le_bytes()[..3]);
                self.shadow_id = self.sample_id;
            }
            return 0;
        };
        let addr = usize::from(command & 0x7f);
        let direction = command & 0x80;
        self.command = Some(direction | (command.wrapping_add(1) & 0x7f));
        if direction == 0 {
            match addr {
                0x7e => self.command(byte, now),
                0x40..=0x77 => {
                    self.regs[addr] = byte;
                    if addr == 0x51 && byte & DRDY == 0 {
                        self.regs[INT_STATUS] &= !DRDY;
                    }
                    // Without undersampling the accelerometer returns to normal.
                    if addr == 0x40 && byte & 0x80 == 0 && self.modes[1] == 2 {
                        self.modes[1] = 1;
                        self.settle(now);
                    }
                }
                _ => (),
            }
            return 0;
        }
        match addr {
            0x0c..=0x17 => {
                self.data_bytes += 1;
                let i = usize::from(addr >= 0x12);
                if self.shadow_id[i] == self.sample_id[i] {
                    self.regs[STATUS] &= ![GYR, ACC][i];
                    self.regs[INT_STATUS] &= !DRDY;
                }
                return self.shadow[addr - 0x0c];
            }
            0x18..=0x1a => return self.shadow[addr - 0x0c],
            _ => {}
        }
        self.regs[addr]
    }
}
