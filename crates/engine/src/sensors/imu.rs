// SPDX-License-Identifier: Apache-2.0
//! S50 simulation frame: +X forward, +Y left, +Z up. The alignment between
//! this body frame and the physical PCB remains an assumption. Independent
//! axis sweeps through the OEM image preserve XYZ order and signs from the
//! Bosch registers to the decoded UART2 type-7 accelerometer and gyro fields.

pub const GRAVITY: f64 = 9.80665;
pub(crate) const ACCEL_PER_COUNT: f64 = GRAVITY / 16_384.0;
// SPI2 register 0x43 = 0x00. With a stationary start the OEM report gives
// 1.0914927721 rad/s for 1024 raw counts. Use that observed gain, leaving
// bias estimation and orientation fusion to the MCU.
pub(crate) const GYRO_PER_COUNT: f64 = 0.001_065_910_91;

/// Quantize one sample at DRDY. Input is specific force including the
/// stationary +g along Z, and angular velocity in radians per second.
/// Output follows bosch::load_sample order (gyro first, then accel).
pub fn bosch_raw(accel_m_s2: [f64; 3], gyro_rad_s: [f64; 3]) -> ([i16; 3], [i16; 3]) {
    // Rust float-to-integer casts saturate at the signed register limits.
    let gyro = gyro_rad_s.map(|value| (value / GYRO_PER_COUNT).round() as i16);
    let accel = accel_m_s2.map(|value| (value / ACCEL_PER_COUNT).round() as i16);
    (gyro, accel)
}

/// Rim speed of a drive wheel, m/s, above which it counts as turning for
/// the vibration. About one encoder pitch (0.84 mm) per second: a wheel
/// slower than that gives the firmware no encoder edge within a second,
/// so it is not running in any sense the firmware can see.
pub const DRIVE_TURNING: f64 = 0.001;

/// What runs in the robot and shakes the chassis. Only the drive wheels
/// are tracked so far; the brush and the fan are here for whoever models
/// them, and join [`Activity::any`] without anything else changing.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Activity {
    pub drive: bool,
    pub brush: bool,
    pub fan: bool,
}

impl Activity {
    /// The drive wheels, from the duty commanded over the span and the rim
    /// speeds in it: running when either wheel is commanded or turning.
    pub fn of_drive(duty: [f64; 2], rim_speed: [f64; 2]) -> Self {
        let drive = duty.iter().any(|d| *d != 0.0) || rim_speed.iter().any(|v| v.abs() > DRIVE_TURNING);
        Self { drive, ..Self::default() }
    }

    pub fn any(self) -> bool {
        self.drive || self.brush || self.fan
    }
}

/// Measurement noise, bias and vibration of one IMU, drawn from the robot
/// model's figures. Every random value is a function of a fixed seed, the
/// sample's tick and the axis, never of a running generator: the same
/// sample gives the same bits whatever was asked before, after a pause or
/// a snapshot, in any run.
///
/// Both parts are off in the shipped models: whether and how the firmware
/// needs them is the owner's decision, and an ideal sensor is the reference
/// until then. A run switches them on with a copy of the model file
/// (`--robot`), `sim:noise_enabled` and `sim:vibration/sim:enabled`.
pub struct Noise {
    /// The gaussian noise and bias figures apply.
    pub enabled: bool,
    /// The vibration applies.
    pub vibration: bool,
    figures: crate::robot::ImuNoise,
    /// Per-axis bias drawn once, accelerometer then gyroscope.
    bias: [[f64; 3]; 2],
    seed: u64,
}

/// Which stream of random values a draw belongs to.
const NOISE: u64 = 0;
const VIBRATION: u64 = 1;
const BIAS: u64 = 2;

impl Noise {
    pub fn new(figures: Option<crate::robot::ImuNoise>, seed: u64) -> Self {
        let figures = figures.unwrap_or(crate::robot::ImuNoise {
            gyro_stddev: [0.0; 3],
            gyro_bias_stddev: [0.0; 3],
            accel_stddev: [0.0; 3],
            accel_bias_stddev: [0.0; 3],
            noise_enabled: false,
            vibration: crate::robot::Vibration::default(),
            seed,
        });
        let mut noise = Self {
            enabled: figures.noise_enabled,
            vibration: figures.vibration.enabled,
            figures,
            bias: [[0.0; 3]; 2],
            seed,
        };
        let bias = |sigma: [f64; 3], group: u64| -> [f64; 3] {
            std::array::from_fn(|i| sigma[i] * noise.gaussian(BIAS, 0, group * 3 + i as u64))
        };
        noise.bias = [bias(figures.accel_bias_stddev, 0), bias(figures.gyro_bias_stddev, 1)];
        noise
    }

    /// The same figures drawn from another seed; `mix` 0 changes nothing.
    pub(crate) fn reseeded(&self, mix: u64) -> Self {
        let mut other = Self::new(Some(self.figures), self.seed ^ mix);
        other.enabled = self.enabled;
        other.vibration = self.vibration;
        other
    }

    /// White noise of the given RMS on every axis, without bias.
    pub(crate) fn white(gyro_rms: f64, accel_rms: f64, seed: u64) -> Self {
        let figures = crate::robot::ImuNoise {
            gyro_stddev: [gyro_rms; 3],
            gyro_bias_stddev: [0.0; 3],
            accel_stddev: [accel_rms; 3],
            accel_bias_stddev: [0.0; 3],
            noise_enabled: true,
            vibration: crate::robot::Vibration::default(),
            seed,
        };
        Self::new(Some(figures), seed)
    }

    /// The sample taken at `tick` as the sensor reports it: unchanged while
    /// both noise and vibration are off. Vibration is accelerometer only,
    /// white and independent per axis, with the RMS of the moment's
    /// activity.
    pub fn apply(&self, tick: u64, activity: Activity, accel: [f64; 3], gyro: [f64; 3]) -> ([f64; 3], [f64; 3]) {
        if !self.enabled && !self.vibration {
            return (accel, gyro);
        }
        let f = self.figures;
        let (mut accel, mut gyro) = (accel, gyro);
        if self.enabled {
            for i in 0..3 {
                accel[i] += self.bias[0][i] + f.accel_stddev[i] * self.gaussian(NOISE, tick, i as u64);
                gyro[i] += self.bias[1][i] + f.gyro_stddev[i] * self.gaussian(NOISE, tick, 3 + i as u64);
            }
        }
        if self.vibration {
            let rms = if activity.any() { f.vibration.active_rms } else { f.vibration.rest_rms };
            for (i, a) in accel.iter_mut().enumerate() {
                *a += rms * self.gaussian(VIBRATION, tick, i as u64);
            }
        }
        (accel, gyro)
    }

    /// Standard normal deviate for a stream, tick and channel: the Box-Muller
    /// transform of two uniforms hashed from them and the seed.
    fn gaussian(&self, stream: u64, tick: u64, channel: u64) -> f64 {
        let (u, v) = (self.uniform(stream, tick, channel, 0), self.uniform(stream, tick, channel, 1));
        (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
    }

    /// Uniform in (0, 1).
    fn uniform(&self, stream: u64, tick: u64, channel: u64, draw: u64) -> f64 {
        let mut z = mix(self.seed);
        for part in [stream, tick, channel << 1 | draw] {
            z = mix(z ^ part);
        }
        ((z >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
}

/// The finaliser of splitmix64: every input bit moves every output bit.
fn mix(mut z: u64) -> u64 {
    z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}


use crate::{Bench, Options};
use s50_stm32::peripherals::bosch;

impl Bench {
    fn imu_pin(&mut self, live: bool, level: bool) {
        if self.imu_level == level { return; }
        self.imu_level = level;
        let ready = self.pinout.imu_ready;
        self.mcu.gpio_set_input(ready.port, ready.pin, level);
        if live { self.events.push([self.ticks, 5, level.into(), 0]); }
    }

    /// Reading DATA clears the pulse at the next board boundary. Changing
    /// power, output enable, polarity or the interrupt map also affects PA15.
    pub(crate) fn imu_transaction(&mut self, opts: &Options) {
        if !opts.imu || self.ready.is_none() { return; }
        let stream = bosch::stream(self.mcu.sys());
        let Some(period) = stream.period else {
            self.imu_pin(opts.live, false);
            self.next_sample = None;
            self.samples = 0;
            if let Some(m) = &mut self.motion { m.imu_sample = None; }
            return;
        };
        if !stream.asserted || stream.irq_high.is_none() {
            self.imu_pin(opts.live, stream.irq_high == Some(false));
        }
        if self.next_sample.is_none() && (opts.live || self.samples < 4) {
            self.next_sample = Some(self.ticks + period);
        }
    }

    /// READY establishes only the phase of the first observation. The PMU
    /// and ODR registers control which clock edges produce an actual sample.
    pub(crate) fn sample_imu(&mut self, opts: &Options) {
        let stream = bosch::stream(self.mcu.sys());
        let Some(period) = stream.period else {
            self.next_sample = None;
            self.imu_transaction(opts);
            return;
        };
        if stream.starting {
            self.imu_pin(opts.live, false);
            self.next_sample = Some(self.ticks + period);
            return;
        }
        if !stream.nominal_ranges && !self.imu_range_warning {
            eprintln!("BMI160 range unsupported. Simulated readings remain at ±2 g and ±2000 deg/s.");
            self.imu_range_warning = true;
        }
        let rising = self.samples % 2 == 0;
        let data = bosch::stats(self.mcu.sys()).data_bytes;
        if opts.trace {
            eprintln!("t={} SPI2 sample phase={} bytes={data}", self.ticks, self.samples);
        }
        if rising {
            let (g, a) = if !opts.live {
                if self.samples == 0 { self.sample_counts.push(data); }
                let (gx, ax) = if self.samples == 0 {
                    (0x1234, 0x5678)
                } else {
                    (0xabcd_u16 as i16, 0xdef0_u16 as i16)
                };
                ([gx, 0, 0], [ax, 0, 0])
            } else if let (Some(m), Some(phy)) = (&mut self.motion, &self.physics) {
                m.sensors(phy)
            } else {
                ([0; 3], [0, 0, 16384])
            };
            if let Some(pair) = bosch::measure(self.mcu.sys(), (self.samples/2) as u64, g, a) {
                if let Some(m) = &mut self.motion { m.imu_sample = Some(pair); }
                if opts.live && stream.irq_high.is_some() {
                    if let Some(r) = &mut self.recording { r.imu(self.ticks, pair.0, pair.1); }
                }
            }
        } else if !opts.live {
            self.sample_counts.push(data);
        }
        self.imu_pin(opts.live, stream.irq_high.is_some_and(|active| active == rising));
        self.samples += 1;
        // An unserviced line must still deassert before the next conversion.
        // Retain the prior half-period fallback in the absence of a DATA read.
        let delta = if rising { period/2 } else { period - period/2 };
        self.next_sample = (opts.live || self.samples < 4).then_some(self.ticks + delta);
    }
}

#[cfg(test)]
mod tests;
