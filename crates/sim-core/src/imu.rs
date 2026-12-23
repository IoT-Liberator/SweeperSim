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
    figures: super::robot::ImuNoise,
    /// Per-axis bias drawn once, accelerometer then gyroscope.
    bias: [[f64; 3]; 2],
    seed: u64,
}

/// Which stream of random values a draw belongs to.
const NOISE: u64 = 0;
const VIBRATION: u64 = 1;
const BIAS: u64 = 2;

impl Noise {
    pub fn new(figures: Option<super::robot::ImuNoise>, seed: u64) -> Self {
        let figures = figures.unwrap_or(super::robot::ImuNoise {
            gyro_stddev: [0.0; 3],
            gyro_bias_stddev: [0.0; 3],
            accel_stddev: [0.0; 3],
            accel_bias_stddev: [0.0; 3],
            noise_enabled: false,
            vibration: super::robot::Vibration::default(),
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
        let figures = super::robot::ImuNoise {
            gyro_stddev: [gyro_rms; 3],
            gyro_bias_stddev: [0.0; 3],
            accel_stddev: [accel_rms; 3],
            accel_bias_stddev: [0.0; 3],
            noise_enabled: true,
            vibration: super::robot::Vibration::default(),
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


use super::{bosch, Bench, Options};

impl Bench {
    fn imu_pin(&mut self, live: bool, level: bool) {
        if self.imu_level == level { return; }
        self.imu_level = level;
        self.mcu.gpio_set_input(0, 15, level);
        if live { self.events.push([self.ticks, 5, level.into(), 0]); }
    }

    /// Reading DATA clears the pulse at the next board boundary. Changing
    /// power, output enable, polarity or the interrupt map also affects PA15.
    pub(super) fn imu_transaction(&mut self, opts: &Options) {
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
    pub(super) fn sample_imu(&mut self, opts: &Options) {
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
mod tests {
    use super::*;

    const MODELS: [&str; 3] = [
        include_str!("../../../robots/roborock-s50.sdf"),
        include_str!("../../../robots/roborock-s6-pure.sdf"),
        include_str!("../../../robots/xiaomi-mjstg1.sdf"),
    ];

    fn figures_of(text: &str) -> crate::robot::ImuNoise {
        let model = crate::robot::Model::parse(text).unwrap();
        model.sensors.iter().find_map(|s| s.imu).unwrap()
    }

    /// The S50's figures with the noise and the vibration switched.
    fn switched(noise: bool, vibration: bool) -> Option<crate::robot::ImuNoise> {
        let mut f = figures_of(MODELS[0]);
        f.noise_enabled = noise;
        f.vibration.enabled = vibration;
        Some(f)
    }

    const ACTIVE: Activity = Activity { drive: true, brush: false, fan: false };

    /// One tick of the 100 Hz DRDY, as the span grid has them.
    fn tick(n: u64) -> u64 {
        n * 720_000
    }

    #[test]
    fn every_model_ships_with_noise_and_vibration_off() {
        for text in MODELS {
            let f = figures_of(text);
            assert!(!f.noise_enabled && !f.vibration.enabled);
            // Assumed amplitudes from the experiment of 2026-12-20: 100 mg
            // while an actuator runs, 2 mg at rest.
            assert_eq!(f.vibration.active_rms, 0.980665);
            assert_eq!(f.vibration.rest_rms, 0.0196133);
            let off = Noise::new(Some(f), 7);
            assert!(!off.enabled && !off.vibration);
            let sample = ([0.1, -0.2, GRAVITY], [0.01, 0.0, -0.3]);
            assert_eq!(off.apply(tick(5), ACTIVE, sample.0, sample.1), sample);
        }
    }

    #[test]
    fn the_seed_is_a_model_element_that_defaults_to_the_old_constant() {
        // The S50 file states it, the others rely on the default: the same
        // 0x5EED the code had as a constant, so no output changes.
        assert!(MODELS[0].contains("<sim:noise_seed>24301</sim:noise_seed>"));
        for text in MODELS {
            assert_eq!(figures_of(text).seed, 0x5EED);
        }
        let without = MODELS[0].replace("<sim:noise_seed>24301</sim:noise_seed>", "");
        assert_ne!(without, MODELS[0]);
        assert_eq!(figures_of(&without).seed, crate::robot::IMU_SEED);
        for (text, seed) in [("1234", 1234), ("0xBEEF", 0xBEEF), (" 0 ", 0)] {
            let model = MODELS[0].replace("24301</sim:noise_seed>", &format!("{text}</sim:noise_seed>"));
            assert_eq!(figures_of(&model).seed, seed, "{text}");
        }
        for bad in ["-1", "1.5", "0x", "seed", ""] {
            let model = MODELS[0].replace("24301</sim:noise_seed>", &format!("{bad}</sim:noise_seed>"));
            assert!(crate::robot::Model::parse(&model).is_err(), "{bad:?}");
        }
        // A different seed draws different values.
        let mut other = figures_of(MODELS[0]);
        other.noise_enabled = true;
        other.seed = 99;
        let sample = ([0.1, -0.2, GRAVITY], [0.01, 0.0, -0.3]);
        let (a, b) = (Noise::new(Some(other), other.seed), Noise::new(Some(figures_of(&MODELS[0].replace("<sim:noise_enabled>false", "<sim:noise_enabled>true"))), 0x5EED));
        assert_ne!(a.apply(tick(3), ACTIVE, sample.0, sample.1), b.apply(tick(3), ACTIVE, sample.0, sample.1));
    }

    #[test]
    fn the_flags_come_from_the_model_file() {
        let text = MODELS[0]
            .replace("<sim:noise_enabled>false", "<sim:noise_enabled>true")
            .replace("<sim:enabled>false", "<sim:enabled>true");
        assert_ne!(text, MODELS[0]);
        let f = figures_of(&text);
        assert!(f.noise_enabled && f.vibration.enabled);
        let on = Noise::new(Some(f), 7);
        assert!(on.enabled && on.vibration);
        let bad = MODELS[0].replace("<sim:enabled>false", "<sim:enabled>maybe");
        assert!(crate::robot::Model::parse(&bad).is_err());
        let negative = MODELS[0].replace("<sim:rest_rms>0.0196133", "<sim:rest_rms>-1");
        assert!(crate::robot::Model::parse(&negative).is_err());
    }

    #[test]
    fn noise_is_a_function_of_seed_tick_and_axis_only() {
        let sample = ([0.1, -0.2, GRAVITY], [0.01, 0.0, -0.3]);
        let ask = |noise: &Noise, n: u64| noise.apply(tick(n), ACTIVE, sample.0, sample.1);
        let (a, b) = (Noise::new(switched(true, true), 7), Noise::new(switched(true, true), 7));
        // Any order, any number of times, any instance: the same bits.
        let forward: Vec<_> = (0..50).map(|n| ask(&a, n)).collect();
        let backward: Vec<_> = (0..50).rev().map(|n| ask(&b, n)).collect();
        assert!(forward.iter().eq(backward.iter().rev()));
        assert_eq!(ask(&a, 17), ask(&a, 17));
        assert_ne!(ask(&a, 17), ask(&a, 18));
        assert_ne!(ask(&a, 17), ask(&Noise::new(switched(true, true), 8), 17));
        // Each part on its own differs from the sample.
        for (noise, vibration) in [(true, false), (false, true)] {
            assert_ne!(Noise::new(switched(noise, vibration), 7).apply(tick(3), ACTIVE, sample.0, sample.1), sample);
        }
    }

    /// Per-axis deviations of `count` samples from the input, at rest or
    /// active, for vibration alone.
    fn vibration_draws(activity: Activity, count: u64) -> [Vec<f64>; 3] {
        let noise = Noise::new(switched(false, true), 0x5EED);
        let mut axes: [Vec<f64>; 3] = Default::default();
        for n in 0..count {
            let (a, g) = noise.apply(tick(n), activity, [0.0, 0.0, GRAVITY], [0.0; 3]);
            assert_eq!(g, [0.0; 3], "vibration is on the accelerometer only");
            for i in 0..3 {
                axes[i].push(a[i] - if i == 2 { GRAVITY } else { 0.0 });
            }
        }
        axes
    }

    #[test]
    fn vibration_has_the_configured_rms_zero_mean_and_independent_axes() {
        let f = figures_of(MODELS[0]);
        for (activity, rms) in [(ACTIVE, f.vibration.active_rms), (Activity::default(), f.vibration.rest_rms)] {
            let axes = vibration_draws(activity, 10_000);
            let n = axes[0].len() as f64;
            for (i, axis) in axes.iter().enumerate() {
                let mean = axis.iter().sum::<f64>() / n;
                let measured = (axis.iter().map(|v| v * v).sum::<f64>() / n).sqrt();
                println!("axis {i}, configured {rms:.6}: rms {measured:.6}, mean {mean:.2e}");
                assert!((measured / rms - 1.0).abs() < 0.05, "rms {measured} vs {rms}");
                assert!(mean.abs() < 3.0 * rms / n.sqrt(), "mean {mean}");
            }
            for (i, j) in [(0, 1), (0, 2), (1, 2)] {
                let dot: f64 = axes[i].iter().zip(&axes[j]).map(|(a, b)| a * b).sum();
                let ci = dot / (n * rms * rms);
                assert!(ci.abs() < 0.05, "axes {i} and {j} correlate by {ci}");
            }
        }
    }

    #[test]
    fn activity_is_any_actuator() {
        assert!(!Activity::of_drive([0.0; 2], [0.0; 2]).any());
        assert!(Activity::of_drive([0.0, 0.2], [0.0; 2]).any());
        assert!(Activity::of_drive([0.0; 2], [-0.0011, 0.0]).any());
        assert!(!Activity::of_drive([0.0; 2], [0.0009, -0.0009]).any());
        assert!(Activity { brush: true, ..Activity::default() }.any());
        assert!(Activity { fan: true, ..Activity::default() }.any());
    }

    #[test]
    fn level_rest_matches_the_stationary_bosch_sample() {
        assert_eq!(
            bosch_raw([0.0, 0.0, GRAVITY], [0.0; 3]),
            ([0; 3], [0, 0, 16_384])
        );
    }

    #[test]
    fn oem_type7_axis_sweeps_invert_to_the_original_signed_counts() {
        for axis in 0..3 {
            for sign in [-1, 1] {
                let mut a = [0.0, 0.0, GRAVITY];
                let mut g = [0.0; 3];
                a[axis] += f64::from(sign) * 1.2258312702;
                g[axis] = f64::from(sign) * 1.0914927721;
                let mut expected_a = [0, 0, 16_384];
                let mut expected_g = [0; 3];
                expected_a[axis] += sign * 2048;
                expected_g[axis] = sign * 1024;
                assert_eq!(bosch_raw(a, g), (expected_g, expected_a));
            }
        }
    }

    #[test]
    fn rounds_to_nearest_and_clips_both_register_ranges() {
        assert_eq!(
            bosch_raw([20.0, -20.0, 0.0004], [-40.0, 40.0, -0.0007]),
            ([i16::MIN, i16::MAX, -1], [i16::MAX, i16::MIN, 1])
        );
    }
}
